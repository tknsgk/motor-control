#!/usr/bin/env python3
"""Plot phase-current captures (WAVE lines) from a serial log as SVG.

Usage: python3 tools/plot_waves.py <log> <out_dir> [--pole-pairs 7]

Writes one SVG per capture (<tag>_<rpm>rpm.svg) and prints a Markdown table
with RMS, peak, fundamental and THD per capture. No third-party packages.
"""
import argparse
import math
import os
import re
import sys

COLORS = ("#d62728", "#2ca02c", "#1f77b4")  # a, b, c
NAMES = ("ia", "ib", "ic")


def parse(path):
    caps = []
    cur = None
    begin = re.compile(r"WAVE (\w+) begin (-?\d+) (\d+)")
    sample = re.compile(r"WAVE (\w+) (\d+) (-?\d+) (-?\d+) (-?\d+)")
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = begin.search(line)
            if m:
                cur = {"tag": m[1], "rpm": int(m[2]), "fs": int(m[3]), "a": [], "b": [], "c": []}
                continue
            if cur and re.search(r"WAVE \w+ end", line):
                caps.append(cur)
                cur = None
                continue
            m = sample.search(line)
            if cur and m and m[1] == cur["tag"]:
                cur["a"].append(int(m[3]) / 1000.0)
                cur["b"].append(int(m[4]) / 1000.0)
                cur["c"].append(int(m[5]) / 1000.0)
    return caps


def harmonics(x, fs, f1, count=13):
    """Amplitudes of harmonics 1..count over a whole number of periods."""
    periods = int(len(x) * f1 / fs)
    n = int(round(periods * fs / f1)) if periods else len(x)
    n = min(n, len(x))
    out = []
    for k in range(1, count + 1):
        w = 2 * math.pi * k * f1 / fs
        re_ = sum(x[i] * math.cos(w * i) for i in range(n))
        im = sum(x[i] * math.sin(w * i) for i in range(n))
        out.append(2 * math.hypot(re_, im) / n)
    return out


def nice_step(span):
    raw = span / 5
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 5, 10):
        if m * mag >= raw:
            return m * mag
    return 10 * mag


def svg(cap, title):
    w, h = 760, 360
    left, right, top, bottom = 60, 20, 36, 44
    pw, ph = w - left - right, h - top - bottom
    n = len(cap["a"])
    t_end = n / cap["fs"] * 1000.0
    peak = max(max(abs(v) for v in cap[k]) for k in "abc")
    ylim = max(0.1, peak * 1.15)
    step = nice_step(2 * ylim)
    ylim = math.ceil(ylim / step) * step

    def px(t):
        return left + pw * t / t_end

    def py(v):
        return top + ph * (ylim - v) / (2 * ylim)

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
           f'font-family="sans-serif" font-size="12">',
           f'<rect width="{w}" height="{h}" fill="white"/>',
           f'<text x="{left}" y="22" font-size="14">{title}</text>']
    v = -ylim
    while v <= ylim + 1e-9:
        y = py(v)
        out.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + pw}" y2="{y:.1f}" stroke="#ddd"/>')
        out.append(f'<text x="{left - 6}" y="{y + 4:.1f}" text-anchor="end">{v:g}</text>')
        v += step
    tstep = nice_step(t_end)
    t = 0.0
    while t <= t_end + 1e-9:
        x = px(t)
        out.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + ph}" stroke="#eee"/>')
        out.append(f'<text x="{x:.1f}" y="{top + ph + 16}" text-anchor="middle">{t:g}</text>')
        t += tstep
    out.append(f'<rect x="{left}" y="{top}" width="{pw}" height="{ph}" fill="none" stroke="#888"/>')
    out.append(f'<text x="{left + pw / 2}" y="{h - 8}" text-anchor="middle">time [ms]</text>')
    out.append(f'<text x="16" y="{top + ph / 2}" text-anchor="middle" '
               f'transform="rotate(-90 16 {top + ph / 2})">current [A]</text>')
    for k, color, name, i in zip("abc", COLORS, NAMES, range(3)):
        pts = " ".join(f"{px(j / cap['fs'] * 1000):.1f},{py(val):.1f}" for j, val in enumerate(cap[k]))
        out.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="1.2"/>')
        lx = left + pw - 150 + i * 50
        out.append(f'<line x1="{lx}" y1="{top - 12}" x2="{lx + 16}" y2="{top - 12}" stroke="{color}" stroke-width="2"/>')
        out.append(f'<text x="{lx + 20}" y="{top - 8}">{name}</text>')
    out.append("</svg>")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("out_dir")
    ap.add_argument("--pole-pairs", type=int, default=7)
    args = ap.parse_args()

    caps = parse(args.log)
    if not caps:
        sys.exit("no WAVE captures found")
    os.makedirs(args.out_dir, exist_ok=True)

    print("| capture | rpm | f1 [Hz] | RMS a/b/c [A] | peak [A] | fundamental [A] | THD a [%] | file |")
    print("|---|---|---|---|---|---|---|---|")
    for cap in caps:
        name = f"{cap['tag']}_{cap['rpm']}rpm.svg"
        f1 = cap["rpm"] / 60.0 * args.pole_pairs
        rms = [math.sqrt(sum(v * v for v in cap[k]) / len(cap[k])) for k in "abc"]
        peak = max(max(abs(v) for v in cap[k]) for k in "abc")
        h = harmonics(cap["a"], cap["fs"], f1) if f1 > 0 else [0.0]
        thd = math.sqrt(sum(a * a for a in h[1:])) / h[0] * 100 if h[0] > 0 else float("nan")
        title = f"{cap['tag']} @ {cap['rpm']} rpm, fs = {cap['fs'] / 1000:g} kHz"
        with open(os.path.join(args.out_dir, name), "w", encoding="utf-8", newline="\n") as f:
            f.write(svg(cap, title))
        print(f"| {cap['tag']} | {cap['rpm']} | {f1:.1f} | {rms[0]:.3f} / {rms[1]:.3f} / {rms[2]:.3f} "
              f"| {peak:.2f} | {h[0]:.3f} | {thd:.1f} | {name} |")


if __name__ == "__main__":
    main()
