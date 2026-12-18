# motor-control

ブラシレスモーター（PMSM/BLDC）制御を自分で実装しながら学ぶためのリポジトリ。

ST の Motor Control SDK（MCSDK 6.4.2）で動いた構成を基準にする。
その動きを読み解き、自分の設計で書き直していく。

## 機材

| 項目 | 内容 |
|---|---|
| 基板 | B-G431B-ESC1（STM32G431CB、ST-LINK/V2-1 内蔵） |
| モーター | SunnySky（7 極対、Rs 0.6 Ω、Ls 0.3 mH） |
| 電源 | 8〜18 V（公称 15 V） |

## 構成

| フォルダ | 内容 |
|---|---|
| `core/` | 汎用の部品（PI、座標変換、ランプ、フィルタ） |
| `control/foc/` | FOC（電流ループ、SVPWM） |
| `control/sixstep/` | 6 ステップ駆動（予定） |
| `estimation/` | 位置・速度推定（オブザーバ＋PLL、将来はホールセンサやエンコーダ） |
| `app/` | 状態遷移、起動シーケンス、保護 |
| `comm/` | PC との通信（予定） |
| `boards/b-g431b-esc1/` | 基板依存部（ピン、ADC、タイマ） |
| `motors/` | モーター定数とゲイン |
| `reference/mcsdk-baseline/` | MCSDK で生成して動作を確認した基準ファームと書き込みツール |

## 進め方

1. 電流検出と PWM 出力
2. オープンループ回転
3. 電流 PI 制御（FOC）
4. オブザーバ＋PLL によるセンサレス制御
5. 速度ループ、状態遷移、保護

各段階は、実機で `reference/mcsdk-baseline` と動作を比べて確認する。

## MCSDK について

MCSDK のソースは STMicroelectronics の著作物（SLA0044 ライセンス）なので、このリポジトリには入れない。
自作コードで参考にした箇所には「参考：MCSDK の ◯◯」と書く。
`reference/mcsdk-baseline` には、MCSDK でビルドしたバイナリだけを置く。
