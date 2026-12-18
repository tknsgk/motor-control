# sunnysky_test ファームウェア書き込み（STツール不要）

B-G431B-ESC1（STM32G431CB）に SunnySky モーター用の FOC ファームウェアを、
STM32CubeIDE / CubeProgrammer を使わずに書き込むためのフォルダ。

## 中身

| ファイル | 説明 |
|---|---|
| `sunnysky_test.bin` | 書き込み用イメージ（0x08000000 から、約 40 KB） |
| `sunnysky_test.hex` | 同じ内容の Intel HEX |
| `sunnysky_test.elf` | 元のビルド物（デバッグ情報付き） |
| `flash.ps1` | 書き込みスクリプト |

元プロジェクト: `%USERPROFILE%\.st_workbench\projects\sunnysky_test`
（ELF のビルドは 2026-12-15 22:17。パラメータファイルの最終更新 22:15 より後のもの）

## 書き込み方法

### A. ドラッグ＆ドロップ（ツール不要）
1. ESC1 を USB で PC に接続する（書き込みだけなら USB 給電で OK）。
2. `NODE_G431CB` などの名前の USB ドライブが表示される。
3. `sunnysky_test.bin` をそのドライブにコピーする。
4. ドライブがいったん消えて再マウントされたら完了。`FAIL.TXT` ができていたら失敗。

### B. スクリプト
```powershell
powershell -ExecutionPolicy Bypass -File .\flash.ps1                  # A を試して、だめなら OpenOCD
powershell -ExecutionPolicy Bypass -File .\flash.ps1 -Method openocd  # OpenOCD で ELF を書いてベリファイ
```
OpenOCD はオープンソース。PATH 上の `openocd` → CubeIDE に同梱のものの順で探す。
ST 製品を一切使いたくない場合は xPack OpenOCD を入れて `-OpenOcd <path>` で指定する。

## モーターを回す
1. 書き込み後、モーター 3 相を U/V/W につなぎ、DC 電源（8〜18 V、公称 15 V）を接続する。
2. 基板上のユーザープッシュボタン（PC10、Start/Stop。RESET ではない方）を押すと、オープンループで起動したあと
   センサレス（STO+PLL）に切り替わり、1200 rpm で回る。もう一度押すと停止。
3. 速度の変更やモニタは UART（ST-LINK の仮想 COM ポート）経由で Motor Pilot から行う。

## 組み込まれている設定値

| 項目 | 値 |
|---|---|
| 極対数 | 7 |
| Rs / Ls | 0.6 Ω / 0.3 mH |
| Ke | 2.1 Vrms/krpm |
| 公称電流 / Iq 最大 | 5 A / 5 A |
| PWM | 16 kHz |
| 制御モード / 目標速度 | 速度制御 / 1200 rpm（最大 4000 rpm） |
| 速度 PI（Kp / Ki） | 2698 / 30 |
| トルク・磁束 PI（Kp / Ki） | 1000 / 4000 |
| PLL（Kp / Ki） | 931 / 41 |
| 起動ランプ | 各 1 s、2 A：0 → 300 → 600 → 900 → 1200 rpm |
| 過電圧 / 低電圧保護 | 18.4 V / 8.0 V |

設定を変えるときは元プロジェクトで再生成とビルドを行い、このフォルダの bin/hex/elf を差し替える。
