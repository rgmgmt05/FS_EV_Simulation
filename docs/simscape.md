# Simscape 検証モデル

## Driveline

`fs_driveline()` は開放デフとクラッチ式 LSD の2つのベンチを生成し、両方を同じ負荷で実行します。内訳は、1基のトルク源・ローター慣性、Simple Gear、Chain Drive、Differential または Limited-Slip Differential、左右ハーフシャフトのばね・ダンパー・慣性、左右抵抗負荷です。各機構は回転の保存ポートで接続します。

- 2.5 s のベンチで減速機とチェーンの速度比、ベベル式差動のキャリア拘束、左右輪への伝達を検証します。
- 負荷は左 0.65、右 1.55 N·m·s/rad、入力は 35 N·m です。最終 0.5 s の平均差動速度は開放式 68.513 rad/s、LSD 0 rad/s でした。試験結果 (historical evidence)
- ベンチのタイヤ負荷とクラッチ内部のライブラリ既定値は検証用です。実車の LSD の同定値には使用していません。
- メイン車両は四輪を連成させた縮約駆動系を使います。ベンチでは実際の保存ポートを通じて機械接続と差動拘束を検証します。

| モデル | ファイル |
|---|---|
| 開放式デフ | `models/FS_EV_Driveline_Open.slx` |
| クラッチ式 LSD | `models/FS_EV_Driveline_LSD.slx` |

## Multibody

`fs_multibody()` は、それぞれの暫定ハードポイントから前後の左サスペンション治具を生成します。上下 A アーム、ナックル、タイロッド、プッシュロッド、ロッカー、ばね・ダンパーを、回転・球・ユニバーサルジョイントとフレームで構成します。メイン車両では右側を鏡像で扱います。

ネイティブの KinematicsSolver で −65～+65 mm の各 53 点を解き、メイン車両で使用する縮約用 K&C 表と照合しました。最大差はキャンバー (9.69\times10^{-11}) rad、トー (1.83\times10^{-10}) rad、ダンパー変位 (3.19\times10^{-10}) m です。ネイティブ掃引データ (historical evidence)

| モデル | ファイル |
|---|---|
| フロント | `models/FS_EV_KNC_Front.slx` |
| リア | `models/FS_EV_KNC_Rear.slx` |

前後の治具は、それぞれ 0.10 s の動的スモーク試験も完走しました。動的実行では K&C 専用の HubProbe 観測ポートについて警告が出ます。動的試験結果 (historical evidence)

## 利用ライブラリ

| 利用箇所 | ライブラリ |
|---|---|
| メイン SLX | Simulink と Stateflow MATLAB Function |
| 駆動系ベンチ | Simscape Foundation Library、Simscape Driveline |
| 前後 K&C 治具 | Simscape Multibody |
| 環境と接続の確認 | MATLAB MCP Server、Simulink Agentic Toolkit |

Simscape Electrical、Simscape Battery、Vehicle Dynamics Blockset、Simulink Test のライセンスもチェックアウト済みです。製品、版、ライセンス (historical evidence)

Generated SLX files are local outputs. Run `fs_driveline()` and `fs_multibody()` to create the bench models.
