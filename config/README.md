# 入力設定

このリポジトリの車両は単一モーターRWDの合成ベンチマークです。数値は設計・回帰試験用の暫定値です。

| 項目 | 暫定根拠 | 変更方法 |
|---|---|---|
| 質量、慣性、空力 | 数値実験用の小型 RWD 車両の開始値 | parameters.csv |
| ばね、ダンパー、ARB、操舵 | 数値実験用の線形特性とストローク限界 | parameters.csv |
| トー・キャンバー・3D 機構 | バンプとリバウンドの全域で組立を保つ作成座標 | hardpoints.csv |
| 効率マップ | 0、25、55、110 N·m と、CSV 第一列の rad/s に対する合成効率 | motor-efficiency-example.csv |
| タイヤマップ | 独立変数はスリップ率とラジアン、従属変数はピーク力に対する比 | tire-example.csv |
| ドライバーと路面 | 時間指定の試験入力。回転方向、左右割付、追従動作の検証用 | scenarios.csv、kernels/driver.m |
| ソルバー | ode4、Baseline 1 ms。LSD の最大局所勾配に応じて詳細構成の刻みを縮小。ログ間引き 10。各構成で刻み半減を比較 | fs_build.m、fs_run.m |
| 開ループドライバー | 加速開始 0.25 s、加速ランプ 0.45 s。制動は 1 s に開始し 0.35 s で要求 0.82 | kernels/driver.m |
| 操舵ドライバー | StepSteer 0.105 rad、Circle 0.16 rad、Skidpad ±0.166 rad。保持速度はそれぞれ 12、9、8.3 m/s | kernels/driver.m |
| 長時間シナリオ | Endurance 目標速度 13 m/s を中心に 15 s 周期で ±4 m/s、6 s 周期で ±0.9 m/s。周期操舵と向かい風を加算 | kernels/driver.m |
| 非対称入力 | SplitMu は左後輪の摩擦倍率 0.38、Bump は左側 18 mm、0.32 s のハーフサイン二乗外乱 | kernels/driver.m |
| 速度追従の設定 | スロットル比例係数 0.24 s/m と 0.035 のバイアス、摩擦制動要求比例係数 0.20 s/m | kernels/controls.m |
| 回生遷移 | 車速 1.4–4.6 m/s のフェード。蓄電限界・電力要求とともに適用 | kernels/controls.m |

車両の変数名を入れ替えたり追加した場合、`fs_build` で生成し直してください。各候補は同一の車輪順・単位・初期値を用います。
