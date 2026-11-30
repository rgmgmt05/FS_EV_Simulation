# 調査した公式資料

| 資料 | 適用した設計原理 |
|---|---|
| [Formula Student Vehicle Simscape](https://github.com/simscape/Formula-Student-Vehicle-Simscape) | 車両、ドライバー、イベントを分離。K&C と全車両のステップ操舵、制動、競技相当走行を併用。 |
| [Simscape Vehicle Templates](https://github.com/mathworks/Simscape-Vehicle-Templates) | ハードポイント、ばね・ダンパー特性、タイヤを差し替え、操縦入力に合わせて初期速度を定義。 |
| [Simulink Agentic Toolkit](https://github.com/matlab/simulink-agentic-toolkit) | ライブラリ設定を検査し、モデル検査ツールで生成モデルの接続を確認する。 |
| [Detailed Battery Electric Vehicle](https://www.mathworks.com/help/simscape-electrical/ug/detailed-battery-electric-vehicle-model.html) | モーター、電力変換、熱損失、バッテリー制約を分離。 |
| [Simscape Driveline Differential](https://www.mathworks.com/help/sdl/ref/differential.html) と [Limited-Slip Differential](https://www.mathworks.com/help/sdl/ref/limitedslipdifferential.html) | 三軸間の差動拘束と、対を成すロックトルクを分離。 |
| [Simscape Multibody KinematicsSolver](https://www.mathworks.com/help/sm/ref/simscape.multibody.kinematicssolver.html) | 閉ループ条件と指定入力を分離し、変位掃引で組立枝と残差を検証。 |
