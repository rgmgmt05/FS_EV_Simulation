# アーキテクチャと信号定義

日常設計系は `fs_design_app → fs_lite_run → fsd.liteRun`。CLIとUIは同じ設計パラメータと34状態カーネルを使用する。ルート指定時は約20 ms刻みで姿勢から経路指令を計算し、積分中はゼロ次ホールドする。3D表示は保存した姿勢と力を再生する。native Fullは独立した詳細検証系である。

## 連成

```text
Clock / Driver_Environment → Vehicle_Control → Single_Motor_Inverter
Battery_SOC_and_Thermal → DC_Power_Limits → Single_Motor_Inverter
Single_Motor_Inverter → Reduction_Gear → Chain_Sprockets → Mechanical_LSD
Mechanical_LSD → 左右内側半軸状態 → Left_Right_Halfshafts → Four_Wheel_Inertias (RL, RR)
Four_Wheel_Brakes → 四輪慣性とばね上車体
Sprung_Body_6DOF + Four_Wheel_Inertias → Corner_Kinematics_Steering
Corner_Kinematics_Steering → Double_Wishbone_Pushrod + Four_Tire_Contacts
接地三分力・ばね荷重・空力・制駆動反力 → 6DOF 車体・独立ばね下と回転状態
DC 端子電力と損失 → SOC・分極・3 熱容量
```

地面座標と車体座標を右手系の x 前、y 左、z 上で定義します。姿勢は ZYX ヨー・ピッチ・ロールで、正のピッチはノーズダウンです。正の車輪角速度は前進に対応します。各車輪の順は FL/FR/RL/RR。LSD の左右順は RL/RR。端子電力は放電を正、回生を負とします。

差動機構のキャリアは左右内側半軸の平均速度で回転します。歯車・チェーンはそれぞれ速度拘束と入出力の損失を持ちます。LSD のクロストルクは左右に同じ大きさで逆符号に作用し、常に速度差を抑える向きです。差動機構はキャリアとモーターの反映慣性を持ち、ハーフシャフトはねじりばね・ダンパーです。前輪への駆動トルクはゼロです。

サスペンションの 3D ソルバーは、上下 A アームのシャーシ側ピボット軸、ナックル上下ジョイント、タイロッド長、プッシュロッド長とロッカー・ダンパー長を拘束します。車両走行中は、解いた変位表から力、トー、キャンバーを算出します。前輪操舵は Ackermann を加算します。コンプライアンス、接触パッチの緩和長、各リンクの慣性、3D 路面法線とタイヤ温度はモデル化していません。

## 初期化、刻み幅、信号

静止荷重はホイールベースと CG の縦位置から求め、ばね荷重とタイヤ圧縮を公称位置で釣り合わせます。水平並進には車両全質量、鉛直並進にはばね上質量を使い、ばね下のヨー慣性はコーナー位置から反映します。走行シナリオは初速に応じて四輪・半軸速度を初期化します。34 状態の積分は固定刻みの ode4。Baseline は 1 ms、ほかの構成は差動機構の最大接線剛性と側軸慣性から刻みを選択し、直進加速を半分の刻みで再実行します。実行の際はモデルワークスペースを各構成でオーバーライドし、既定の SLX は Baseline のまま保持します。

MAT 内の各数値フィールドは N サンプル×列数。モデル内の四輪行列を MATLAB の列順で展開して保存しています。

| フィールド | 列の意味 |
|---|---|
| states | 1:3 世界位置 m、4:6 ロール/ピッチ/ヨー rad、7:9 車体速度 m/s、10:12 車体角速度 rad/s、13:16 ばね下変位 m、17:20 ばね下速度 m/s、21:24 車輪角速度 rad/s、25 SOC、26 分極電圧 V、27:29 モーター/インバーター/電池温度 °C、30 端子積算エネルギー J、31:32 内側半軸速度 rad/s、33:34 ねじり rad |
| vehicle | 速度 m/s、体軸加速度 XYZ m/s²、体軸ヨーレート rad/s、ロール/ピッチ/ヨー rad、CG ヒーブ m |
| environment | スロットル、ブレーキ、等価舵角 rad、目標速度 m/s（負は手動）、4 輪摩擦倍率、4 輪路面高さ m、向かい風 m/s、外気温 °C |
| tires | 4 輪ごとの縦力 N、横力 N、接触法線力 N、車輪への接地トルク N·m、スリップ率、スリップ角 rad |
| suspension | 4 輪ごとのばね上への力 N、キャンバー rad、トー rad、ダンパー変位 m、モーションレシオ |
| kinematics | 4 輪ごとの車輪中心 XY 速度 m/s、バンプ m、バンプ速度 m/s、Ackermann 舵角 rad |
| motor | 出力トルク N·m、角速度 rad/s、軸電磁機械出力 W、DC 電力 W、モーター損失 W、インバーター損失 W |
| gear / chain | 出力トルク N·m、損失 W |
| differential | 左右角速度 rad/s、左右差 rad/s、ロックトルク N·m、LSD 散逸 W、左右サンギヤトルク N·m、左右車輪側ハーフシャフトトルク N·m |
| battery | SOC、端子電圧 V、電流 A、端子電力 W、電池発熱 W、3 温度 °C、化学電力 W、分極蓄積電力 W、要求端子電力 W、積算端子エネルギー J |
| driveTorques / brakeTorques | 車輪の駆動トルク N·m、車輪の摩擦ブレーキトルク N·m |
| shaftKinematics | モーター/減速機出力/キャリアの速度、左右速度差 rad/s |
| aerodynamics | 符号付き抗力 N、正のダウンフォース N、ピッチモーメント N·m |

電池化学電力＝端子電力＋不可逆発熱＋分極蓄積、およびモーター・減速機・チェーン・差動機構のパワー伝達を検証します。路面接触と姿勢の縮約に伴い、車体・路面・熱をまたぐ完全な機械エネルギー保存試験は対象外です。
