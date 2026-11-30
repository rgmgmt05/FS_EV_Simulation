# 実行環境と再現条件

Windows 11 Home 64 ビット、PowerShell、Git、MATLAB R2025b Update 1（25.2.0.3042426）で作業しました。MATLAB 実行ファイルは `C:\Program Files\MATLAB\R2025b\bin\matlab.exe` です。MATLAB MCP Server 経由で既存の PID 155136 を使用しました。

必要製品9件（Simulink、Simscape、Simscape Multibody、Simscape Driveline、Simscape Electrical、Vehicle Dynamics Blockset、Simscape Battery、Stateflow、Simulink Test）のライセンスチェックアウトに成功しました。製品一覧と Agentic Toolkit の設定は `results/environment.txt` に記録しました。

PowerShell からの新規 `matlab.exe -batch` は起動時の `System Error: File system inconsistency` で失敗しました。プロジェクト内の MATLAB 設定ディレクトリを使った再試行も同じ結果です。動作確認は接続済みの MATLAB デスクトップで行いました。MCP の長時間応答には上限があるため、MATLAB がシミュレーションを続けている間は作業ログと生成ファイルで進捗と終了を照合しました。

Downloads 内には既存 SLX と車体検討用の CAD／OBJ がありました。チームの計測済み車両仕様として確認できる値は取り込んでいません。新規ファイルは `FS_EV_Model` に保存しています。
