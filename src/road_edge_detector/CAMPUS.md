# 学内の道路端停止試験
WHILLドライバ、MotionDecision、C2、ナビが使う深度サーバーを準備し、学内版を含むワークスペースをsourceする。別の navigation.launch を重ねて起動しない。

    roslaunch road_edge_detector campus_whill.launch topomap_dir:=whill_odometry_dkan_3.5_0.2618 target_node:=16 target_before:=2 target_after:=3

例では推定現在ノード14〜19（両端を含む）の間だけ道路端の画像判定が停止に使われる。番号と幅の単位はノード。対象番号を省略すると配布元のつくば用E01〜E14を使用。幅を省略するとYAMLの値（全体の既定は手前3・後ろ4、地点別の指定を優先）を使用。幅0も指定可能。地図を変えても番号は自動変換されない。use_target_gate:=false で区間を限定しない試験に切り替えられる。

    rostopic echo /road_edge/gate_status

current_node は推定現在ノード、in_window は有効な対象区間、raw は画像単体の検知候補、detected は区間と連続画像などを含めた最終判定。target は有効な対象の番号。現在ノード未受信・期限切れは current_node:null。位置推定の欠落中は道路端による停止を判定できない。gate_status は画像処理時に配信され、record:=true（既定）でbagにも入る。

確定するとゼロ指令を保持する。既定の `once_per_target:=false` では検知が消えた後に手動解除し、同じ対象でも再検知すれば停止する。`once_per_target:=true` と対象ゲートを併用すると、同じ対象を検知中でも手動解除でき、解除済みの対象は停止ノードの再起動まで再停止しない。別の対象は初回検知で停止する。解除は `rosservice call /road_edge_stop/reset`。対象ゲート無効時は従来方式を使う。

つくばのE01〜E14で、既存ナビの速度出力が /campus_stop/input の場合の停止ノード起動例。

    roslaunch road_edge_detector campus_stop.launch use_target_gate:=true once_per_target:=true input:=/campus_stop/input output:=/local_path/cmd_vel record:=true

停止後に機体前端から道路端までの距離を実測する。単独bag再生用は campus_stop.launch（既定の速度出力は /campus_stop/output）。診断トピックと圧縮画像を再生する。依存は配布元README参照。

### ノード120での低速接近（試験モード）

campus_stop.launch と campus_whill.launch で approach:=true を指定する。接近時のROI上端は0.75。判定対象には use_target_gate:=true を使用する。TEBは /campus_stop/input へ、停止ノードだけが最終速度トピックへ配信する構成で使用する。
例（検証用出力）：

    roslaunch road_edge_detector campus_stop.launch target_node:=120 once_per_target:=true approach:=true approach_speed:=0.05 approach_distance:=0.20 stop_y:=0.93 input:=/campus_stop/input output:=/campus_stop/output record:=false

検知時に既発行の速度を一度ゼロにし、次の前進指令から並進を上限速度に制限する。旋回速度は同じ比率で縮小し、後進・その場旋回・停止指令では前進しない。観測中の線の高さが stop_y に達するか、接近開始からの車輪オドメトリの積算並進距離が approach_distance に達すると手動解除待ちの停止になる。現在の画像での線の消失、弱い候補のみでの追跡、別の線への乗り換え、高さ差0.03超、角度差10°超、入力のタイムアウトでも停止する。サービス方式の解除先は /road_edge_stop/reset。approach:=false が従来の即時停止。速度・距離・高さの既定値はオフライン試験値。規定距離に対応する停止高さ・実際の制動距離は機体位置とカメラで別途測定する。

### Joyでの開始と道路端停止の解除

earthの既存ROS1版motion_decisionはstop/manualで起動する。自律走行の開始は従来どおり△で自律を選んで○でmove。×で停止、□で手動選択。道路端からの再開時、既に自律モードなら△を押し直す必要はない。道路端停止は速度経路でゼロを保持する。○の押下時に道路端ノード自身が既存の解除判定を呼び、成功後の次のプランナ指令から再開する。保持中に検知情報が古い場合は更新を待って押し直す。長押しは次の対象を解除しない。起動時に release_mode:=joy（既定）か release_mode:=service を選ぶ。joyでは○の押下だけで解除し、serviceでは○を購読せず、従来どおり rosservice call /road_edge_stop/reset で解除する。navigation.launch の引数は road_edge_release_mode。どちらでも×の停止は既存のmotion_decisionが担当する。
campus_whill.launchは対象別停止を既定で有効化する。campus_stop.launch単体はonce_per_target:=trueで有効化する。Joyの既定は /joy のbuttons[1]。変更引数は joy_topic と joy_start_button（navigation.launch では road_edge_joy_topic と road_edge_joy_start_button）。MotionDecision側のボタン割当は別設定である。
