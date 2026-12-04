# 白線の待機列区間での走行（queue_zone）

白線（停止線）の手前では、ロボットが列を作って待つことがある。OmniVLA と TEB は止まっているロボットを避けて抜かそうとするので、
待機列区間の中だけ、次のように走らせる。

- 地図に記録された各ノード（サブゴール）の向きに合わせながら前進する
- 自分の車線に何かあれば、車間をあけて止まる。避けない
- 75 秒止まり続けたら通常のナビゲーションに任せる（ルール：90 秒止まり続けると失格）

トポロジカルマップ（`node_odometry.json`）は読むだけで、変更しない。

## 役割分担

| | 担当 |
|---|---|
| 待機列区間（[待機列を始めるノード, 白線停止ノード]）の指定 | `placenav.yaml` の `white_line.<地図名>.queue_sections` |
| 区間への出入り、白線の検知と停止、○での解除、白線を確認できないまま停止ノードを過ぎたときの停止 | 白線停止（`c2_stop_line` と `stop_line_stop`） |
| 区間内の走行（向き・車間・75 秒） | **queue_zone**（このノード） |

`enable_white_line_stop:=true`（既定）なら queue_zone も起動する（`queue_zone` の既定は白線停止を使うかどうかと同じ）。
`queue_zone:=false` にすると、以前の bridge 側の待機列の追従（OmniVLA の経路をなぞり、コストマップで 0.30 m で止まる）に戻る。

    roslaunch rwrc26_bringup navigation.launch                     # 白線停止 + queue_zone
    roslaunch rwrc26_bringup navigation.launch queue_zone:=false   # 白線停止 + bridge の待機列の追従

距離・秒数・速度などの変数はすべて `rwrc26_bringup/config/queue_zone.yaml` にある（別のファイルは `queue_zone_config:=...` で指定する）。

## 指令の流れ

    区間の外：      TEB ──────────────────────────────→ stop_line_stop → (road_edge_stop) → /local_path/cmd_vel
    区間の中：      queue_zone → /placenav_teb_bridge/queue_cmd_vel → stop_line_stop → ...   （TEB の指令は捨てる）
    75 秒経過後：   queue_zone が /stop_line_stop/queue_yield を true にし、TEB の指令が stop_line_stop を通る

- stop_line_stop は区間に入ると `/stop_line_stop/queue_active` を true にし、白線で止まって○で解除されると false に戻す。queue_zone はこれに合わせて動き始め、止まる
- queue_zone を使うときは bridge の待機列の追従（`queue_enabled`）を切る
- 白線での停止中は、queue_yield が true でも止まったまま（○で解除するまで）

## 区間内の動き

1. **向き**：前進しながら、今のサブゴールの記録された向きに合わせる
   - その向きが odom 上でどちらかは、heading_align の画像による向き（`/toponav/heading_align` の `source: image`、dpsi）から決める
   - サブゴールが進んだら、記録された向きの差だけ目標を回す。heading_align の予測と同じやり方
   - 画像の測定は、10 m 走るか、サブゴールが 8 ノード離れたら使わない
   - 画像の測定がないときは、局所位置推定のサブゴールの相対的な向きを使う。それもなければまっすぐ進む（`*_NO_HEADING`）
   - 横位置と、odom で測った位置は使わない。区間に入ったときの横ずれはそのまま残る
   - 向きの差が35°を超えたらその場で旋回し、15°未満になるまで続ける（曲がり角）
   - 区間に入るときの速度は /odom から引き継ぐので、入口で止まらない
2. **車間**：C2 の深度点群（`/c2/depth/points`）から測る
   - 1枚ごとに床面を当てはめ、カメラの高さ 0.6075 m に合うように縮尺を直す。UniK3D はおよそ2倍遠く出る
   - 車線（左右 0.5 m）の中で床から 0.15〜1.8 m の高さにある物を探し、前端からの距離を車間とする
   - 車間が `stop_gap`（1.5 m）以下なら停止する
   - `resume_gap`（2.0 m）を超えた状態が1秒続いたら再発進する。2.5 m まで減速する
   - 車間が画像の時刻から 1.0 秒より古い（点群が来ない、床が見えない）ときは停止する。短い途切れでは再発進までの1秒を数え直さない
3. **止まり続けたとき**
   - 前進しない状態が `stuck_time`（75 秒）続いたら、通常のナビゲーション（OmniVLA + TEB）に任せる（`NORMAL_NAV`）。止まっている理由は問わない
   - サブゴールが `resume_after_nodes`（1）進んだら、待機列モードに戻る。柱の先に列があれば、その後ろで止まる
   - `resume_after_nodes: 0` にすると、その区間では待機列モードに戻らない
4. 現在ノードが 1.5 秒届かない（`NO_LOCALIZATION`）か、TF が引けない（`NO_POSE`）ときはゼロを出す

## 確認用トピック（bag に記録される）

- `/queue_zone/status`（JSON）：状態、理由、サブゴール、向きの出所と向きの差、止まっている秒数（`still_s`）、通常のナビゲーションに任せているか（`yielding`）、車間、深度の縮尺
- `/queue_zone/gap`：車間 [m]
- `/stop_line_stop/queue_active`、`/stop_line_stop/queue_yield`

理由は次のとおり。

| 理由 | 意味 |
|---|---|
| `FOLLOW` | 記録された向きに合わせて前進中 |
| `FOLLOW_SLOW` | 前方の物に合わせて減速中 |
| `GAP_STOP` | 車間が停止距離以下なので停止 |
| `GAP_WAIT` | 再発進の条件を待っている |
| `GAP_UNKNOWN` | 車間を測れないので停止 |
| `ROTATE` | その場で旋回中 |
| `*_NO_HEADING` | 向きの基準がないので、まっすぐ進む |
| `NORMAL_NAV` | 止まり続けたので、通常のナビゲーションに任せている |
| `NO_LOCALIZATION` / `NO_POSE` | 現在ノード／TF がないので停止 |

## 検証（2026-12-02）

- `tests/test_queue_zone.py`（19件）：向きの基準と目標、旋回、車間による停止と再発進、区間の終了、止まり続けたとき（75秒で通常のナビゲーションに任せ、サブゴールが進んだら戻る／進む列では任せない／理由を問わず数える）、深度の縮尺によらない車間
- `src/rwrc26_bringup/test/test_road_edge_stop.py`：queue_yield（TEB の指令を通す／白線での停止は優先／区間の外では無視）
- 新しい取り付けの bag で車間を確かめた。屋内は 12/01、屋外はつくば 11/28
  - 床面に合わせた縮尺は 0.41〜0.80 だった
  - 3 m までは床の高さの誤差が ±0.01 m だった
  - 3 m より先は遠景が 3〜4 m に押し込まれるので、検知範囲を 2.5 m にした
  - 検知されたのは、人、壁、横断歩道にいた別のロボットだった
- 12/01 の bag で、ノードを ROS 上で開ループ再生した
  - 直線の区間では、目標の向きと実際に走った向きの差が中央値 3.3°だった
  - 人の前での GAP_STOP と、75 秒（試験では 5 秒）で通常のナビゲーションに任せてサブゴールが進むと戻ることを確認した
- 実機（12/02 夜、dkan 屋内）：GAP_UNKNOWN と GAP_WAIT を繰り返して進まなかった
  - 原因：numpy の行列計算が多スレッドで動き、負荷の高い PC で車間の計算が 1 回 6 ms → 約 400 ms に遅れていた（点群の半分しか処理できず、車間が古くなった）。さらに、途切れるたびに再発進までの1秒を数え直していた
  - 対策：ノード内で BLAS を1スレッドに固定（launch でも指定）、車間の有効期限を 1.0 秒に、途切れで再発進の待ちを数え直さない
  - その bag を負荷をかけて再生し、全フレームを処理して FOLLOW_SLOW になることを確認した

# 横断歩道区間での走行（crosswalk_zone）

横断歩道の上では OmniVLA + TEB を使わず、待機列区間と同じやり方（記録された各ノードの向きに合わせて前進、
向きの差が 35° を超えたらその場旋回）で直進する。待機列と違い、**車間では止まらない・減速しない**（深度点群も読まない）。

## 区間の指定

`placenav.yaml`（`placenav_dev*.yaml` も同じ）の `crosswalk_sections` に、地図名（topomap_dir の名前）ごとに
[横断歩道の手前のノード a, 渡り切ったノード b] を並べる。

    crosswalk_sections:
      whill_full_route_adaptive_c2_tsukuba_3.5: [[120, 123], [129, 132]]

- ノード a に着いてからノード b に着くまで（a < サブゴール番号 <= b）が区間。a に向かっている間（横断歩道の手前）は通常のナビゲーション
- 区間は番号順に、重ならないように並べる（隣り合う [120, 123], [123, 126] は可）。地図名がなければ区間なし
- launch の引数 `crosswalk_sections:=[[120,123]]` で yaml より優先して指定できる
- `crosswalk_zone:=false` でノードごと外れる（TEB の指令が直接 stop ノードへ行く）

## 指令の流れ

    区間の外：  TEB → /crosswalk_zone/input → crosswalk_zone（そのまま通す）→ (stop_line_stop) → (road_edge_stop) → /local_path/cmd_vel
    区間の中：         crosswalk_zone（自分の指令。TEB の指令は捨てる）    → (stop_line_stop) → (road_edge_stop) → ...

- crosswalk_zone は queue_zone.py の別インスタンス。設定は `queue_zone.yaml` を読んだ後に `crosswalk_zone.yaml` で上書きする（`use_gap: false` のみ）。
  最高速度などを横断歩道だけ変えたいときは `crosswalk_zone.yaml` に書く
- stop ノードより前にいるので、道路端での停止（road_edge_stop）と白線での停止はそのまま効く
- 向きの基準、`*_NO_HEADING`、`NO_LOCALIZATION`/`NO_POSE` での停止、75 秒動けないときに通常のナビゲーションに任せる（その場旋回が続いた場合など）のは待機列と同じ
- 状態は `/crosswalk_zone/status`（JSON、`section` に今の区間）で bag に記録される

## 検証（2026-12-04）

- `tests/test_queue_zone.py`：区間の検証と範囲（a < サブゴール <= b）、車間なしで物があっても・深度が測れなくても止まらない、向きの補正とその場旋回
- `test_navigation_launch.py`：TEB → crosswalk_zone → stop ノードのつなぎ方、yaml の地図名（`.` を含む）、引数での指定、`crosswalk_zone:=false`
- つくば 11/28 の bag（06-23-31、地図 tsukuba_under_adaptive_3.5_0.2618）で、直線区間 [47, 52] と [81, 93] を横断歩道区間に見立てて ROS 上で開ループ再生した
  - 区間の外では TEB の指令 3678 件がすべてそのまま出た。区間の中では自分の指令だけが出た（FOLLOW、向きは画像の測定）
  - 目標の向きと実際に走った向きの差は中央値 1.4〜1.5°、最大 10°
  - 区間内の速度は `max_speed` 0.30 m/s（記録の TEB は平均 0.38〜0.40 m/s）
