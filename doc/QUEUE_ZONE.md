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
   - 車間が測れない状態（点群が来ない、床が見えない）が 0.6 秒続いたら停止する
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
- 実機ではまだ試していない
