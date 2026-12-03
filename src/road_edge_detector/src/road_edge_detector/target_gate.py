# -*- coding: utf-8 -*-
"""
判定したい道路端だけを出すためのゲート（v0.3 / v0.3.1 / v0.3.2）

ナビゲーションの「現在のノード番号」（地図のノード）を使い、判定したい道路端のノードの手前だけ
連続検出の結果を通す。時間やフレーム番号は使わない。

  - 判定区間: 現在のノードが [node - before, node + after] にある間だけ、その道路端の検知を出す
  - 判定区間に入ったら連続検出をやり直す（判定区間の外で追っていた線を持ち込まない）
  - 通過: 確定していた道路端が pass_y より下（手前）まで来た後に見えなくなる、または
          pass_jump 以上向こうの線に移ったら「通過した」とみなし、その判定区間ではそれ以降出さない
          （道路を渡り始めた後に見える、向こう側の道路端に釣られないため）。
          ノードが node - arm_before より手前のうちは通過にしない（近づく前に歩道の中の帯が
          画像の下に出ていっても、通過にしない）
  - 一度通過した、または判定区間を出た道路端は、ノードが判定区間より rearm_back 以上手前に戻るまで再び出さない
    （ナビのノードが前後に揺れても、渡った先で同じ道路端をもう一度出さないため）
  - 判定区間の手前側に出ただけ（2026-12-01、reenter_back。既定は使わない）: true にすると、通過と判断する前に、ノードが判定区間の
    始まりより手前に戻って判定区間を出たときは「判定区間を出た」にしない（判定区間に入り直せる。入り直したら連続検出をやり直す）。
    判定区間の始まりのノードの境目でナビのノードが揺れると（1129 03-51-48 で 125 → 124 → 125）、その道路端を判定しなくなるため
  - 遠くから追ってきた線だけ出す（v0.3.1）: 連続検出が追い始めた位置（y0）が acq_y より手前（画像の下）の線は出さない。
    判定したい道路端は、近づくにつれて画像の上から下りてくるので、いきなり手前に現れる線は歩道の中の線。
    ただし、判定区間の中で最後に出した位置の近く（-reacq_back〜+reacq_fwd）で見つけ直した線は出す
    （人に隠れて一度見失った道路端を、手前で見つけ直したとき）
  - pub_min_y より向こう（画像の上の端）の位置は出さない（v0.3.1。ROI の上の縁にかかった線は位置があいまいなため）
  - 見失った後の見つけ直し（2026-11-30、既定は使わない）: reacq_track を true にすると、判定区間の中で最後に「追っていた」位置
    （pub_min_y より向こうで、まだ出していない位置も含む）を基準にして、そこから -reacq_back〜+reacq_fwd + reacq_rate × 経過秒
    （reacq_time 秒まで）の位置で見つけ直した線も出す。遠くで追い始めた道路端を、近づく間（ロボットが速く動く間）に見失い、
    手前で見つけ直したときに「手前に急に現れた線」として止めないため。使うのは、ノードが道路端のノード + reacq_track_after
    までの間だけ（道路端より先では、影の縁や塗装の線を拾いやすいため。既定 0 = 道路端のノードまで）
  - 横断歩道の白線で確かめる（2026-12-01、confirm_paint。既定 0 = 使わない）: 1 以上にすると、追っている線の向こう
    （detector の cwp_start まで）に、横断歩道の白線（明るく表面のなめらかな塗装）が見える区間が confirm_paint 以上ある
    フレームだけ配信する（検知器の cwp_enable を true にしておく）。見えないフレームは配信しないが、見失ったことにはしない。
    すでに配信した同じ線（連続検出の同じ番号）なら、通過の判断に使う位置だけは進める（白線が一時的に見えなくなっても通過を判断できるように）。
    判定したい道路端の向こうには横断歩道があり、手前の影や石の帯の線の向こうには無いため
  - 横断歩道に入った（2026-12-01 夜、cross_stop。既定 0 = 使わない）: 1 以上にすると、ロボットのすぐ前（射影後の画像のいちばん下）に
    横断歩道の白線が見える帯（検知器の on_crosswalk。oncw_enable を true にしておく）が cross_stop 以上あるフレームが cross_frames 回
    続いたら、道路端を越えて横断歩道に入ったとみなす。そのとき、
      ・その判定区間でもう配信していれば「通過」にする（それ以降は配信しない。渡り始めた後の白線の縁や影を配信しないため）
      ・まだ一度も配信していなければ（cross_publish が true のとき）、そのフレームで 1 回だけ、ROI の下の縁の位置（bottom_y）を
        道路端として配信し、次のフレームで「通過」にする（それ以降、その判定区間では配信しない）。道路端を見落としたまま横断歩道に
        入っても、止まれるように（ユーザーの案 2026-12-01。「1 回配信すればそれで良い。後は通過判定としてその判定ノード区間は配信しない」）。
        cross_pub_time を 0 より大きくすると、その秒数の間配信を続けてから通過にする（configs/A085V・A085W は 1.0）
    使うのは、ノードが node - arm_before 以降のときだけ（通過の判断と同じ）
  - 道路端ごとの設定（v0.3.2）: targets の各項目に gate: {pass_y: ..., pub_min_y: ...} のように書くと、
    その道路端の判定区間の中だけ、上の値（pass_y, pass_jump, pass_from, arm_before, acq_y, reacq_back, reacq_fwd, pub_min_y,
    reacq_track, reacq_rate, reacq_time, reacq_track_after, confirm_paint, cross_stop, cross_frames, cross_publish,
    cross_pub_time）を変える。
    detector: / tracker: に書いた値は RoadEdgePipeline（pipeline.py）が、その判定区間の中の検知器・連続検出に使う
"""

GATE_KEYS = ("pass_y", "pass_jump", "pass_from", "arm_before", "acq_y", "reacq_back", "reacq_fwd", "pub_min_y",
             "reacq_track", "reacq_rate", "reacq_time", "reacq_track_after", "confirm_paint", "cross_stop",
             "cross_frames", "cross_publish", "cross_pub_time", "confirm_sig")
INT_KEYS = ("arm_before", "reacq_track_after", "confirm_paint", "cross_stop", "cross_frames", "confirm_sig")
BOOL_KEYS = ("reacq_track", "cross_publish")


class TargetGate(object):
    def __init__(self, targets, before=3, after=4, pass_y=0.90, pass_jump=0.15, arm_before=1, rearm_back=8,
                 pass_from=0.80, acq_y=0.75, reacq_back=0.03, reacq_fwd=0.08, pub_min_y=0.655,
                 reacq_track=False, reacq_rate=0.0, reacq_time=3.0, reacq_track_after=0, reenter_back=False,
                 confirm_paint=0, cross_stop=0, cross_frames=2, cross_publish=False, cross_pub_time=0.0, confirm_sig=0):
        """
        targets: [{"name": "E01", "node": 159, ("before": 3, "after": 3, "gate": {...}, "detector": {...},
                   "tracker": {...})}, ...]
        """
        defaults = dict(pass_y=float(pass_y), pass_jump=float(pass_jump), pass_from=float(pass_from),
                        arm_before=int(arm_before), acq_y=float(acq_y), reacq_back=float(reacq_back),
                        reacq_fwd=float(reacq_fwd), pub_min_y=float(pub_min_y), reacq_track=bool(reacq_track),
                        reacq_rate=float(reacq_rate), reacq_time=float(reacq_time),
                        reacq_track_after=int(reacq_track_after), confirm_paint=int(confirm_paint),
                        cross_stop=int(cross_stop), cross_frames=int(cross_frames), cross_publish=bool(cross_publish),
                        cross_pub_time=float(cross_pub_time), confirm_sig=int(confirm_sig))
        self.targets = []
        for k, t in enumerate(targets):
            gp = dict(defaults)
            for key, v in (t.get("gate") or {}).items():
                key = "arm_before" if key == "pass_arm_before" else key      # c2.yaml と同じ名前でも書ける
                if key not in GATE_KEYS:
                    raise ValueError("targets の %s の gate: に知らない名前 %s があります（使えるのは %s）" % (
                        t.get("name", "?"), key, ", ".join(GATE_KEYS)))
                gp[key] = int(v) if key in INT_KEYS else (bool(v) if key in BOOL_KEYS else float(v))
            self.targets.append(dict(name=str(t.get("name", "T%02d" % (k + 1))), node=int(t["node"]),
                                     before=int(t.get("before", before)), after=int(t.get("after", after)),
                                     index=k + 1, gp=gp, detector=dict(t.get("detector") or {}),
                                     tracker=dict(t.get("tracker") or {})))
        self.pass_y = float(pass_y)
        self.pass_jump = float(pass_jump)
        self.pass_from = float(pass_from)
        self.arm_before = int(arm_before)
        self.rearm_back = int(rearm_back)
        self.acq_y = float(acq_y)
        self.reacq_back = float(reacq_back)
        self.reacq_fwd = float(reacq_fwd)
        self.pub_min_y = float(pub_min_y)
        self.reacq_track = bool(reacq_track)
        self.reacq_rate = float(reacq_rate)
        self.reacq_time = float(reacq_time)
        self.reenter_back = bool(reenter_back)
        self.node = None
        self.done = set()           # 通過した、または判定区間を出た道路端（index）
        self.cur = None             # いま判定区間に入っている道路端
        self.passed = False
        self.last_y = None          # 判定区間の中で最後に出した位置
        self.min_y = None           # 判定区間の中で出した位置のうち、いちばん向こう（小さい値）
        self.last_pub_y = None      # 判定区間の中で最後に出した位置（見失っても消さない。見つけ直しの判定に使う）
        self.trk_y = None           # 判定区間の中で最後に追っていた位置（出していない位置も含む。reacq_track で使う）
        self.trk_t = None           # その時刻 [s]
        self._tid = None            # いま追っている線の番号（EdgeTracker.track_id）
        self._pub = True            # その線を出してよいか（遠くから追ってきた線か）
        self._pub_tid = None        # 最後に出した線の番号（confirm_paint で、白線が見えないフレームでも通過の判断を続けるため）
        self.blocked = False        # このフレームで、確定した線を「手前に急に現れた線」として出さなかったか
        self.unconfirmed = False    # このフレームで、線の向こうに横断歩道の白線が見えないので出さなかったか（confirm_paint）
        self.cross = ""             # このフレームの「横断歩道に入った」の扱い（cross_stop）: "stop" = 通過にした / "publish" = 代わりに配信した
        self._cross_n = 0           # ロボットのすぐ前に白線が見えるフレームが続いた回数
        self._fb_t0 = None          # 代わりの配信を始めた時刻（cross_publish）
        self._fb_n = 0              # 代わりの配信をしたフレームの数（時刻が分からないとき用）
        self._fb_y = None           # 代わりに配信する位置
        self._sig_min = (None, None)  # 色味で止めていた線の番号と、その間のいちばん向こうの位置（confirm_sig、2026-12-02）

    # ------------------------------------------------------------------
    def set_node(self, node):
        self.node = None if node is None else int(node)
        if self.node is None:
            return
        for t in self.targets:      # 判定区間より十分手前に戻ったら、もう一度出せるようにする
            if t["index"] in self.done and self.node < t["node"] - t["before"] - self.rearm_back:
                self.done.discard(t["index"])

    def _in(self, t):
        return t["node"] - t["before"] <= self.node <= t["node"] + t["after"]

    def _find(self):
        if self.cur is not None and self._in(self.cur):     # いまの判定区間の中にいる間はそのまま（通過後も）
            return self.cur
        for t in self.targets:
            if t["index"] not in self.done and self._in(t):
                return t
        return None

    def begin_frame(self):
        """
        画像 1 枚ごとに、連続検出の更新の前に呼ぶ。
        戻り値: 連続検出をやり直すべきか（新しい判定区間に入った）
        """
        if self.node is None:          # ノード番号が来ていない間は何もしない（end_frame は出さない）
            return False
        t = self._find()
        if self.cur is not None and (t is None or t["index"] != self.cur["index"]):
            back = (self.reenter_back and t is None and not self.passed
                    and self.node < self.cur["node"] - self.cur["before"])
            if not back:                            # 判定区間の手前側に出ただけなら入り直せる（reenter_back）
                self.done.add(self.cur["index"])    # 判定区間を出た
        new = t is not None and (self.cur is None or t["index"] != self.cur["index"])
        self.cur = t
        if new:
            self.passed = False
            self.last_y = None
            self.min_y = None
            self.last_pub_y = None
            self.trk_y = None
            self.trk_t = None
            self._tid = None
            self._pub = True
            self._pub_tid = None
            self._cross_n = 0
            self._fb_t0 = None
            self._fb_n = 0
            self._sig_min = (None, None)
        return new

    def end_frame(self, confirmed, y, track_id=None, y0=None, stamp=None, paint=None, oncw=None, bottom_y=None, sig=None):
        """
        連続検出の更新の後に呼ぶ。戻り値: (出すか, 位置)
        track_id, y0: EdgeTracker の track_id と y0（追っている線の番号と、最初に見つけた位置）。
                      省略すると「遠くから追ってきた線か」の判定をしない（v0.3 と同じ）
        stamp: 時刻 [s]（reacq_track の経過時間に使う。省略すると reacq_track の見つけ直しはしない）
        paint: 追っている線の向こうに横断歩道の白線が見えた区間の数（confirm_paint で使う。None = 分からない）
        oncw: ロボットのすぐ前に横断歩道の白線が見える帯の数（検知器の on_crosswalk。cross_stop で使う。None = 調べていない）
        bottom_y: ROI の下の縁の位置（検知器の bottom_y。cross_publish の配信に使う。None なら 1.0）
        sig: 追っている線の前後の色味が違うか（検知器の sig_ok。confirm_sig で使う。None = 分からない。2026-12-02）
        通過の判定は、確定していた線を見失った（または大きく向こうへ跳んだ）そのフレームで行う
        """
        self.blocked = False
        self.unconfirmed = False
        self.unconf_why = ""             # 配信しなかった理由（paint = 白線が見えない / sig = 前後の色味が同じ・分からない）
        self.cross = ""
        if self.node is None or self.cur is None or self.passed:
            return False, None
        t = self.cur
        g = t["gp"]                      # この道路端の設定（v0.3.2。書いていなければ全体の既定値）
        if g["cross_stop"] > 0:          # 横断歩道に入った（2026-12-01 夜）
            r = self._crossing(t, g, oncw, bottom_y, stamp)
            if r is not None:
                return r
        if confirmed and y is not None and track_id is not None and track_id != self._tid:
            self._tid = track_id         # 新しく確定した線: 出してよいかを決める
            self._pub = (y0 is None or y0 <= g["acq_y"] or
                         (self.last_pub_y is not None and
                          self.last_pub_y - g["reacq_back"] <= y0 <= self.last_pub_y + g["reacq_fwd"]) or
                         self._reacq_track_ok(g, y0, stamp))
        if confirmed and y is not None and not self._pub:
            self.blocked = True
            confirmed = False            # 手前に急に現れた線は、見えていないのと同じに扱う
        if confirmed and y is not None and stamp is not None:
            self.trk_y, self.trk_t = float(y), float(stamp)      # 出していなくても、追っていた位置を覚えておく
        armed = (self.node >= t["node"] - g["arm_before"] and self.min_y is not None
                 and self.min_y <= g["pass_from"])       # 向こうから手前まで追ってきた線だけ
        near = self.last_y is not None and self.last_y >= g["pass_y"]
        if confirmed and y is not None:
            if near and y < self.last_y - g["pass_jump"] and armed:
                self._pass()
                return False, None
            if y < g["pub_min_y"]:       # ROI の上の端にかかった線は、まだ出さない
                return False, None
            if g["confirm_paint"] > 0 and (paint is None or paint < g["confirm_paint"]):
                self.unconfirmed = True  # 向こうに横断歩道の白線が見えない線は出さない（見失ったことにはしない）
                self.unconf_why = "paint"
                if track_id is not None and track_id == self._pub_tid:
                    self.last_y = float(y)   # 出したことのある同じ線なら、通過の判断に使う位置だけ進める
                return False, None
            if g["confirm_sig"] > 0 and not sig:
                self.unconfirmed = True  # 道路端とその先のセット（前後の色味が違う線）でなければ出さない（2026-12-02）
                self.unconf_why = "sig"
                if track_id is not None and track_id == self._pub_tid:
                    self.last_y = float(y)
                if track_id is not None:     # 止めていた間の位置も、後でこの線を出したときの通過の判断（pass_from）に使う
                    self._sig_min = (track_id, min(float(y), self._sig_min[1]) if self._sig_min[0] == track_id else float(y))
                return False, None
            if track_id is not None and self._sig_min[0] == track_id:
                self.min_y = self._sig_min[1] if self.min_y is None else min(self.min_y, self._sig_min[1])
                self._sig_min = (None, None)
            self._pub_tid = track_id
            self.last_y = float(y)
            self.last_pub_y = float(y)
            self.min_y = float(y) if self.min_y is None else min(self.min_y, float(y))
            return True, float(y)
        if near and armed:
            self._pass()
        self.last_y = None             # 見失った（通過でなければ、次の確定を待つ）
        return False, None

    def _crossing(self, t, g, oncw, bottom_y, stamp):
        """横断歩道に入ったときの扱い（cross_stop）。戻り値: end_frame の戻り値にするもの（ふだんどおり続けるなら None）"""
        if self._fb_t0 is not None:      # 代わりの配信をした後（cross_pub_time 0 = 1 回だけ。次のフレームで通過にする）
            dt = (float(stamp) - self._fb_t0) if (stamp is not None and self._fb_t0 >= 0) else None
            if (g["cross_pub_time"] <= 0 or (dt is not None and dt > g["cross_pub_time"])
                    or (dt is None and self._fb_n >= 10 * g["cross_pub_time"])):
                self.cross = "stop"
                self._pass()
                return False, None
            self._fb_n += 1
            self.cross = "publish"
            return True, self._fb_y
        if self.node < t["node"] - g["arm_before"]:
            self._cross_n = 0
            return None
        self._cross_n = self._cross_n + 1 if (oncw is not None and oncw >= g["cross_stop"]) else 0
        if self._cross_n < max(1, g["cross_frames"]):
            return None
        if self.last_pub_y is None and g["cross_publish"]:     # まだ一度も配信していない → 代わりに配信する
            self._fb_t0 = float(stamp) if stamp is not None else -1.0
            self._fb_n = 1
            self._fb_y = float(bottom_y) if bottom_y is not None else 1.0
            self.last_pub_y = self._fb_y
            self.cross = "publish"
            return True, self._fb_y
        self.cross = "stop"              # もう配信している（または代わりの配信を使わない）→ 通過
        self._pass()
        return False, None

    def _reacq_track_ok(self, g, y0, stamp):
        """最後に追っていた位置から、経過時間に応じた範囲で見つけ直した線か（reacq_track）"""
        if not g["reacq_track"] or self.trk_y is None or stamp is None or y0 is None:
            return False
        if self.node > self.cur["node"] + g["reacq_track_after"]:      # 道路端より先では使わない
            return False
        dt = float(stamp) - self.trk_t
        if dt < 0.0 or dt > g["reacq_time"]:
            return False
        return self.trk_y - g["reacq_back"] <= y0 <= self.trk_y + g["reacq_fwd"] + g["reacq_rate"] * dt

    def _pass(self):
        self.passed = True
        self.last_y = None
        self.done.add(self.cur["index"])

    # ------------------------------------------------------------------
    @property
    def name(self):
        return self.cur["name"] if self.cur is not None else ""

    @property
    def index(self):
        return self.cur["index"] if self.cur is not None else 0

    @property
    def state(self):
        if self.cur is None:
            return "off"
        return "passed" if self.passed else "approach"

    @property
    def detector_overrides(self):
        """いまの判定区間の道路端の detector: の設定（判定区間の外・設定なしなら空の dict）"""
        return self.cur["detector"] if self.cur is not None else {}

    @property
    def tracker_overrides(self):
        """いまの判定区間の道路端の tracker: の設定（判定区間の外・設定なしなら空の dict）"""
        return self.cur["tracker"] if self.cur is not None else {}
