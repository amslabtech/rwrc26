# -*- coding: utf-8 -*-
"""
road_edge_detector.pipeline（v0.3.2）

1 枚の画像の検知（RoadEdgeDetector）・連続検出（EdgeTracker）・判定したい道路端だけを出す絞り込み（TargetGate）を
まとめて行うクラス。ROS に依存しないので、ROS ノード・評価ツール・ほかのプログラムから同じ処理を呼べる。

    import yaml, cv2
    from road_edge_detector.pipeline import RoadEdgePipeline
    pipe = RoadEdgePipeline(yaml.safe_load(open("config/c2.yaml")))
    out = pipe.process(img, stamp=t, node=current_node_idx)   # img: BGR 画像（numpy）
    if out.detected:
        print(out.target, out.normalized_y)                   # 判定している道路端と、画像中央の列での位置

道路端ごとの設定: config の targets の各項目に detector: / tracker: / gate: を書くと、その道路端の判定区間の中だけ、
検知器・連続検出・絞り込みのパラメータを変える（例: E06 の斜めの道路端）。名前は c2.yaml と同じ。
"""
import copy

from .detector import DEFAULT_PARAMS, EdgeTracker, RoadEdgeDetector
from .target_gate import TargetGate
from .visualize import published_pts

# c2.yaml の名前 → EdgeTracker の引数名
TRACKER_KEYS = (("detection_count_th", "count_th", int), ("max_jump", "max_jump", float), ("max_miss", "max_miss", int),
                ("track_gate", "gate", float), ("support_step", "support_step", float),
                ("far_switch", "far_switch", float), ("exit_y", "exit_y", float), ("exit_band", "exit_band", float),
                ("pending_gate", "pending_gate", float), ("pending_step", "pending_step", float),
                ("pending_max", "pending_max", int), ("last_gate", "last_gate", float),
                ("support_up", "support_up", float),
                # 線を 2 本以上同時に追う（2026-12-02、既定は使わない。targets の tracker: で道路端ごとに有効にする）
                ("multi_track", "multi", bool), ("multi_max", "multi_max", int), ("multi_paint", "multi_paint", int))


def detector_params(cfg, overrides=None):
    p = {k: cfg[k] for k in DEFAULT_PARAMS if k in cfg}
    for k, v in (overrides or {}).items():
        if k not in DEFAULT_PARAMS:
            raise ValueError("detector: に知らない名前 %s があります" % k)
        p[k] = v
    return p


def tracker_kwargs(cfg, overrides=None):
    c = dict(cfg)
    names = set(k for k, _, _ in TRACKER_KEYS)
    for k, v in (overrides or {}).items():
        if k not in names:
            raise ValueError("tracker: に知らない名前 %s があります（使えるのは %s）" % (k, ", ".join(sorted(names))))
        c[k] = v
    return {arg: conv(c[k]) for k, arg, conv in TRACKER_KEYS if k in c}


def gate_kwargs(cfg):
    kw = dict(before=int(cfg.get("target_before", 3)), after=int(cfg.get("target_after", 4)),
              pass_y=float(cfg.get("pass_y", 0.90)), pass_jump=float(cfg.get("pass_jump", 0.15)),
              arm_before=int(cfg.get("pass_arm_before", 1)), pass_from=float(cfg.get("pass_from", 0.80)),
              acq_y=float(cfg.get("acq_y", 0.75)), reacq_back=float(cfg.get("reacq_back", 0.03)),
              reacq_fwd=float(cfg.get("reacq_fwd", 0.08)), pub_min_y=float(cfg.get("pub_min_y", 0.655)),
              reacq_track=bool(cfg.get("reacq_track", False)), reacq_rate=float(cfg.get("reacq_rate", 0.0)),
              reacq_time=float(cfg.get("reacq_time", 3.0)), reacq_track_after=int(cfg.get("reacq_track_after", 0)),
              reenter_back=bool(cfg.get("reenter_back", False)), confirm_paint=int(cfg.get("confirm_paint", 0)),
              cross_stop=int(cfg.get("cross_stop", 0)), cross_frames=int(cfg.get("cross_frames", 2)),
              cross_publish=bool(cfg.get("cross_publish", False)), cross_pub_time=float(cfg.get("cross_pub_time", 0.0)),
              confirm_sig=int(cfg.get("confirm_sig", 0)))
    return kw


class PipelineOutput(object):
    """1 フレームの結果"""
    __slots__ = ("detected", "normalized_y", "pixel_y", "detected_raw", "raw_y", "target", "state", "passed",
                 "near_ignored", "unconfirmed", "line_paint", "on_crosswalk", "cross", "confirmed_ungated", "y_ungated",
                 "track_pts", "res", "node", "line_sig", "unconf_why")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))


class RoadEdgePipeline(object):
    def __init__(self, cfg, use_target_gate=None):
        """
        cfg: c2.yaml を読み込んだ dict
        use_target_gate: None なら cfg の use_target_gate（既定 true）。false ならノード番号で絞らない（v0.2 と同じ）
        """
        self.cfg = copy.deepcopy(cfg or {})
        if use_target_gate is None:
            use_target_gate = bool(self.cfg.get("use_target_gate", True))
        self.base_detector = RoadEdgeDetector(detector_params(self.cfg))
        self._detectors = {"": self.base_detector}
        self.gate = TargetGate(self.cfg.get("targets", []), **gate_kwargs(self.cfg)) if use_target_gate else None
        if self.gate is not None:       # 道路端ごとの検知器を先に作っておく（設定の誤りを起動時に見つけるため）
            for t in self.gate.targets:
                if t["detector"]:
                    self._detectors[t["name"]] = RoadEdgeDetector(detector_params(self.cfg, t["detector"]))
                tracker_kwargs(self.cfg, t["tracker"])
        self.tracker = EdgeTracker(**tracker_kwargs(self.cfg))
        self._trk_for = ""
        self._pts = None
        self._pts_y = None
        self._paint = (None, None)       # (追っている線の番号, その線の向こうに白線が見えた区間の数)。位置を保っているフレームで使う
        self._sig = (None, None)         # (追っている線の番号, その線の前後の色味が違うか)。同じく（2026-12-02）
        self._sig_pos = 0                # その線で「前後の色味が違う」が出た回数（sig_confirm_n で使う）
        # 線を 2 本以上同時に追う（multi_track、2026-12-02）: 配信している線とは別に追っている線と、入れ替えた線の番号
        self._aux = []
        self._last_out = False
        self._tid_next = 1000000
        self.promoted = False            # このフレームで、別に追っていた線に入れ替えたか

    # ------------------------------------------------------------------
    @property
    def target(self):
        return self.gate.name if self.gate is not None else ""

    def detector(self):
        """いまの判定区間の道路端に使う検知器（begin の後に呼ぶ）。連続検出がいま追っている位置も渡しておく（sig_exclude_track 用）"""
        d = self._detectors.get(self.target, self.base_detector)
        d.track_hint = self.tracker.y if self.tracker.y is not None else None
        return d

    def begin(self, node=None):
        """
        画像 1 枚ごとに、検知の前に呼ぶ。node: ナビの現在のノード番号（届いていなければ None）
        新しい判定区間に入ったら、その道路端の設定で連続検出をやり直す
        """
        if self.gate is None:
            return ""
        self.gate.set_node(node)
        new = self.gate.begin_frame()
        name = self.gate.name
        if new or name != self._trk_for:
            if new or self.gate.tracker_overrides or self._trk_for:
                self.tracker = EdgeTracker(**tracker_kwargs(self.cfg, self.gate.tracker_overrides))
                self._aux = []
            self._trk_for = name
        return name

    def update(self, res, stamp=None, orig_height=None):
        """検知の結果 res（RoadEdgeDetector.detect の戻り値）で、連続検出と絞り込みを進める"""
        conf, ty = self.tracker.update(res["found"], res["normalized_y"], res["support"], res["trusted"], stamp=stamp)
        self.promoted = False
        if (getattr(self.tracker, "multi", False) and self.gate is not None and self.gate.cur is not None
                and not self.gate.passed):
            if self._multi_step(res, stamp):           # 別に追っていた線に入れ替えた
                self.promoted = True
                conf = self.tracker.confirmed
                ty = self.tracker.y if conf else None
        elif self._aux:
            self._aux = []
        near_ignored = unconfirmed = False
        cross = ""
        paint = self._line_paint(res, conf, ty)
        sig = self._line_sig(res, conf, ty)
        unconf_why = ""
        if self.gate is not None:
            out, oy = self.gate.end_frame(conf, ty, self.tracker.track_id, self.tracker.y0,
                                          stamp=self.tracker._clock, paint=paint,
                                          oncw=res.get("on_crosswalk"), bottom_y=res.get("bottom_y"), sig=sig)
            unconf_why = getattr(self.gate, "unconf_why", "")
            near_ignored = bool(self.gate.blocked)
            unconfirmed = bool(self.gate.unconfirmed)
            cross = self.gate.cross
            state = self.gate.state
        else:
            out, oy = conf, (ty if conf else None)
            state = "approach" if conf else "off"
        out = bool(out)
        if out and cross == "publish":   # 横断歩道に入ったので代わりに配信している（cross_publish）: ROI の下の縁を描く
            self._pts = res.get("bottom_pts")
            self._pts_y = oy
        elif out:                        # 配信している線全体（デバッグ画像のマゼンタ）
            self._pts = published_pts(res, oy, self._pts, self._pts_y)
            self._pts_y = oy
        else:
            self._pts = self._pts_y = None
        self._last_out = out
        H = orig_height or (res.get("image_size") or (None, None))[1]
        return PipelineOutput(detected=out, normalized_y=float(oy) if out else None,
                              pixel_y=(float(oy) * H if (out and H) else None),
                              detected_raw=bool(res["found"]), raw_y=res["normalized_y"], target=self.target,
                              state=state, passed=(state == "passed"), near_ignored=near_ignored,
                              unconfirmed=unconfirmed, line_paint=paint, on_crosswalk=res.get("on_crosswalk"), cross=cross,
                              confirmed_ungated=bool(conf), y_ungated=(ty if conf else None), track_pts=self._pts,
                              res=res, node=(self.gate.node if self.gate is not None else None), line_sig=sig,
                              unconf_why=unconf_why)

    def process(self, img, orig_size=None, stamp=None, node=None):
        """begin → 検知 → update をまとめて行う。img: BGR 画像"""
        self.begin(node)
        res = self.detector().detect(img, orig_size)
        H = orig_size[1] if orig_size else img.shape[0]
        return self.update(res, stamp=stamp, orig_height=H)

    def _line_paint(self, res, conf, ty):
        """
        追っている線の向こうに横断歩道の白線が見えた区間の数（検知器の cw_paint。2026-12-01、confirm_paint で使う）。
        このフレームの候補のうち、追っている位置から 0.004 以内の線の値。連続検出が位置を保っているだけのフレームは、
        同じ線の直前の値を使う。分からなければ None
        """
        if not conf or ty is None:
            self._paint = (None, None)
            return None
        tid = self.tracker.track_id
        best = None
        for c in res.get("cands") or ():
            if "cw_paint" in c and abs(c["norm_y"] - ty) <= 0.004 and (best is None or
                                                                       abs(c["norm_y"] - ty) < abs(best["norm_y"] - ty)):
                best = c
        if best is not None:
            v = int(best["cw_paint"])
        elif self.tracker.hold and self._paint[0] == tid:
            v = self._paint[1]
        else:
            v = None
        self._paint = (tid, v)
        return v

    def _line_sig(self, res, conf, ty):
        """
        追っている線の前後の色味が違うか（検知器の sig_ok。2026-12-02、confirm_sig で使う）。_line_paint と同じく、追っている位置から
        0.004 以内の候補の値。位置を保っているだけのフレームは同じ線の直前の値。分からなければ None
        """
        if not conf or ty is None:
            self._sig = (None, None)
            return None
        tid = self.tracker.track_id
        best = None
        for c in res.get("cands") or ():
            if "sig_ok" in c and abs(c["norm_y"] - ty) <= 0.004 and (best is None or abs(c["norm_y"] - ty) < abs(best["norm_y"] - ty)):
                best = c
        p = self.detector().p
        need_full = bool(p.get("sig_need_full", True))
        need_n = int(p.get("sig_confirm_n", 0) or 0)
        if self._sig[0] != tid:
            self._sig = (tid, None)
            self._sig_pos = 0
        prev = self._sig[1]
        if need_n > 0 and self._sig_pos >= need_n:
            v = True                     # この線は「前後の色味が違う」が need_n 回出た（以後ずっと道路端のセット）
        elif best is not None and (best.get("sig_full", True) or not need_full):
            v = bool(best["sig_ok"])     # 帯の手前まで測れた判定（覚えておく）
            if need_n > 0:
                self._sig_pos += int(v)
                v = self._sig_pos >= need_n
        else:
            v = prev                     # 測れない・位置を保っているだけ: 同じ線の前の判定（無ければ分からない）
        self._sig = (tid, v)
        return v

    def _paint_at(self, res, y):
        """位置 y の線の向こうに横断歩道の白線が見えた区間の数（その位置から 0.004 以内の候補の cw_paint。無ければ None）"""
        best = None
        for c in res.get("cands") or ():
            if "cw_paint" in c and c["cw_paint"] is not None and c["cw_paint"] >= 0 and abs(c["norm_y"] - y) <= 0.004 and (
                    best is None or abs(c["norm_y"] - y) < abs(best["norm_y"] - y)):
                best = c
        return int(best["cw_paint"]) if best is not None else None

    def _multi_step(self, res, stamp):
        """
        線を 2 本以上同時に追う（multi_track、2026-12-02）。配信に使う連続検出（self.tracker）とは別に、道路端に選べる線
        （res["lines"]）を multi_max 本まで追う（遠くの線から）。配信していないときに、別に追っている線のうち
          - 連続検出で確定している / 配信している線より向こう（画像の上。配信に使う線が確定していなければ問わない）
          - 配信を始める位置（pub_min_y）より手前まで来ている / 遠くから追ってきた（追い始めが acq_y より向こう）
          - 線の向こうに横断歩道の白線が見える区間が multi_paint 以上（検知器の cwp_enable が必要）
        の線があれば、配信に使う線をそれに入れ替える（いちばん手前のもの）。戻り値: 入れ替えたか
        """
        tr = self.tracker
        lines = res.get("lines")
        if lines is None:                # 保存した検知結果（2026-12-02 より前の det.pkl）から作る
            sup = [s_[0] for s_ in res.get("support") or ()]
            lines = [(c["norm_y"], c.get("step", 0.0), i) for i, c in enumerate(res.get("cands") or ())
                     if c.get("ok") and any(abs(c["norm_y"] - y) < 1e-9 for y in sup)]
        free = sorted(float(l[0]) for l in lines)
        used = [tr.y] if tr.y is not None else []
        free = [y for y in free if all(abs(y - u) > 0.02 for u in used)]
        support = res.get("support") or ()
        kept = []
        for a in sorted(self._aux, key=lambda a: -a.count):
            if a.y is None:
                continue
            t_now = float(stamp) if stamp is not None else a._clock + 0.1
            dt = (t_now - a.t_last) if a.t_last is not None else 0.1
            pred = a.y + a.v * min(dt, 1.0)
            tol = a.gate if a.confirmed else a.max_jump
            near = [y for y in free if abs(y - pred) <= tol or abs(y - a.y) <= a.last_gate]
            if near:
                y = min(near, key=lambda v: abs(v - pred))
                free.remove(y)
                a.update(True, y, support, False, stamp=stamp)
            else:
                a.update(False, None, support, False, stamp=stamp)
            if a.y is not None and all(abs(a.y - u) > 0.02 for u in used):
                used.append(a.y)
                kept.append(a)
        kw = tracker_kwargs(self.cfg, self.gate.tracker_overrides)
        for y in free:                   # 新しく追い始める（遠くの線から）
            if len(kept) >= tr.multi_max:
                break
            if all(abs(y - u) > 0.03 for u in used):
                a = EdgeTracker(**kw)
                a.update(True, y, support, False, stamp=stamp)
                kept.append(a)
                used.append(y)
        self._aux = kept
        if self._last_out:
            return False
        g = self.gate.cur["gp"]
        best = None
        for a in self._aux:
            if not a.confirmed or a.y is None:
                continue
            if tr.confirmed and tr.y is not None and not (a.y < tr.y - 0.01):
                continue
            if a.y < g["pub_min_y"] or (a.y0 is not None and a.y0 > g["acq_y"]):
                continue
            pnt = self._paint_at(res, a.y)
            if pnt is None or pnt < tr.multi_paint:
                continue
            if best is None or a.y > best.y:
                best = a
        if best is None:
            return False
        old = self.tracker
        self._aux.remove(best)
        if old.y is not None and len(self._aux) < old.multi_max:
            self._aux.append(old)
        self.tracker = best
        self.tracker.track_id = self._tid_next
        self._tid_next += 1
        return True

    def reset(self):
        """連続検出をやり直す（~enable で止めたときなど）"""
        self.tracker.reset()
        self._aux = []
        self._last_out = False
        self._pts = self._pts_y = None
        self._paint = (None, None)
        self._sig = (None, None)
