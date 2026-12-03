# -*- coding: utf-8 -*-
"""
road_edge_detector.detector

道路端（歩道と車道の境界）を画像から検知する処理の本体。
ROS に依存しないので、ROS ノード (scripts/road_edge_detector_node.py) と
評価スクリプト (scripts/evaluate_bag.py) の両方から同じ処理を呼び出せる。

処理の流れ
  1. 画像を process_width まで縮小し、ROI（台形）を長方形に射影変換する
  2. 明るさ(L)チャンネルに CLAHE とぼかしをかけ、LSD で線分を抽出する
  3. ほぼ横向きの線分のうち、端が近く向きがそろったものをつないで「長い線」にする
     （高さの違う線はつながない。広角の歪みで曲がった線は 2 次曲線で表す）
  4. 横方向に十分長い線を境界の候補にする
  5. 候補の上側・下側に帯を取り、明るさ・色・模様の差（段差の強さ）を区間ごとに測る
     - 線から少し離れた帯でも差が残ることを条件にして、細い白線などを除外する
     - 境界の向こう側の方が「今いる路面（ROI の下端）」と違うことを確かめる
  6. 横断歩道の白線を探す（v0.2）。明るい帯（上の縁と下の縁の組）が同じ明るさで 2 本以上並んでいるか、
     両側が同じ路面の、とても明るい帯が 1 本あれば「横断歩道」とみなす
     - 横断歩道があれば、いちばん手前の白線より手前で、白線にいちばん近い境界を道路端とする
       （道路端が弱くても、白線や向こう側の道路端と間違えないため。条件は通常より緩い）
     - 横断歩道がなければ、条件を満たす候補のうち、十分に強いもので一番手前（ロボット側）のものを道路端とする
  7. 画像中央の列で、その線が写っている縦位置を pixel_y / normalized_y とする
  8. 連続検出（EdgeTracker）で、数フレームそろった位置だけを「確定」として配信する（v0.2 で改良）
"""
import math
import struct
import warnings

import cv2
import numpy as np
from pylsd.lsd import lsd

# --------------------------------------------------------------------------
# パラメータの既定値（config/c2.yaml と同じ値）
# --------------------------------------------------------------------------
DEFAULT_PARAMS = {
    # 処理解像度
    "process_width": 720,          # 処理する画像の幅 [px]（C2 の 2880 の 1/4）

    # ROI（台形）。roi_units が normalized なら 0〜1、pixel なら入力画像のピクセル座標
    "roi_units": "normalized",
    "roi_upper_left": [0.30, 0.65],
    "roi_upper_right": [0.70, 0.65],
    "roi_lower_left": [0.00, 0.98],
    "roi_lower_right": [1.00, 0.98],

    # 線分抽出（LSD）
    "clahe_clip": 2.0,
    "clahe_grid": 4,
    "blur_ksize": 5,
    "lsd_scale": 0.6,
    "seg_min_len": 0.03,           # 線分の最小長（射影後の幅に対する割合）
    "max_angle": 35.0,             # 横向きとみなす傾き [deg]

    # 線分の連結
    "link_angle": 12.0,            # つなぐ線分同士の角度差の上限 [deg]
    "link_dist": 0.012,            # つなぐときの縦ずれの上限（射影後の高さに対する割合）
    "link_gap": 0.20,              # つなぐときの横の隙間の上限（射影後の幅に対する割合）
    "min_coverage": 0.35,          # 候補に必要な横方向の長さ（射影後の幅に対する割合）
    "max_rms": 0.015,              # 曲線への当てはまりの誤差の上限（高さに対する割合）

    # 境界の上下の見た目の差
    "band_gap": 0.012,             # 境界から帯までの隙間（高さに対する割合）
    "band_gap2": 0.035,            # 細い帯を除外するための、離れた位置の隙間
    "band_width": 0.040,           # 帯の厚さ（高さに対する割合）
    "n_bins": 8,                   # 線を何区間に分けて測るか
    "sigma_L": 18.0,               # 明るさの差の目安（Lab の L, 0〜255）
    "sigma_ab": 8.0,               # 色の差の目安（Lab の a,b）
    "sigma_T": 0.45,               # 模様の差の目安（勾配の強さの比の対数）
    "ref_height": 0.12,            # 「今いる路面」とみなす ROI 下端の帯の高さ

    # 道路端の選び方
    "step_th": 2.0,                # 区間ごとの段差の強さの閾値
    "own_th": 0.0,                 # 区間ごとの「今いる路面との差」の閾値
    "pass_ratio": 0.6,             # 両方の条件を満たす区間の割合の下限
    "rel_th": 0.3,                 # 画像内で一番強い境界に対する相対的な強さの下限
    # 同じ舗装の中の帯（2026-11-30、既定は使わない）。線のずっと先（beyond_gap）の帯と、線のすぐ手前の帯の、明るさを除いた差
    # （色と模様）が beyond_th より小さい線は、道路端ではなく「同じ舗装の中の明るい帯」（歩道を横切る石の帯など）として除く。
    # 明るさを使わないのは、晴れの日の影で「帯の先が違う路面」に見えないようにするため
    "beyond_gap": 0.0,             # 線のずっと先の帯までの隙間（高さに対する割合。0 = 使わない。E02 の石の帯には 0.16）
    "beyond_th": 1.5,              # 差の下限（帯の先が同じ舗装なら 0.3〜1.2、本物の道路端なら 1.9〜4.9 だった）
    # 歩道を横切る石の帯（2026-12-01、既定は使わない。E02 の手前で、道路端と誤判定しやすい線。targets の detector: で有効にする）。
    # 線のすぐ向こうに、決まった幅（strip_wmin〜strip_wmax）の、両側より明るい帯があり、その先 strip_look の中に
    # 横断歩道の白線（幅 strip_paint_w 以上の明るい塗装）が無い線は、道路端ではなく「歩道を横切る石の帯の手前の縁」として除く。
    # E02 の道路端も、線のすぐ向こうが同じくらいの幅の明るい帯に見えるが、その先に横断歩道の白線がある（そこで見分ける）。
    # 帯の先 strip_look まで ROI の中に見えない区間は判断しない（遠くの線は除かない）。明るさは帯の周りとの差だけを使う（晴れ・曇りで色が変わるため）
    "strip_enable": False,
    "strip_wmin": 0.068,           # 帯の幅の下限（射影後の高さに対する割合。E02 の石の帯は 0.076〜0.087 = 20〜23 画素）
    "strip_wmax": 0.091,           # 帯の幅の上限
    "strip_dL": 10.0,              # 帯が手前・向こうの舗装より明るい差の下限（Lab の L, 0〜255）
    "strip_frac": 0.5,             # 帯に見える区間（線を n_bins に分けたもの）の割合の下限
    "strip_look": 0.38,            # 帯の先、横断歩道の白線を探す長さ（高さに対する割合。白線は帯の先 17〜66 画素から始まっていた）
    "strip_paint_dL": 45.0,        # 白線とみなす明るさ（手前と帯の向こうの舗装より、これ以上明るい）
    "strip_paint_w": 0.11,         # 白線とみなす幅の下限（高さに対する割合。石の帯の幅より十分広く）
    "strip_paint_bins": 2,         # 白線が見える区間がこの数以上なら、帯の線にしない
    # 線の向こうの横断歩道の白線（2026-12-01、既定は使わない。targets の detector: で有効にし、gate: の confirm_paint で使う）。
    # 線を n_bins に分けた区間ごとに、線の向こうの明るさの縦の並びを取り、線から cwp_start までの所から始まる、
    # 明るさ cwp_L 以上が cwp_len 以上続く所があり、そこの明るさの勾配（表面の模様の細かさ）の中央値が cwp_G 以下なら
    # 「横断歩道の白線が見える区間」と数える（cw_paint）。塗装は明るく表面がなめらか。日なたの歩道や石の帯は模様があり、影は暗い
    "cwp_enable": False,
    "cwp_L": 110.0,                # 白線とみなす明るさの下限（Lab の L, 0〜255。白線は曇りで 131〜160、晴れで 150〜186 だった）
    "cwp_G": 20.0,                 # 白線とみなす、明るい所の勾配の中央値の上限（白線 3〜16、日なたの歩道・石の帯 22〜45 だった）
    "cwp_len": 0.114,              # 白線とみなす長さの下限（射影後の高さに対する割合。30 画素。石の帯の幅 20〜23 画素より長く）
    "cwp_start": 0.38,             # 白線が始まる位置の上限（線からの距離。高さに対する割合。100 画素。E02 の道路端では 91 画素まで、
                                   #   E01 の道路端のブロックの列の手前の縁では 162 画素までだった（E01 は targets で広げる））
    "cwp_look": 0.76,              # 線の向こう、明るさを調べる長さ（高さに対する割合。200 画素）
    # （2026-12-01 夜）画像の明るさ・かすみ・ぼけが変わっても日なたの歩道を白線にしないための条件（既定は使わない = A085T と同じ）。
    # 明るさの値そのもの（cwp_L）と模様の細かさ（cwp_G）だけだと、画像をかすませる・少しぼかすと、影の向こうの日なたの歩道が
    # 「明るくなめらか」になって白線に見え、暗くすると白線が cwp_L に届かない（保存した画像を変えて試した）
    "cwp_rel": 0.0,                # 白線とみなす明るさ = 線の向こうの明るさの 10 パーセンタイル + cwp_rel ×（90 − 10 パーセンタイル）
                                   #   （0 = 使わない。使うときも cwp_L 以上は求める）
    "cwp_cmin": 0.0,               # 線の向こうの明るさの幅（90 − 10 パーセンタイル）の下限（白線とアスファルトの差。かすみで小さくなる）
    "cwp_tau": 0.0,                # 白線の勾配の中央値 ÷ 明るさの幅 の上限（模様の細かさを、周りとの明るさの差で割ったもの。0 = 使わない）
    "cwp_bmax": None,              # 白線の黄み（Lab の b。128 を 0 とした値）の上限（日なたの歩道は +6〜+12、白線は -30〜+3 だった。None = 使わない）
    "cwp_brel": None,              # 白線の黄みが、線の向こうのほかの所より強い差の上限（カメラの色合わせが変わっても使えるように。None = 使わない）
    # ロボットのすぐ前の横断歩道の白線（2026-12-01 夜、既定は使わない。targets の detector: で有効にし、gate: の cross_stop で使う）。
    # 射影後の画像を n_bins の縦の帯に分け、帯ごとに、画像のいちばん下の行から上へ続く明るい所を探す。白線とみなす条件
    # （明るさ・模様の細かさ・黄み）は上の cwp_*（cwp_L, cwp_G, cwp_rel, cwp_cmin, cwp_tau, cwp_bmax, cwp_brel）と同じ。
    # 明るさの幅（10〜90 パーセンタイル）は、その帯の画像の上から下まで全体で測る
    "oncw_enable": False,
    "oncw_len": 0.076,             # 下の縁から続く白線の長さの下限（高さに対する割合。20 画素）
    "oncw_maxlen": 0.42,           # その長さの上限（110 画素。ロボットのすぐ前の横断歩道の白線 1 本は 65〜80 画素に見えた。
                                   #   歩道の脇の壁のように、画像の上までずっと明るくなめらかな所は数えない）
    "oncw_tau": None,              # この判定だけの cwp_tau（None = cwp_tau と同じ）
    "oncw_bmax": None,             # この判定だけの cwp_bmax（None = cwp_bmax と同じ）
    "oncw_brel": None,             # この判定だけの cwp_brel（None = cwp_brel と同じ。2026-12-03: 線の向こうの白線の条件だけを変えて試すため）
    # 影の縁を除く（2026-12-02、既定は使わない。targets の detector: で道路端ごとに有効にする）。
    # 線のすぐ向こう・すぐ手前の帯（band_gap・band_width の帯）のうち、暗い側の明るさが明るい側の shadow_ratio 倍より暗く、
    # 暗い側の色が青い（Lab の b が明るい側より shadow_db 以上小さい）線は、影の縁として道路端の候補から除く（区間ごとの値の中央値）。
    # ユーザーが影と判断した線は 0.08〜0.52 倍・b が 5〜17 小さく、正しい道路端は 0.29 倍以上だった（11/28・11/29 の bag。eval/feat）
    "shadow_enable": False,
    "shadow_ratio": 0.25,
    "shadow_db": 4.0,
    # （2026-12-03、既定は使わない）影の縁に見える線でも、線の向こうに横断歩道の白線が見える区間（cw_paint）が shadow_keep_paint 以上なら
    # 除かない（白線の縁とセットで揃った道路端を、影の除外より優先する。道路端や白線の縁にちょうど影がかかっているとき用）。
    # 0 = 使わない。cwp_enable が必要。gate の confirm_paint と同じ値にする。残した線は shadow_kept = True（デバッグ画像では青の点線）
    "shadow_keep_paint": 0,
    # 線の向こうの路面を見る（2026-12-02、既定は使わない。targets の detector: で道路端ごとに有効にする）。
    # 線のずっと先（surf_gaps の隙間。厚さは band_width）の帯と、線の手前の帯（band_gap2 の帯）を比べ、測れた隙間がすべて
    # 「明るさの比の対数 < surf_dL」かつ「模様の細かさ（勾配 ÷ 明るさ）の比の対数 < surf_dT」なら、線の向こうも手前と同じ路面
    # （歩道を横切る帯・継ぎ目など）として道路端の候補から除く。測れた隙間が surf_min_gaps 未満の線（遠くの線）は除かない。
    # 正しい道路端は線の先が車道・白線なので、どこかの隙間で差が出る
    "surf_enable": False,
    "surf_gaps": [0.16, 0.20, 0.25],
    "surf_dL": 0.15,
    "surf_dT": 0.30,
    "surf_min_gaps": 2,
    # 道路端とその先のセット（2026-12-02、既定は使わない。targets の detector: で sig_enable にし、gate: の confirm_sig で使う）。
    # 線の手前（sig_near の範囲）と線の先（sig_far の範囲。射影後の高さに対する割合）の色味を区間ごとに比べ、
    # 色味の差 D = √((色の比の差 / sig_wc)² + (明るさの比の対数 / sig_wl)²) が sig_th 以上の区間が sig_frac 以上なら「前後の色味が違う線」。
    #   色の比 = (log(R/G), log(B/G))。同じフレームの 2 か所の差なので、カメラの明るさや光の色（晴れ・曇り）は打ち消され、どの色でも使える。
    #   影で変わる向き（sig_dir。影の見本から求めた (log(R/G), log(B/G)) の向き）の成分は sig_ws 倍にして数える。sig_wl 0 = 明るさを使わない
    # E02 の「道路端と誤検知しやすい線」は線の前後が同じ舗装なので差が小さい。正しい道路端は線の先が車道で差が大きい（eval/sig）
    "sig_enable": False,
    "sig_near": [0.023, 0.080],    # 線のすぐ手前の範囲（6〜21 画素）
    "sig_near2": [0.114, 0.182],   # 線の手前の、帯の幅を飛ばした範囲（30〜48 画素。None = 使わない）。線のすぐ手前が帯（帯の奥の縁の線）でも、
                                   #   帯の手前の舗装と比べられるように。区間ごとの差は、すぐ手前・帯の手前の両方との差の小さい方
    "sig_far": [0.114, 0.182],     # 線の先の範囲（30〜48 画素。E02 の道路端の帯 20〜28 画素の先）
    "sig_need_full": True,         # true なら、帯の手前（sig_near2）まで測れたフレームの判定だけを使う（追っている線ごとに覚えておく。
                                   #   ROI の下の方では sig_near2 が画面の外になるので、遠くから追ってきたときの判定を使う）
    "sig_confirm_n": 2,            # 1 以上: 追っている線で「前後の色味が違う」がこの回数出たら、その線は以後ずっと道路端のセットとする
                                   #   （0 = いちばん新しい判定を使う）
    "sig_wc": 0.03,                # 色の比の差の目安
    "sig_ws": 0.3,                 # 影で変わる向きの成分の重み
    "sig_dir": [-0.266, 0.964],    # 影で変わる向き（暗い側 − 明るい側の (log(R/G), log(B/G))）
    "sig_wl": 0.15,                # 明るさの比の対数の目安（0 = 明るさを使わない）
    "sig_th": 1.5,                 # 色味の差のしきい値（これ以上の区間を「前後の色味が違う」と数える。E02 の 5 か所で 1.0〜1.5 を比べた）
    "sig_frac": 0.5,               # 「前後の色味が違う」区間の割合の下限
    "sig_min_bins": 3,             # 測れた区間がこれ未満なら分からない（線の先が ROI の外。遠くの線）
    # 前後の色味が同じ線を除く（2026-12-02 ユーザー: 道路端を探しながら、道路端と思われる線（そのフレームで選んだ赤の線）を見つけたら
    #   その前後の色味を調べ、同じ色味ならその線を除く。判定（配信するか）の段階では調べない）。sig_enable が false でも使える:
    #   そのときは、選んだ線だけを測り（測れて「前後が同じ」なら除いて選び直す。sig_exclude_max 回まで）、ほかの線は測らない
    "sig_exclude": False,
    "sig_exclude_max": 3,          # 1 フレームで選び直す回数の上限
    "sig_exclude_track": False,    # true なら、連続検出がいま追っている線（赤に選ばれず弱い線として追っている線も）も測り、同じ色味なら除く
    "band_ext": 0.035,             # 選んだ線の手前この範囲（正規化 y）に有効な線があれば寄せる

    # 横断歩道の白線（v0.2）
    "cw_enable": True,             # 白線を手がかりに道路端を選ぶか
    "cw_dL": 30.0,                 # 白線の縁とみなす、線の両側の明るさ（L, 0〜255）の差
    "cw_Lmin": 120.0,              # 白線の明るさの下限
    "cw_dLsame": 20.0,             # 同じ横断歩道の白線どうしの明るさの差の上限
    "cw_hmax": 0.12,               # 白線 1 本の高さの上限（正規化 y）
    "cw_gap_ratio": 2.5,           # 白線どうしの隙間の上限（白線の高さに対する倍率）
    "cw_min_stripes": 2,           # 横断歩道とみなす白線の本数
    "cw_single": True,             # 白線が 1 本しか見えていなくても、次の条件なら横断歩道とみなす
    "cw_single_L": 145.0,          #   白線の明るさの下限
    "cw_single_dL": 50.0,          #   白線と周りの路面の明るさの差の下限
    "cw_single_same": 12.0,        #   白線の向こう側と手前側の路面の明るさの差の上限
    "cw_margin": 0.003,            # 白線の手前の縁からこれ以上手前の線だけを道路端の候補にする（正規化 y）
    "cw_search": 0.2,              # 白線の手前の縁から道路端を探す範囲（正規化 y）
    "cw_step_th": 1.0,             # 白線の手前で道路端に求める段差の強さの下限（通常の step_th より緩い）

    # 点字ブロック（v0.3.1）。線のすぐ向こう側か手前側が黄色の線は、点字ブロックの縁なので道路端にしない
    "tactile_enable": True,
    "tactile_db": 15.0,            # 黄色とみなす色（Lab の b を 128 を 0 として）の下限
    "tactile_amin": -8.0,          # 黄色とみなす色の a（128 を 0 として）の下限（緑のフェンスや草を除くため）
    "tactile_frac": 0.5,           # 線の片側の帯のうち、黄色の画素がこの割合以上なら点字ブロックの縁

    # 白い塗装の縁を除く（v0.3.2。既定は使わない。E06 のように横断歩道の白線や車線の白線が道路端のすぐ向こうにある場所で、
    # targets の detector: で有効にする）。線の片側が paint_L 以上に明るく、反対側より paint_dL 以上明るければ塗装の縁
    "paint_exclude": False,
    "paint_L": 145.0,
    "paint_dL": 50.0,

    # 道路端の傾きの範囲（v0.3.2。既定は制限なし。交差点の角のように、道路端が決まった向きに斜めに見える場所で
    # targets の detector: に書く）。元画像での傾き [deg]。正 = 右へ行くほど手前（画像の下）に下がる線
    "edge_angle_min": None,
    "edge_angle_max": None,

    # 曲がった・斜めの道路端の続き（v0.3.1。表示用。配信する位置 pixel_y は変えない）
    # 見つけた線の両端から、向きがなめらかにつながる線分（横向きでないものも含む）をたどって、線を延ばして描く
    "extend_enable": True,
    "extend_link": 0.05,           # 線の端と次の線分の端の距離の上限（射影後の幅に対する割合）
    "extend_turn": 35.0,           # 1 回に曲がってよい角度 [deg]
    "extend_max_angle": 75.0,      # たどる線分の傾きの上限（射影後の画像で、横から測った角度）[deg]
    "extend_steps": 8,             # たどる線分の数の上限（片側）
}


def merge_params(params=None):
    """既定値に上書きした辞書を返す（知らないキーは無視せず残す）"""
    p = dict(DEFAULT_PARAMS)
    if params:
        p.update(params)
    return p


# --------------------------------------------------------------------------
# 画像のデコード
# --------------------------------------------------------------------------
_REDUCED_FLAGS = {1: cv2.IMREAD_COLOR, 2: cv2.IMREAD_REDUCED_COLOR_2,
                  4: cv2.IMREAD_REDUCED_COLOR_4, 8: cv2.IMREAD_REDUCED_COLOR_8}


_SOF_MARKERS = (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF)


def _sof_size(b, i):
    """b[i] = 0xFF, b[i+1] = SOF マーカーの位置から (width, height) を読む。おかしな値なら None"""
    if i + 10 > len(b):
        return None
    seg_len = struct.unpack(">H", b[i + 2:i + 4])[0]
    precision = b[i + 4]
    h, w = struct.unpack(">HH", b[i + 5:i + 9])
    ncomp = b[i + 9]
    if precision in (8, 12, 16) and ncomp in (1, 3, 4) and seg_len == 8 + 3 * ncomp and w > 0 and h > 0:
        return w, h
    return None


def jpeg_size(data):
    """JPEG のヘッダから (width, height) を読む。読めなければ None"""
    b = bytes(data)
    n = len(b)
    if n < 4 or b[0] != 0xFF or b[1] != 0xD8:
        return None
    # 1) セグメントを順にたどる
    i = 2
    while i + 3 < n:
        if b[i] != 0xFF:
            break                       # 構造が想定と違う → 2) へ
        while i + 1 < n and b[i + 1] == 0xFF:
            i += 1                      # 埋め草の 0xFF を飛ばす
        marker = b[i + 1]
        if marker in _SOF_MARKERS:
            size = _sof_size(b, i)
            if size:
                return size
            break
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        if marker in (0xD9, 0xDA):      # 画像の終わり / 画像データの開始 → SOF が見つからなかった
            break
        i += 2 + struct.unpack(">H", b[i + 2:i + 4])[0]
    # 2) 見つからなければ、SOF マーカーのバイト列を全体から探して妥当性を確かめる
    for m in (0xC0, 0xC2, 0xC1):
        j = b.find(bytes((0xFF, m)))
        while j >= 0:
            size = _sof_size(b, j)
            if size:
                return size
            j = b.find(bytes((0xFF, m)), j + 2)
    return None


def choose_reduction(orig_width, process_width, margin=2):
    """
    デコード時に縮小できる倍率（1,2,4,8）を選ぶ。
    縮小デコード（JPEG の DCT 上での縮小）はザラつきが残り、検知結果が少し変わるため、
    処理幅の margin 倍までにとどめ、残りは検知側で面積平均（INTER_AREA）で縮小する。
    例: 2880 幅・処理幅 720 → 1/2 でデコード（1440 幅）→ 面積平均で 720 幅へ
    """
    r = 1
    for k in (2, 4, 8):
        if orig_width / k >= process_width * margin:
            r = k
    return r


def decode_compressed(data, process_width, reduction=1, orig_size=None):
    """
    圧縮画像をデコードする。戻り値: (画像, 元画像の (width, height))。失敗したら (None, None)
    reduction: 1 = 元の解像度でデコード（既定。v0.1 の評価はすべてこの方法と同じ結果）
               2 / 4 / 8 = JPEG を縮小しながらデコード（速いが、OpenCV 4.2 では効かず、版によって結果が少し変わる）
               "auto" = 処理幅の 2 倍まで縮小デコード
    """
    buf = np.frombuffer(data, np.uint8)
    if orig_size is None:
        orig_size = jpeg_size(data)
    if reduction == "auto":
        r = choose_reduction(orig_size[0], process_width) if orig_size else 1
    else:
        try:
            r = int(reduction)
        except (TypeError, ValueError):
            r = 1
    img = cv2.imdecode(buf, _REDUCED_FLAGS.get(r, cv2.IMREAD_COLOR))
    if img is None:
        return None, None
    if orig_size is None:   # ヘッダが読めない形式（PNG など）は縮小なしでデコードされている
        orig_size = (img.shape[1], img.shape[0])
    return img, orig_size


# --------------------------------------------------------------------------
# ROI と射影変換
# --------------------------------------------------------------------------
def roi_points(p, width, height):
    """ROI の4点 [左上, 右上, 左下, 右下] を、与えた画像サイズのピクセル座標で返す"""
    keys = ("roi_upper_left", "roi_upper_right", "roi_lower_left", "roi_lower_right")
    pts = []
    for k in keys:
        x, y = float(p[k][0]), float(p[k][1])
        if p.get("roi_units", "normalized") == "normalized":
            x, y = x * (width - 1), y * (height - 1)
        pts.append((x, y))
    return np.float32(pts)


def warp_roi(img, src):
    """台形 src を長方形に射影変換する（幅 = 上辺の長さ、高さ = 左辺の長さ。既存ノードと同じ決め方）"""
    dw = int(math.floor(np.linalg.norm(src[1] - src[0])))
    dh = int(math.floor(np.linalg.norm(src[2] - src[0])))
    dw, dh = max(dw, 8), max(dh, 8)
    M = cv2.getPerspectiveTransform(src, np.float32([[0, 0], [dw, 0], [0, dh], [dw, dh]]))
    return cv2.warpPerspective(img, M, (dw, dh), flags=cv2.INTER_AREA), M


# --------------------------------------------------------------------------
# 線分の抽出と連結
# --------------------------------------------------------------------------
class _UnionFind(object):
    def __init__(self, n):
        self.p = list(range(n))

    def find(self, i):
        while self.p[i] != i:
            self.p[i] = self.p[self.p[i]]
            i = self.p[i]
        return i

    def union(self, a, b):
        self.p[self.find(a)] = self.find(b)


def _y_at(seg, x):
    x1, y1, x2, y2 = seg[:4]
    if abs(x2 - x1) < 1e-6:
        return y1
    return y1 + (y2 - y1) * (x - x1) / (x2 - x1)


def extract_segments(warped, p):
    """LSD で線分を抽出し、ほぼ横向きで十分長いものだけ返す"""
    L = cv2.cvtColor(warped, cv2.COLOR_BGR2LAB)[:, :, 0]
    g = int(p["clahe_grid"])
    L = cv2.createCLAHE(float(p["clahe_clip"]), (g, g)).apply(L)
    k = int(p["blur_ksize"]) | 1
    L = cv2.GaussianBlur(L, (k, k), 0)
    raw = lsd(L.astype(np.float64), scale=float(p["lsd_scale"]))
    raw = raw if raw is not None else np.zeros((0, 5))
    dh, dw = warped.shape[:2]
    segs = []
    for row in raw:
        x1, y1, x2, y2 = row[:4]
        if x2 < x1:
            x1, y1, x2, y2 = x2, y2, x1, y1
        length = math.hypot(x2 - x1, y2 - y1)
        ang = math.degrees(math.atan2(y2 - y1, x2 - x1))
        if length >= p["seg_min_len"] * dw and abs(ang) <= p["max_angle"]:
            segs.append((x1, y1, x2, y2, length, ang))
    return raw, segs


def group_segments(segs, dw, dh, p):
    """端が近く、向きがそろい、高さのずれが小さい線分同士をつなぐ"""
    n = len(segs)
    uf = _UnionFind(n)
    for i in range(n):
        a = segs[i]
        for j in range(i + 1, n):
            b = segs[j]
            if abs(a[5] - b[5]) > p["link_angle"]:
                continue
            gap = max(a[0], b[0]) - min(a[2], b[2])        # 横の隙間（負なら重なり）
            if gap > p["link_gap"] * dw:
                continue
            if gap <= 0:     # 横に重なる → 重なりの中央で縦の差
                xc = (max(a[0], b[0]) + min(a[2], b[2])) / 2.0
                d = abs(_y_at(a, xc) - _y_at(b, xc))
            else:            # 離れている → 延長した継ぎ目で縦の差
                left, right = (a, b) if a[2] <= b[0] else (b, a)
                d = max(abs(_y_at(left, right[0]) - right[1]),
                        abs(_y_at(right, left[2]) - left[3]))
            if d <= p["link_dist"] * dh + 0.08 * max(gap, 0.0):
                uf.union(i, j)
    groups = {}
    for i in range(n):
        groups.setdefault(uf.find(i), []).append(segs[i])
    return list(groups.values())


def fit_group(group, dw):
    """つながった線分の点列に曲線を当てはめ、横方向の被覆率と誤差を求める"""
    xs, ys, ivs = [], [], []
    for x1, y1, x2, y2, length, _ in group:
        t = np.linspace(0.0, 1.0, max(2, int(length / 3)))
        xs.append(x1 + (x2 - x1) * t)
        ys.append(y1 + (y2 - y1) * t)
        ivs.append((x1, x2))
    xs = np.concatenate(xs)
    ys = np.concatenate(ys)
    ivs.sort()
    cov, (cs, ce) = 0.0, ivs[0]
    for s_, e_ in ivs[1:]:
        if s_ > ce:
            cov += ce - cs
            cs, ce = s_, e_
        else:
            ce = max(ce, e_)
    cov += ce - cs
    x0, x1 = float(xs.min()), float(xs.max())
    deg = 2 if (x1 - x0) >= 0.5 * dw and len(group) >= 3 else 1
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        coef = np.polyfit(xs, ys, deg)
    rms = float(np.sqrt(np.mean((np.polyval(coef, xs) - ys) ** 2)))
    return {"coef": coef, "x0": x0, "x1": x1, "coverage": cov / float(dw), "rms": rms}


# --------------------------------------------------------------------------
# 境界の上下の見た目の差
# --------------------------------------------------------------------------
def _dist(X, Y, p):
    """見た目の差 = 明るさの差 + 色の差 + 模様の差（それぞれ目安の値で割って足す）"""
    return (abs(X[0] - Y[0]) / p["sigma_L"]
            + math.hypot(X[1] - Y[1], X[2] - Y[2]) / p["sigma_ab"]
            + abs(math.log((X[3] + 1.0) / (Y[3] + 1.0))) / p["sigma_T"])


def _band(lab, grad, xs, yc, k0, k1, sign):
    """曲線 yc の上(sign=-1) / 下(sign=+1) に距離 k0〜k1 の帯を取り、(L, a, b, 模様) を返す"""
    H, W = lab.shape[:2]
    ks = np.arange(k0, k1)
    yy = np.round(yc[None, :] + sign * ks[:, None]).astype(int)
    xx = np.broadcast_to(xs[None, :], yy.shape)
    # 横方向も画像の中だけ（線分の端は画像の外に少しはみ出すことがあり、幅ちょうどの x で止まっていた。2026-11-30）
    m = (yy >= 0) & (yy < H) & (xx >= 0) & (xx < W)
    if m.sum() < 0.3 * m.size or m.sum() < 8:
        return None
    med = np.median(lab[yy[m], xx[m]], axis=0)
    return (float(med[0]), float(med[1]), float(med[2]), float(grad[yy[m], xx[m]].mean()))


def _side_yellow(lab, cand, dh, p):
    """線のすぐ向こう側(far) / 手前側(near) の帯のうち、黄色（点字ブロック）の画素の割合（v0.3.1）"""
    g1 = max(1, int(round(p["band_gap"] * dh)))
    w = max(2, int(round(p["band_width"] * dh)))
    xs = np.arange(int(cand["x0"]), max(int(cand["x0"]) + 1, int(cand["x1"])))
    yc = np.polyval(cand["coef"], xs)
    H, W = lab.shape[:2]
    out = []
    for sign in (-1, +1):
        ks = np.arange(g1, g1 + w)
        yy = np.round(yc[None, :] + sign * ks[:, None]).astype(int)
        xx = np.broadcast_to(xs[None, :], yy.shape)
        m = (yy >= 0) & (yy < H) & (xx >= 0) & (xx < W)     # 横方向も画像の中だけ（2026-11-30）
        if m.sum() < 8:
            out.append(0.0)
            continue
        v = lab[yy[m], xx[m]]
        out.append(float(np.mean((v[:, 2] - 128.0 >= p["tactile_db"]) & (v[:, 1] - 128.0 >= p["tactile_amin"]))))
    return out[0], out[1]


def _dist_ab_tex(X, Y, p):
    """明るさを除いた見た目の差 = 色の差 + 模様の差（影で明るさが変わっても、あまり変わらない）"""
    return (math.hypot(X[1] - Y[1], X[2] - Y[2]) / p["sigma_ab"]
            + abs(math.log((X[3] + 1.0) / (Y[3] + 1.0))) / p["sigma_T"])


def _longest_run(mask):
    best = run = 0
    for v in mask:
        run = run + 1 if v else 0
        best = max(best, run)
    return best


def _strip_check(L, cand, dh, p):
    """
    歩道を横切る石の帯の手前の縁か（2026-12-01、strip_*）。区間ごとに、線から向こうへ明るさ（L）の縦の並びを取り、
      - 帯の向こうの縁 = 線から strip_wmin〜strip_wmax あたりで明るさがいちばん大きく下がる所
      - 帯（線〜向こうの縁）が、手前の舗装・帯の向こうの舗装の両方より strip_dL 以上明るいか
      - 帯の先 strip_look の中に、幅 strip_paint_w 以上の明るい塗装（横断歩道の白線）があるか
    戻り値: (帯の線か, 帯に見えた区間の割合, 白線が見えた区間の数, 判断できた区間の数, 帯の幅の中央値 [画素])
    """
    H, W = L.shape[:2]
    g1 = max(1, int(round(p["band_gap"] * dh)))
    g2 = max(g1 + 1, int(round(p["band_gap2"] * dh)))
    w = max(2, int(round(p["band_width"] * dh)))
    wlo = int(round(p["strip_wmin"] * dh))
    whi = int(round(p["strip_wmax"] * dh))
    k_lo, k_hi = max(4, int(round(0.75 * wlo))), int(round(1.25 * whi))
    look = int(round(p["strip_look"] * dh))
    pw = max(2, int(round(p["strip_paint_w"] * dh)))
    kmin = -(g2 + w)
    kmax = k_hi + 4 + look
    ks = np.arange(kmin, kmax + 1)
    o = -kmin                                  # ks の中の k = 0 の番号
    edges = np.linspace(cand["x0"], cand["x1"], int(p["n_bins"]) + 1)
    nvalid = nband = npaint = 0
    widths = []
    for b0, b1 in zip(edges[:-1], edges[1:]):
        xs = np.arange(int(b0), max(int(b0) + 1, int(b1)))
        xs = xs[(xs >= 0) & (xs < W)]
        if len(xs) < 3:
            continue
        yc = np.polyval(cand["coef"], xs)
        yy = np.round(yc[None, :] - ks[:, None]).astype(int)      # k が正 = 線の向こう（画像の上）
        inside = (yy >= 0) & (yy < H)
        v = np.where(inside, L[np.clip(yy, 0, H - 1), xs[None, :]], np.nan)
        rows_ok = inside.sum(1) >= max(3, 0.5 * len(xs))
        prof = np.full(len(ks), np.nan, np.float32)
        if rows_ok.any():
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                prof[rows_ok] = np.nanmedian(v[rows_ok], axis=1)
        near = prof[o - (g2 + w):o - g2]
        if np.isnan(near).any():
            continue
        N = float(np.median(near))
        best_k, best_d = None, -np.inf
        for k in range(k_lo, k_hi + 1):
            a, b = prof[o + k - 3:o + k], prof[o + k + 1:o + k + 4]
            if np.isnan(a).any() or np.isnan(b).any():
                continue
            d = float(a.mean() - b.mean())
            if d > best_d:
                best_k, best_d = k, d
        if best_k is None:
            continue
        inner = prof[o + 3:o + max(5, best_k - 2)]
        outer = prof[o + best_k + 3:o + best_k + 3 + w]
        seg = prof[o + best_k + 3:o + best_k + 4 + look]
        B = float(np.median(outer)) if not np.isnan(outer).any() else np.nan
        base = max(N, B) if np.isfinite(B) else N
        if _longest_run(np.nan_to_num(seg, nan=-1e9) >= base + p["strip_paint_dL"]) >= pw:
            npaint += 1
        if np.isnan(inner).any() or not np.isfinite(B) or np.isnan(seg).any():
            continue                           # 帯の先まで ROI の中に見えていない区間は判断しない
        S = float(np.median(inner))
        nvalid += 1
        widths.append(best_k)
        if wlo <= best_k <= whi and S - N >= p["strip_dL"] and S - B >= p["strip_dL"]:
            nband += 1
    frac = nband / float(nvalid) if nvalid else 0.0
    is_strip = nvalid >= 3 and frac >= p["strip_frac"] and npaint < int(p["strip_paint_bins"])
    return is_strip, frac, npaint, nvalid, (float(np.median(widths)) if widths else float("nan"))


def _runs(mask):
    """True が続く所の (始め, 終わり) の一覧"""
    out, s0 = [], None
    for i, v in enumerate(mask):
        if v and s0 is None:
            s0 = i
        elif not v and s0 is not None:
            out.append((s0, i - 1))
            s0 = None
    if s0 is not None:
        out.append((s0, len(mask) - 1))
    return out


def _paint_beyond(L, G, cand, dh, p, Bc=None):
    """
    線の向こうに横断歩道の白線が見える区間の数（2026-12-01、cwp_*）。区間ごとに、線の 2 画素向こうから cwp_look まで、
    行ごとの明るさ（L）と勾配（G）の中央値を取り、明るさ cwp_L 以上が続く所のうち、線から cwp_start 以内で始まり、
    cwp_len 以上続き、勾配の中央値が cwp_G 以下の所があれば数える。ROI の外は見えないものとする
    cwp_rel / cwp_cmin / cwp_tau / cwp_bmax / cwp_brel（既定は使わない）: 明るさのしきい値と模様の細かさを、その区間の線の向こうの
    明るさの幅（10〜90 パーセンタイル）に対して決め、白線の黄み（Bc = Lab の b - 128）も調べる（画像の明るさ・かすみ・ぼけに強くする）
    戻り値: (白線が見える区間の数, 白線が始まる位置の中央値 [画素]。無ければ nan)
    """
    H, W = L.shape[:2]
    ks = np.arange(2, max(3, int(round(p["cwp_look"] * dh))) + 1)
    k_start = p["cwp_start"] * dh
    min_len = max(2, int(round(p["cwp_len"] * dh)))
    rel = float(p.get("cwp_rel", 0.0) or 0.0)
    cmin = float(p.get("cwp_cmin", 0.0) or 0.0)
    tau = float(p.get("cwp_tau", 0.0) or 0.0)
    bmax, brel = p.get("cwp_bmax"), p.get("cwp_brel")
    use_b = Bc is not None and (bmax is not None or brel is not None)
    relative = rel > 0 or cmin > 0 or tau > 0
    edges = np.linspace(cand["x0"], cand["x1"], int(p["n_bins"]) + 1)
    n, starts = 0, []
    for b0, b1 in zip(edges[:-1], edges[1:]):
        xs = np.arange(int(b0), max(int(b0) + 1, int(b1)))
        xs = xs[(xs >= 0) & (xs < W)]
        if len(xs) < 3:
            continue
        yc = np.polyval(cand["coef"], xs)
        yy = np.round(yc[None, :] - ks[:, None]).astype(int)      # k が正 = 線の向こう（画像の上）
        inside = (yy >= 0) & (yy < H)
        rows_ok = inside.sum(1) >= max(3, 0.5 * len(xs))
        if not rows_ok.any():
            continue
        yi = np.clip(yy, 0, H - 1)
        pl = np.full(len(ks), np.nan, np.float32)
        pg = np.full(len(ks), np.nan, np.float32)
        pb = np.full(len(ks), np.nan, np.float32)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            pl[rows_ok] = np.nanmedian(np.where(inside, L[yi, xs[None, :]], np.nan)[rows_ok], axis=1)
            pg[rows_ok] = np.nanmedian(np.where(inside, G[yi, xs[None, :]], np.nan)[rows_ok], axis=1)
            if use_b:
                pb[rows_ok] = np.nanmedian(np.where(inside, Bc[yi, xs[None, :]], np.nan)[rows_ok], axis=1)
        thr, C = p["cwp_L"], None
        if relative:
            if int(rows_ok.sum()) < 30:            # 明るさの幅を測れるだけ見えていない区間は数えない
                continue
            lo, hi = np.nanpercentile(pl, 10), np.nanpercentile(pl, 90)
            C = float(hi - lo)
            if C < cmin or C <= 0:
                continue
            if rel > 0:
                thr = max(thr, float(lo) + rel * C)
        for a, b in _runs(np.nan_to_num(pl, nan=-1e9) >= thr):
            if ks[a] > k_start:
                break
            if b - a + 1 < min_len:
                continue
            g = float(np.median(pg[a:b + 1]))
            if g > p["cwp_G"] or (tau > 0 and g / C > tau):
                continue
            if use_b:
                bm = float(np.nanmedian(pb[a:b + 1]))
                if bmax is not None and bm > float(bmax):
                    continue
                if brel is not None:
                    rest = np.concatenate([pb[:a], pb[b + 1:]])
                    rest = rest[np.isfinite(rest)]
                    if len(rest) >= 10 and bm - float(np.median(rest)) > float(brel):
                        continue
            n += 1
            starts.append(int(ks[a]))
            break
    return n, (float(np.median(starts)) if starts else float("nan"))


def _paint_underfoot(L, G, Bc, dh, p):
    """
    ロボットのすぐ前（射影後の画像のいちばん下）に横断歩道の白線が見える帯の数（2026-12-01 夜、oncw_*）。
    画像を n_bins の縦の帯に分け、帯ごとに行ごとの明るさ（L）・勾配（G）・黄み（Bc = Lab の b - 128）の中央値を取る。
    いちばん下の行（から 3 画素以内）まで続く明るい所が oncw_len 以上 oncw_maxlen 以下の長さで、模様の細かさ・黄みが
    白線の条件（cwp_*。_paint_beyond と同じ）を満たせば数える。判定したい道路端を越えて横断歩道に入ると数が増える
    """
    H, W = L.shape[:2]
    min_len = max(2, int(round(p["oncw_len"] * dh)))
    max_len = max(min_len, int(round(p["oncw_maxlen"] * dh)))
    rel = float(p.get("cwp_rel", 0.0) or 0.0)
    cmin = float(p.get("cwp_cmin", 0.0) or 0.0)
    tau = float((p.get("oncw_tau") if p.get("oncw_tau") is not None else p.get("cwp_tau", 0.0)) or 0.0)
    bmax = p.get("oncw_bmax") if p.get("oncw_bmax") is not None else p.get("cwp_bmax")
    brel = p.get("oncw_brel") if p.get("oncw_brel") is not None else p.get("cwp_brel")
    use_b = Bc is not None and (bmax is not None or brel is not None)
    edges = np.linspace(0, W, int(p["n_bins"]) + 1).astype(int)
    n = 0
    for x0, x1 in zip(edges[:-1], edges[1:]):
        if x1 - x0 < 3:
            continue
        pl = np.median(L[:, x0:x1], axis=1)
        lo, hi = np.percentile(pl, 10), np.percentile(pl, 90)
        C = float(hi - lo)
        if C <= 0 or C < cmin:
            continue
        thr = max(p["cwp_L"], float(lo) + rel * C) if rel > 0 else p["cwp_L"]
        rr = [r for r in _runs(pl >= thr) if r[1] >= H - 3]
        if not rr:
            continue
        a, b = rr[-1]
        if not (min_len <= b - a + 1 <= max_len):
            continue
        g = float(np.median(np.median(G[a:b + 1, x0:x1], axis=1)))
        if g > p["cwp_G"] or (tau > 0 and g / C > tau):
            continue
        if use_b:
            pb = np.median(Bc[:, x0:x1], axis=1)
            bm = float(np.median(pb[a:b + 1]))
            if bmax is not None and bm > float(bmax):
                continue
            if brel is not None:
                rest = np.concatenate([pb[:a], pb[b + 1:]])
                if len(rest) >= 10 and bm - float(np.median(rest)) > float(brel):
                    continue
        n += 1
    return n


def _mark_strip_partners(cands, dw, dh):
    """
    石の帯の線（strip）として除いた線の、帯の向こうの縁（奥の縁）の線も除く（2026-12-01）。
    連続検出が、除いた手前の縁から、すぐ向こうの奥の縁へ「弱い線」として乗り移って追い続けないため
    （1129 01-35-47 の 1151.8〜1155.0 秒。帯の厚さは向こうで 0.01 ほどしかなく、support_up の範囲に入る）
    """
    strips = [c for c in cands if c.get("strip") and np.isfinite(c.get("strip_w", np.nan))]
    tol = max(2.0, 0.012 * dh)
    for c2 in cands:
        if c2.get("strip"):
            continue
        for c in strips:
            xa, xb = max(c["x0"], c2["x0"]), min(c["x1"], c2["x1"])
            if xb - xa < 0.15 * dw:
                continue
            xs = np.linspace(xa, xb, 7)
            d = float(np.median(np.polyval(c["coef"], xs) - np.polyval(c2["coef"], xs)))   # 正 = c2 が c より向こう
            if -tol <= d <= c["strip_w"] + 2.0 * tol:
                c2["strip"] = True
                c2["strip_partner"] = True
                break


def _excluded(c):
    """
    道路端の候補から除く線か: 同じ舗装の中の帯（beyond_gap）・石の帯（strip_*）・影の縁（shadow_*）・向こうも同じ路面（surf_*）・
    前後の色味が同じ（sig_* で sig_exclude のとき）
    """
    return bool(c.get("band_like", False) or c.get("strip", False) or c.get("shadow", False) or c.get("surf_same", False)
                or c.get("sig_same", False))


def _sig_check(img, cand, dh, p):
    """
    道路端とその先のセット（sig_*、2026-12-02）: 線の手前と線の先の色味の差を区間ごとに測る。
    戻り値: (前後の色味が違う区間の数, 測れた区間の数, 差の中央値, 帯の手前（sig_near2）まで測れた区間の数)
    """
    H, W = img.shape[:2]
    n0, n1 = [max(1, int(round(float(v) * dh))) for v in p["sig_near"]]
    m0, m1 = ([max(1, int(round(float(v) * dh))) for v in p["sig_near2"]] if p.get("sig_near2") else (None, None))
    f0, f1 = [max(1, int(round(float(v) * dh))) for v in p["sig_far"]]
    d = np.asarray(p.get("sig_dir") or [-0.266, 0.964], np.float64)
    d = d / max(1e-9, float(np.hypot(d[0], d[1])))
    o = np.array([-d[1], d[0]])
    wc, ws, wl = float(p["sig_wc"]), float(p["sig_ws"]), float(p.get("sig_wl") or 0.0)
    edges = np.linspace(cand["x0"], cand["x1"], int(p["n_bins"]) + 1)
    def color(xs, yc, k0, k1, sign):
        ks = np.arange(k0, max(k0 + 1, k1))
        yy = np.round(yc[None, :] + sign * ks[:, None]).astype(int)
        xx = np.broadcast_to(xs[None, :], yy.shape)
        m = (yy >= 0) & (yy < H) & (xx >= 0) & (xx < W)
        if m.sum() < 0.5 * m.size or m.sum() < 8:
            return None
        bgr = np.median(img[yy[m], xx[m]].astype(np.float32), axis=0) + 1.0
        return (math.log(bgr[2] / bgr[1]), math.log(bgr[0] / bgr[1]), float(bgr.mean()))

    def diff(a, b):
        du, dv = b[0] - a[0], b[1] - a[1]
        cs, co = du * d[0] + dv * d[1], du * o[0] + dv * o[1]
        dist = (co ** 2 + (ws * cs) ** 2) / (wc ** 2)
        if wl > 0:
            dist += (math.log(b[2] / a[2]) / wl) ** 2
        return math.sqrt(dist)

    ds, ds2 = [], []                     # ds: すぐ手前との差（全区間）/ ds2: すぐ手前・帯の手前の両方との差の小さい方（帯の手前まで測れた区間）
    for b0, b1 in zip(edges[:-1], edges[1:]):
        xs = np.arange(int(b0), max(int(b0) + 1, int(b1)))
        yc = np.polyval(cand["coef"], xs)
        far = color(xs, yc, f0, f1, -1)
        near = color(xs, yc, n0, n1, +1)
        if far is None or near is None:
            continue
        dd = diff(near, far)
        ds.append(dd)
        if m0 is not None:
            near2 = color(xs, yc, m0, m1, +1)
            if near2 is not None:
                ds2.append(min(dd, diff(near2, far)))
    # 帯の手前まで測れた区間が sig_min_bins 以上なら、その区間だけで判定する（すぐ手前が帯の区間を混ぜないため）
    use = ds2 if (m0 is not None and len(ds2) >= int(p["sig_min_bins"])) else ds
    if not use:
        return 0, 0, float("nan"), len(ds2)
    use = np.array(use)
    return int((use >= float(p["sig_th"])).sum()), len(use), float(np.median(use)), len(ds2)


def _bin_features(lab, grad, cand, dh, p, ref):
    g1 = max(1, int(round(p["band_gap"] * dh)))
    g2 = max(g1 + 1, int(round(p["band_gap2"] * dh)))
    w = max(2, int(round(p["band_width"] * dh)))
    g3 = int(round(p.get("beyond_gap", 0.0) * dh))
    beyonds = []
    edges = np.linspace(cand["x0"], cand["x1"], int(p["n_bins"]) + 1)
    steps, owns = [], []
    side_a, side_b = [], []
    use_shadow = bool(p.get("shadow_enable", False))
    surf_ks = [int(round(float(g) * dh)) for g in (p.get("surf_gaps") or [])] if p.get("surf_enable", False) else []
    sh_ratio, sh_db = [], []
    surf = [[] for _ in surf_ks]
    for b0, b1 in zip(edges[:-1], edges[1:]):
        xs = np.arange(int(b0), max(int(b0) + 1, int(b1)))
        yc = np.polyval(cand["coef"], xs)
        A1 = _band(lab, grad, xs, yc, g1, g1 + w, -1)
        B1 = _band(lab, grad, xs, yc, g1, g1 + w, +1)
        A2 = _band(lab, grad, xs, yc, g2, g2 + w, -1)
        B2 = _band(lab, grad, xs, yc, g2, g2 + w, +1)
        if A1 is not None:
            side_a.append(A1[0])
        if B1 is not None:
            side_b.append(B1[0])
        if use_shadow and A1 is not None and B1 is not None:     # 影の縁か（shadow_*）: 暗い側 ÷ 明るい側の明るさと、暗い側の青さ
            dark, bright = (A1, B1) if A1[0] < B1[0] else (B1, A1)
            sh_ratio.append((dark[0] + 1.0) / (bright[0] + 1.0))
            sh_db.append(dark[2] - bright[2])
        if surf_ks and B2 is not None:                           # 線のずっと先の路面が手前と同じか（surf_*）
            tB = B2[3] / (B2[0] + 1.0)
            for j, k in enumerate(surf_ks):
                A3 = _band(lab, grad, xs, yc, k, k + w, -1)
                if A3 is None:
                    continue
                tA = A3[3] / (A3[0] + 1.0)
                surf[j].append((abs(math.log((A3[0] + 1.0) / (B2[0] + 1.0))), abs(math.log((tA + 1e-3) / (tB + 1e-3)))))
        if A1 is None or B1 is None or A2 is None or B2 is None:
            continue
        # 境界のすぐ近くと少し離れた位置の両方で差があること（細い白線はここで落ちる）
        steps.append(min(_dist(A1, B1, p), _dist(A2, B2, p)))
        # 向こう側(A)の方が、手前側(B)より「今いる路面」と違うこと
        owns.append(_dist(A2, ref, p) - _dist(B2, ref, p))
        if g3 > 0:      # 線のずっと先が、線のすぐ手前と同じ舗装か（beyond_gap。ROI の外なら測らない）
            A3 = _band(lab, grad, xs, yc, g3, g3 + w, -1)
            if A3 is not None:
                beyonds.append(_dist_ab_tex(A3, B2, p))
    # 線のすぐ向こう側・手前側の明るさ（白線を見つけるのに使う）
    cand["L_far"] = float(np.median(side_a)) if side_a else float("nan")
    cand["L_near"] = float(np.median(side_b)) if side_b else float("nan")
    cand["beyond"] = float(np.median(beyonds)) if beyonds else float("nan")
    cand["shadow"] = False
    if sh_ratio:
        cand["sh_ratio"] = float(np.median(sh_ratio))
        cand["sh_db"] = float(np.median(sh_db))
        cand["shadow"] = bool(cand["sh_ratio"] < float(p["shadow_ratio"]) and cand["sh_db"] < -float(p["shadow_db"]))
    cand["surf_same"] = False
    if surf_ks:
        meas = [(float(np.median([v[0] for v in s])), float(np.median([v[1] for v in s]))) for s in surf if s]
        cand["surf_n"] = len(meas)
        cand["surf_same"] = bool(len(meas) >= int(p.get("surf_min_gaps", 2)) and
                                 all(dl < float(p["surf_dL"]) and dt < float(p["surf_dT"]) for dl, dt in meas))
    return np.array(steps), np.array(owns)


# --------------------------------------------------------------------------
# 横断歩道の白線
# --------------------------------------------------------------------------
def find_bright_bands(cands, p):
    """
    明るい帯 = 上の縁（向こう側が暗く手前側が明るい線）と、そのすぐ手前の下の縁（向こう側が明るく手前側が暗い線）の組。
    戻り値: [(上の縁の y, 下の縁の y, 帯の明るさ, 周りの明るさ, 帯の向こう側の明るさ, 帯の手前側の明るさ), ...]（y は正規化）
    """
    cs = sorted(cands, key=lambda c: c["norm_y"])
    bands = []
    cs = [c for c in cs if not c.get("tactile", False)]      # 黄色い点字ブロックは白線ではない（v0.3.1）
    for i, c in enumerate(cs):
        la, lb = c.get("L_far", np.nan), c.get("L_near", np.nan)
        if not (np.isfinite(la) and np.isfinite(lb)):
            continue
        if lb - la < p["cw_dL"] or lb < p["cw_Lmin"]:
            continue
        for c2 in cs[i + 1:]:
            if c2["norm_y"] - c["norm_y"] > p["cw_hmax"]:
                break
            la2, lb2 = c2.get("L_far", np.nan), c2.get("L_near", np.nan)
            if (np.isfinite(la2) and np.isfinite(lb2) and la2 - lb2 >= p["cw_dL"] and la2 >= p["cw_Lmin"]
                    and abs(la2 - lb) <= p["cw_dLsame"]):
                bands.append((c["norm_y"], c2["norm_y"], 0.5 * (lb + la2), 0.5 * (la + lb2), la, lb2))
                break
    return bands


def find_crosswalk(cands, p):
    """
    横断歩道の白線を探す。
      - 明るさがそろい、高さと隙間が白線らしく並んだ明るい帯が cw_min_stripes 本以上
      - または、両側が同じ路面で、とても明るい帯が 1 本（cw_single）
    戻り値: (いちばん手前の白線の下の縁の y, 白線のリスト) / 見つからなければ (None, [])
    """
    bands = sorted(find_bright_bands(cands, p))
    best, run = None, []

    def take(run_, best_):
        if len(run_) >= int(p["cw_min_stripes"]) and (best_ is None or run_[-1][1] > best_[-1][1]):
            return run_
        return best_

    for b in bands:
        if run:
            q = run[-1]
            h0, h1 = q[1] - q[0], b[1] - b[0]
            gap = b[0] - q[1]
            if (0.4 <= h1 / max(h0, 1e-4) <= 2.5 and -0.002 <= gap <= p["cw_gap_ratio"] * max(h0, h1)
                    and abs(b[2] - q[2]) <= p["cw_dLsame"]):
                run.append(b)
                continue
            best = take(run, best)
        run = [b]
    best = take(run, best)
    if best is None and p.get("cw_single", False):
        singles = [b for b in bands if b[2] >= p["cw_single_L"] and b[2] - b[3] >= p["cw_single_dL"]
                   and abs(b[4] - b[5]) <= p["cw_single_same"]]
        if singles:
            b = max(singles, key=lambda b: b[1])
            return b[1], [b]
    if best is None:
        return None, []
    return best[-1][1], best


# --------------------------------------------------------------------------
# 曲がった・斜めの道路端の続き（v0.3.1、表示用）
# --------------------------------------------------------------------------
def _seg_yellow(lab, a, b, dh, p):
    """線分 a-b の両側の帯に黄色（点字ブロック）が多いか"""
    g1 = max(1.0, p["band_gap"] * dh)
    w = max(2.0, p["band_width"] * dh)
    v = b - a
    L = float(np.hypot(v[0], v[1]))
    if L < 1e-6:
        return False
    nrm = np.float32([-v[1] / L, v[0] / L])
    ts = np.linspace(0.0, 1.0, max(4, int(L / 3)))
    base = a[None, :] + ts[:, None] * v[None, :]
    H, W = lab.shape[:2]
    for sign in (-1.0, 1.0):
        q = base + sign * (g1 + 0.5 * w) * nrm[None, :]
        xi = np.clip(np.round(q[:, 0]).astype(int), 0, W - 1)
        yi = np.clip(np.round(q[:, 1]).astype(int), 0, H - 1)
        v = lab[yi, xi]
        if np.mean((v[:, 2] - 128.0 >= p["tactile_db"]) & (v[:, 1] - 128.0 >= p["tactile_amin"])) >= p["tactile_frac"]:
            return True
    return False


def extend_curve(cand, raw, lab, dw, dh, p):
    """
    候補の線（射影後の座標の 2 次曲線）の両端から、なめらかにつながる線分をたどって延ばした点列を返す（射影後の座標）。
    道路端が交差点の角で手前に曲がってくる部分や、斜めの部分を描くため（横向きの判定条件は満たさなくてよい）
    戻り値: (点列, 延ばした線分の数)
    """
    xs = np.linspace(cand["x0"], cand["x1"], 60)
    mid = np.stack([xs, np.polyval(cand["coef"], xs)], 1).astype(np.float32)
    raw = np.asarray(raw, np.float32).reshape(-1, raw.shape[1] if len(raw) else 5) if len(raw) else np.zeros((0, 5), np.float32)
    if len(raw) == 0:
        return mid, 0
    A0, B0 = raw[:, 0:2], raw[:, 2:4]
    keep = np.hypot(*(B0 - A0).T) >= 0.5 * p["seg_min_len"] * dw
    # 両向きを並べる: k 番目と k + n 番目は同じ線分
    A = np.vstack([A0[keep], B0[keep]])
    B = np.vstack([B0[keep], A0[keep]])
    n = int(keep.sum())
    if n == 0:
        return mid, 0
    V = B - A
    L = np.hypot(V[:, 0], V[:, 1]) + 1e-9
    U = V / L[:, None]
    ang = np.degrees(np.arctan2(np.abs(U[:, 1]), np.abs(U[:, 0]) + 1e-9))
    ok_ang = ang <= p["extend_max_angle"]
    der = np.polyder(cand["coef"])
    r = p["extend_link"] * dw
    cos_turn = math.cos(math.radians(p["extend_turn"]))
    used = np.zeros(n, bool)
    ends = []
    for x_end, sgn in ((cand["x0"], -1.0), (cand["x1"], 1.0)):
        P = np.float32([x_end, np.polyval(cand["coef"], x_end)])
        d = np.float32([1.0, np.polyval(der, x_end)]) * sgn
        d /= np.hypot(*d)
        ext = []
        for _ in range(int(p["extend_steps"])):
            gap = np.hypot(*(A - P).T)
            adv = (B - P) @ d
            m = (gap <= r) & ok_ang & (U @ d >= cos_turn) & (adv > 0.5 * L) & ~np.concatenate([used, used])
            if not m.any():
                break
            score = np.where(m, adv - 2.0 * gap, -np.inf)
            k = int(np.argmax(score))
            if _seg_yellow(lab, A[k], B[k], dh, p):
                break
            used[k % n] = True
            ext.append(B[k].copy())
            P = B[k].copy()
            d = d + U[k]
            d /= max(1e-6, float(np.hypot(*d)))
            if not (0 <= P[0] < dw and 0 <= P[1] < dh):
                break
        ends.append(ext)
    left = np.float32(ends[0][::-1]).reshape(-1, 2)
    right = np.float32(ends[1]).reshape(-1, 2)
    return np.vstack([left, mid, right]), len(ends[0]) + len(ends[1])


# --------------------------------------------------------------------------
# 検知器
# --------------------------------------------------------------------------
class RoadEdgeDetector(object):
    """1 枚の画像から道路端を探す。連続検出の管理は EdgeTracker が行う"""

    def __init__(self, params=None):
        self.p = merge_params(params)
        self.track_hint = None     # 連続検出がいま追っている位置（normalized_y。RoadEdgePipeline が detect の前に入れる。sig_exclude_track で使う）

    def detect(self, img, orig_size=None):
        """
        img: BGR 画像（任意の解像度）
        orig_size: 元画像の (width, height)。縮小してデコードした画像を渡すときに与える。
                   roi_units が pixel のとき、ROI を元画像のピクセル座標として解釈するために使う
        戻り値の辞書:
          found         : 道路端が見つかったか
          pixel_y       : 画像中央の列での道路端の縦位置 [px]（入力画像の座標）
          normalized_y  : pixel_y / 入力画像の高さ
          edge_pts      : 道路端の線（入力画像の座標の点列）
          その他        : デバッグ表示用の途中結果
        """
        p = self.p
        H0, W0 = img.shape[:2]
        s = float(p["process_width"]) / W0
        if abs(s - 1.0) > 1e-6:
            small = cv2.resize(img, (int(p["process_width"]), int(round(H0 * s))),
                               interpolation=cv2.INTER_AREA)
        else:
            small = img
        h, w = small.shape[:2]
        if p.get("roi_units", "normalized") == "normalized":
            src = roi_points(p, w, h)
        else:   # ピクセル指定は元画像の座標 → 処理する画像の座標へ換算
            ow, oh = orig_size if orig_size else (W0, H0)
            src = roi_points(p, ow, oh) * np.float32([w / float(ow), h / float(oh)])
        warped, M = warp_roi(small, src)
        dh, dw = warped.shape[:2]
        Minv = np.linalg.inv(M)

        raw, segs = extract_segments(warped, p)
        groups = group_segments(segs, dw, dh, p)

        lab = cv2.cvtColor(warped, cv2.COLOR_BGR2LAB).astype(np.float32)
        Lb = cv2.GaussianBlur(lab[:, :, 0], (3, 3), 0)
        grad = cv2.magnitude(cv2.Sobel(Lb, cv2.CV_32F, 1, 0), cv2.Sobel(Lb, cv2.CV_32F, 0, 1))
        r0 = int(dh * (1.0 - p["ref_height"]))
        rmed = np.median(lab[r0:dh - 1].reshape(-1, 3), axis=0)
        ref = (float(rmed[0]), float(rmed[1]), float(rmed[2]), float(grad[r0:dh - 1].mean()))

        cands = []
        for grp in groups:
            c = fit_group(grp, dw)
            if c["coverage"] < p["min_coverage"] or c["rms"] > p["max_rms"] * dh:
                continue
            c["steps"], c["owns"] = _bin_features(lab, grad, c, dh, p, ref)
            if len(c["steps"]) == 0:
                continue
            c["step"] = float(np.median(c["steps"]))
            passed = (c["steps"] >= p["step_th"]) & (c["owns"] >= p["own_th"])
            c["pass"] = float(passed.mean())
            c["ok"] = c["pass"] >= p["pass_ratio"]
            if p.get("tactile_enable", True):
                c["yel_far"], c["yel_near"] = _side_yellow(lab, c, dh, p)
                c["tactile"] = max(c["yel_far"], c["yel_near"]) >= p["tactile_frac"]
            else:
                c["yel_far"] = c["yel_near"] = 0.0
                c["tactile"] = False
            # 同じ舗装の中の帯（beyond_gap。測れたときだけ）
            c["band_like"] = bool(p.get("beyond_gap", 0.0) > 0 and np.isfinite(c.get("beyond", np.nan))
                                  and c["beyond"] < p["beyond_th"])
            # 歩道を横切る石の帯の手前の縁（strip_*。向こう側が明るい線だけ調べる）
            c["strip"] = False
            if p.get("strip_enable", False) and c.get("L_far", 0.0) > c.get("L_near", 0.0):
                c["strip"], c["strip_frac"], c["strip_paint"], c["strip_nvalid"], c["strip_w"] = \
                    _strip_check(lab[:, :, 0], c, dh, p)
            if p.get("cwp_enable", False):         # 線の向こうに横断歩道の白線が見える区間の数（confirm_paint で使う）
                c["cw_paint"], c["cw_start"] = _paint_beyond(lab[:, :, 0], grad, c, dh, p, lab[:, :, 2] - 128.0)
            # 白線の縁とセットで揃った線は、影の縁でも除かない（shadow_keep_paint。2026-12-03）
            keep = int(p.get("shadow_keep_paint", 0) or 0)
            c["shadow_kept"] = bool(keep > 0 and c.get("shadow", False) and int(c.get("cw_paint", -1)) >= keep)
            if c["shadow_kept"]:
                c["shadow"] = False
            if p.get("sig_enable", False):         # 道路端とその先のセット（confirm_sig・sig_exclude で使う。2026-12-02）
                c["sig_bins"], c["sig_n"], c["sig_d"], c["sig_n2"] = _sig_check(warped, c, dh, p)
                known = c["sig_n"] >= int(p["sig_min_bins"])
                c["sig_ok"] = bool(known and c["sig_bins"] >= float(p["sig_frac"]) * c["sig_n"])
                c["sig_full"] = bool(known and (not p.get("sig_near2") or c["sig_n2"] >= int(p["sig_min_bins"])))
                c["sig_same"] = bool(p.get("sig_exclude", False) and known and not c["sig_ok"])
            c["paint"] = False
            if p.get("paint_exclude", False):      # 白い塗装（横断歩道・車線の白線）の縁（v0.3.2）
                la, lb = c.get("L_far", np.nan), c.get("L_near", np.nan)
                if np.isfinite(la) and np.isfinite(lb):
                    c["paint"] = bool((la >= p["paint_L"] and la - lb >= p["paint_dL"]) or
                                      (lb >= p["paint_L"] and lb - la >= p["paint_dL"]))
            # 元画像の座標に戻した線と、画像中央の列での縦位置
            xs = np.linspace(c["x0"], c["x1"], 60)
            ys = np.polyval(c["coef"], xs)
            pts = cv2.perspectiveTransform(np.float32(np.stack([xs, ys], 1))[None], Minv)[0] / s
            order = np.argsort(pts[:, 0])
            u, v = pts[order, 0], pts[order, 1]
            uc = W0 / 2.0
            c["reach_center"] = bool(u[0] <= uc <= u[-1])
            if c["reach_center"]:
                c["pixel_y"] = float(np.interp(uc, u, v))
            else:   # 中央の列まで届いていなければ、近い方の端の点で代用
                c["pixel_y"] = float(v[0] if uc < u[0] else v[-1])
            c["norm_y"] = c["pixel_y"] / H0
            c["pts"] = pts
            # 元画像での傾き（v0.3.2）。正 = 右へ行くほど手前に下がる
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                c["angle"] = float(math.degrees(math.atan(np.polyfit(u, v, 1)[0]))) if len(u) >= 2 else 0.0
            amin, amax = p.get("edge_angle_min"), p.get("edge_angle_max")
            c["slope_ok"] = not ((amin is not None and c["angle"] < float(amin)) or
                                 (amax is not None and c["angle"] > float(amax)))
            cands.append(c)

        if p.get("strip_enable", False):    # 石の帯の線として除いた線の、帯の奥の縁も除く
            _mark_strip_partners(cands, dw, dh)
        self._sig_img, self._sig_dh = warped, dh     # 選んだ線だけ前後の色味を測るとき用（sig_exclude）
        edge, cw_y, stripes = self._select(cands)
        if p.get("sig_exclude", False) and p.get("sig_exclude_track", False) and self.track_hint is not None:
            near = [c for c in cands if c is not edge and abs(c["norm_y"] - self.track_hint) <= 0.03]
            if near:                                    # いま追っている線も測る（同じ色味なら除く = 弱い線としても追わせない）
                c = min(near, key=lambda c: abs(c["norm_y"] - self.track_hint))
                if "sig_ok" not in c:
                    self._sig_measure(c)
        if p.get("extend_enable", False):   # 表示用: 曲がった・斜めの続きまで延ばした線（pixel_y は変えない）
            for c in cands:
                if c["ok"] and not c["tactile"] and not c["paint"]:
                    q, n_ext = extend_curve(c, raw, lab, dw, dh, p)
                    if n_ext:
                        c["pts_ext"] = cv2.perspectiveTransform(np.float32(q)[None], Minv)[0] / s
        # 連続検出が使う「支え」の候補（白線より向こうの線と、点字ブロックの縁は除く）
        # 3 番目の値は cands の中の番号（デバッグ画像で、配信している線を描くために使う）
        support = [(c["norm_y"], c["step"], i) for i, c in enumerate(cands)
                   if (cw_y is None or c["norm_y"] > cw_y + p["cw_margin"]) and not c["tactile"] and not c["paint"]
                   and c["slope_ok"] and not _excluded(c)]
        # 道路端に選べる線（条件を満たし、除く線でないもの）。線を 2 本以上同時に追う（multi_track）ときに使う（2026-12-02）
        lines = [(c["norm_y"], c["step"], i) for i, c in enumerate(cands)
                 if c["ok"] and not c["tactile"] and not c["paint"] and c["slope_ok"] and not _excluded(c)]
        # ロボットのすぐ前の横断歩道の白線（oncw_*。gate の cross_stop で使う）と、ROI の下の縁（入力画像の座標）
        on_cw = _paint_underfoot(lab[:, :, 0], grad, lab[:, :, 2] - 128.0, dh, p) if p.get("oncw_enable", False) else None
        xb = np.linspace(0.0, dw - 1.0, 30)
        bottom_pts = cv2.perspectiveTransform(np.float32(np.stack([xb, np.full_like(xb, dh - 1.0)], 1))[None], Minv)[0] / s
        bottom_y = float(np.interp(W0 / 2.0, bottom_pts[:, 0], bottom_pts[:, 1])) / H0
        return {
            "found": edge is not None,
            "pixel_y": edge["pixel_y"] if edge is not None else None,
            "normalized_y": edge["norm_y"] if edge is not None else None,
            "edge_pts": edge.get("pts_ext", edge["pts"]) if edge is not None else None,
            "edge": edge, "cands": cands, "raw": raw, "segs": segs,
            "warped": warped, "M": M, "scale": s, "roi_src": src / s,
            "image_size": (W0, H0),
            "crosswalk_y": cw_y,          # いちばん手前の白線の下の縁（正規化 y）。白線が無ければ None
            "stripes": stripes,           # 見つけた白線 [(上の縁の y, 下の縁の y, ...)]
            "trusted": cw_y is not None and edge is not None,   # 白線の手前の線として選んだか
            "support": support,
            "lines": lines,               # 道路端に選べる線 [(normalized_y, 段差の強さ, cands の番号), ...]（2026-12-02）
            "on_crosswalk": on_cw,        # ロボットのすぐ前に横断歩道の白線が見える帯の数（oncw_enable のときだけ。それ以外は None）
            "bottom_y": bottom_y,         # ROI の下の縁の、画像中央の列での位置（正規化 y）
            "bottom_pts": bottom_pts,     # ROI の下の縁（入力画像の座標の点列。デバッグ画像用）
        }

    def _select(self, cands):
        """
        戻り値: (選んだ候補 または None, いちばん手前の白線の下の縁の y または None, 白線のリスト)
        sig_exclude: 選んだ線の前後の色味を調べ、同じ色味なら除いて選び直す（2026-12-02）
        """
        p = self.p
        res = self._select_once(cands)
        if not p.get("sig_exclude", False):
            return res
        for _ in range(int(p.get("sig_exclude_max", 3))):
            edge = res[0]
            if edge is None:
                return res
            if "sig_ok" not in edge:                   # まだ測っていない（sig_enable のときは全部測ってある）
                self._sig_measure(edge)
            if not edge.get("sig_same", False):
                return res
            res = self._select_once(cands)             # 前後の色味が同じ: その線を除いて選び直す
        return res if not (res[0] is not None and res[0].get("sig_same", False)) else (None, res[1], res[2])

    def _sig_measure(self, c):
        """線 c の前後の色味を測り、同じ色味なら除く印（sig_same）を付ける（sig_exclude）"""
        p = self.p
        c["sig_bins"], c["sig_n"], c["sig_d"], c["sig_n2"] = _sig_check(self._sig_img, c, self._sig_dh, p)
        known = c["sig_n"] >= int(p["sig_min_bins"])
        c["sig_ok"] = bool(known and c["sig_bins"] >= float(p["sig_frac"]) * c["sig_n"])
        c["sig_full"] = bool(known and (not p.get("sig_near2") or c["sig_n2"] >= int(p["sig_min_bins"])))
        c["sig_same"] = bool(known and not c["sig_ok"])

    def _select_once(self, cands):
        p = self.p
        if p.get("cw_enable", True):
            cw_y, stripes = find_crosswalk(cands, p)
            if cw_y is not None:
                return self._select_before_crosswalk(cands, cw_y, stripes), cw_y, stripes
        ok = [c for c in cands if c["ok"] and not c.get("tactile", False) and not c.get("paint", False)
              and c.get("slope_ok", True) and not _excluded(c)]
        if not ok:
            return None, None, []
        strongest = max(c["step"] for c in ok)
        strong = [c for c in ok if c["step"] >= p["rel_th"] * strongest]
        edge = max(strong, key=lambda c: c["norm_y"])          # 十分強いもののうち一番手前
        near = [c for c in ok if edge["norm_y"] < c["norm_y"] <= edge["norm_y"] + p["band_ext"]]
        if near:                                               # 道路端の帯のロボット側の線に寄せる
            edge = max(near, key=lambda c: c["norm_y"])
        return edge, None, []

    def _select_before_crosswalk(self, cands, cw_y, stripes):
        """
        横断歩道があるとき: いちばん手前の白線より手前（cw_margin〜cw_search）で、白線にいちばん近い境界。
        さらに手前の白線の上の縁（向こう側が暗く手前側が白線の明るさの線）は除く。段差の条件は cw_step_th に緩める
        """
        p = self.p
        paint = float(np.median([b[2] for b in stripes]))
        below = []
        for c in cands:
            y = c["norm_y"]
            if (not (cw_y + p["cw_margin"] < y <= cw_y + p["cw_search"]) or c.get("tactile", False)
                    or c.get("paint", False) or not c.get("slope_ok", True) or _excluded(c)):
                continue
            la, lb = c.get("L_far", np.nan), c.get("L_near", np.nan)
            if np.isfinite(la) and np.isfinite(lb) and lb - la >= p["cw_dL"] and abs(lb - paint) <= p["cw_dLsame"]:
                continue                                       # 次の白線の上の縁
            if len(c["steps"]) and c["step"] >= p["cw_step_th"]:
                below.append(c)
        if not below:
            return None
        return min(below, key=lambda c: c["norm_y"])


# --------------------------------------------------------------------------
# 連続検出
# --------------------------------------------------------------------------
class EdgeTracker(object):
    """
    連続検出（v0.2）
      - 位置のそろった検知が count_th フレーム続いたら「確定」
      - 確定後は、予測位置の ±gate に弱い候補（段差の強さ >= support_step）があれば、
        そのフレームの選択が別の線でも追跡を続ける（道路端が一瞬弱く写っても途切れない）
      - 確定した道路端より far_switch 以上向こう（画像の上）の線には乗り換えない。
        白線や向こう側の道路端は、近づいている道路端より必ず向こうにあるため。
        ただし、白線の手前の線として選ばれた検知（trusted）は例外
      - 予測位置と違う検知が同じ位置で count_th フレームそろったら、そちらに乗り換える
        （支えの候補がある間は、trusted の検知でないと乗り換えない）
      - max_miss フレームまでの途切れは直前の位置を保つ（hold）
      - 追っている線が画像の下（予測位置 >= exit_y）まで来たら、exit_band 以内の向こうの線への検知を
        同じ道路端の帯の車道側の線として引き継ぐ（v0.2.1。帯の歩道側の線が ROI の下に出ていくときに
        見失わないため）
      - 確定前でも、予測位置の ±pending_gate に段差の強さ >= pending_step の候補があれば、数は増やさずに
        追跡を保つ（v0.2.1。遠くの道路端は 1 フレームおきにしか選ばれないことが多いため）。
        続けて保つのは pending_max フレームまで（その間に別の線ばかり選ばれる場合に、そちらの確定を妨げないため）
      - 予測位置から外れた検知でも、直前の位置から last_gate 以内なら同じ線として更新する（v0.2.2。幅の広い段差のように
        近い 2 本の線を交互に選ぶと、速さの推定がずれて見失うことがあったため）
      - 弱い候補での更新では、下向きの速さを変えない（v0.2.2）
      - 弱い候補で、今の位置より support_up 以上向こう（画像の上）へは動かさない（v0.3.1。地面の線は、前に進む
        ロボットから遠ざからないため。横断歩道の白線の縁に乗り移るのを防ぐ）
      - 追っている線ごとに番号（track_id）と、最初に見つけた位置（y0）を持つ（v0.3.1。TargetGate が使う）
    """

    def __init__(self, count_th=3, max_jump=0.06, max_miss=2, gate=0.03, support_step=1.0, far_switch=0.03,
                 exit_y=0.93, exit_band=0.12, exit_vscale=0.7, pending_gate=0.02, pending_step=2.0, pending_max=5,
                 last_gate=0.02, support_up=0.012, multi=False, multi_max=2, multi_paint=3):
        # multi / multi_max / multi_paint: 線を 2 本以上同時に追う（2026-12-02。RoadEdgePipeline が使う。このクラスの動きは変えない）
        self.multi = bool(multi)
        self.multi_max = max(0, int(multi_max))
        self.multi_paint = max(1, int(multi_paint))
        self.count_th = max(1, int(count_th))
        self.max_jump = float(max_jump)
        self.max_miss = max(0, int(max_miss))
        self.gate = float(gate)
        self.support_step = float(support_step)
        self.far_switch = float(far_switch)
        self.exit_y = float(exit_y)
        self.exit_band = float(exit_band)
        self.exit_vscale = float(exit_vscale)
        self.pending_gate = float(pending_gate)
        self.pending_step = float(pending_step)
        self.pending_max = max(0, int(pending_max))
        self.last_gate = float(last_gate)
        self.support_up = float(support_up)
        self._clock = 0.0
        self.track_id = 0      # 追っている線の番号（新しい線を追い始めるたびに増える。reset では戻さない）
        self.reset()

    def reset(self):
        self.y = None          # 追っている道路端の位置（normalized_y）
        self.v = 0.0           # 下向きの速さ [normalized_y / s]
        self.t_last = None     # 最後に位置を更新した時刻 [s]
        self.count = 0         # 位置のそろった検知の数
        self.miss = 0          # 続けて途切れた（または外れ値だった）フレーム数
        self.alt_y = None      # 乗り換え候補の位置
        self.alt_count = 0
        self.hold = False      # このフレームで位置を更新できず、直前の位置を保っているか
        self.supported = False  # このフレームで弱い候補に支えられて追跡を続けたか
        self.handover = False   # このフレームで帯の車道側の線に引き継いだか
        self.pending_n = 0      # 確定前に弱い候補で続けて追跡を保ったフレーム数
        self.y0 = None          # 追っている線を最初に見つけた位置
        self.alt_y0 = None      # 乗り換え候補を最初に見つけた位置

    @property
    def confirmed(self):
        return self.y is not None and self.count >= self.count_th

    def _set(self, t, y, count):
        if self.t_last is not None and t > self.t_last and self.y is not None:
            v = (y - self.y) / (t - self.t_last)
            self.v = max(0.0, 0.5 * self.v + 0.5 * v)
        self.y, self.t_last, self.count, self.miss = float(y), t, count, 0

    def _switch(self, t):
        self.y, self.count, self.miss, self.t_last, self.v = self.alt_y, self.alt_count, 0, t, 0.0
        self.y0 = self.alt_y0 if self.alt_y0 is not None else self.alt_y
        self.track_id += 1
        self.alt_y, self.alt_count, self.alt_y0 = None, 0, None
        self.hold = False
        self.pending_n = 0

    def update(self, found, normalized_y, support=(), trusted=False, stamp=None):
        """
        found, normalized_y: このフレームの検知結果
        support: [(normalized_y, 段差の強さ), ...] このフレームの候補（RoadEdgeDetector.detect の "support"）
        trusted: 白線の手前の線として選んだ検知か（detect の "trusted"）
        stamp:   時刻 [s]（省略すると 0.1 秒おきとみなす）
        戻り値: (確定しているか, 確定している位置 normalized_y または None)
        """
        self._clock = float(stamp) if stamp is not None else self._clock + 0.1
        t = self._clock
        self.hold = False
        self.supported = False
        self.handover = False
        y = normalized_y
        if self.y is None:
            if found:
                self.y, self.count, self.miss, self.t_last, self.v = float(y), 1, 0, t, 0.0
                self.pending_n = 0
                self.y0 = float(y)
                self.track_id += 1
            return self.confirmed, (self.y if self.confirmed else None)
        dt = (t - self.t_last) if self.t_last is not None else 0.1
        pred = self.y + self.v * min(dt, 1.0)
        tol = self.gate if self.confirmed else self.max_jump
        if found and (abs(y - pred) <= tol or abs(y - self.y) <= self.last_gate):
            self._set(t, y, self.count + 1)
            self.alt_y, self.alt_count, self.alt_y0 = None, 0, None
            self.pending_n = 0
            return self.confirmed, self.y
        # 確定前: 予測位置の近くの弱い候補で追跡を保つ（数は増やさない。続けて pending_max フレームまで）
        if not self.confirmed and support and self.pending_n < self.pending_max:
            near = [c for c in support if abs(c[0] - pred) <= self.pending_gate and c[1] >= self.pending_step
                    and c[0] >= self.y - self.support_up]
            if near:
                self.y, self.t_last, self.miss = float(min(near, key=lambda c: abs(c[0] - pred))[0]), t, 0
                self.pending_n += 1
                self.supported = True
                return False, None
        # 画像の下まで来た線から、帯の向こう側（車道側）の線へ引き継ぐ
        if (self.confirmed and found and pred >= self.exit_y
                and pred - self.exit_band <= y <= pred - self.gate):
            self.y, self.t_last, self.count, self.miss = float(y), t, self.count + 1, 0
            self.v *= self.exit_vscale
            self.alt_y, self.alt_count, self.alt_y0 = None, 0, None
            self.handover = True
            return self.confirmed, self.y
        # 予測位置の近くの弱い候補
        sup = None
        if self.confirmed and support:
            near = [c for c in support if abs(c[0] - pred) <= self.gate and c[1] >= self.support_step
                    and c[0] >= self.y - self.support_up]
            if near:
                sup = min(near, key=lambda c: abs(c[0] - pred))[0]
        # 別の線の検知は乗り換え候補として数える
        if found and (trusted or sup is None):
            far_lim = 1.0 if trusted else max(self.gate, self.far_switch)
            if not (self.confirmed and y < pred - far_lim):
                if self.alt_y is not None and abs(y - self.alt_y) <= self.max_jump:
                    self.alt_y, self.alt_count = float(y), self.alt_count + 1
                else:
                    self.alt_y, self.alt_count, self.alt_y0 = float(y), 1, float(y)
                if self.alt_count >= self.count_th:
                    self._switch(t)
                    return self.confirmed, self.y
        if sup is not None:
            v = self.v
            self._set(t, sup, self.count + 1)
            self.v = v           # 弱い候補での更新では速さを変えない
            self.supported = True
            return self.confirmed, self.y
        self.miss += 1
        self.hold = True
        if self.miss > self.max_miss:
            if self.alt_y is not None:
                self._switch(t)
            else:
                self.reset()
        return self.confirmed, (self.y if self.confirmed else None)
