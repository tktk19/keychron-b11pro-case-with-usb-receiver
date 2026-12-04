# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["build123d", "ocp_vscode", "shapely"]
# ///
"""
Keychron B11 Pro の折りたたみケース V3「横入れ」型 (build123d)。ふたのない袋 (スリーブ) に、右の長い曲線の辺から
キーボードを -X の向きに差し込む。USB-A の 2.4GHz レシーバー (ドングル) は、ケースの上の面の USB の口に差して留める。

実物の寸法・実物モデル・当たりの確認は b11_common.py (座標の決め方もそこ)。

■ 形
  - 折りたたんだキーボードは、左右の長い辺が同じ向きに反った帯の形。差し込む向き (-X) に沿う上と下の辺はほぼまっすぐ
    なので、凹み (キーボードが入口から奥まで通る道すじ全部。shapely で計算) はキーボードの形にほぼ沿う:
      奥 (左) の壁は左の曲線に、上と下の壁は上と下の辺に沿う。入口の近くの上と下に、数 mm のくさび形のすき間だけ残る。
  - 入口はキーボードの右の曲線から MOUTH_EXTRA 先で、曲線に沿って切る。入口の真ん中に、上下の面とも半円のつまむ切り欠き。
  - 入口の手前の天井に、キーボードの右の辺に沿った低い山 (RIB) があり、キーボードは押し込んで山を越える (抜け止め)。
  - 左上 (キーボードの左の曲線の外) は詰まっているので、そこに USB-A の口を掘る。ドングルは上の面から -Y の向きに差す。
  - Z 0 がケースの下の面。キーボードは下の板の上 (Z = FLOOR) に置く。

■ 刷り方
  - 下の辺 (Y が小さい側) を下にして立てて刷る (STL はその向き。USB の口が上を向く)。高さ約 203mm。サポートなし。ブリム推奨。
    寝かせて刷ると天井 (幅 120mm 以上) がブリッジになるので不可。
  - ハーフ版 (A1 mini など 180mm 角のプリンタ): Y = HALF_Y で A (下) と B (上) に分けて刷る (どちらも 180mm 以内)。
    A は下の辺を下に、B は分け目を下にして立てる。上下の板は外側 1mm を A から 8mm 伸ばして重ね合わせる。
    貼り合わせ: 左の詰まった所のピンの穴 (2 つ) に 1.75mm のフィラメントを 12mm に切って差し、重ね合わせと
    分け目の面に接着剤 (瞬間接着剤・PLA ならエポキシも可) を付けて押さえる。
  - PLA / PETG、0.2mm 積層・壁 3 本以上・インフィル 15%。

実行:
  uv run b11pro_case_v3_yokoire.py              ケースと実物モデルを OCP CAD Viewer に表示
  uv run b11pro_case_v3_yokoire.py --export     STL を出す (ケース・ハーフ版 A/B・USB の口の試し刷り・入口の試し刷り)
  uv run --with matplotlib b11pro_case_v3_yokoire.py --fit --no-show
                                                実物モデルを置いて当たりを調べる。FitCheck/v3_yokoire.png に断面図
"""
import argparse
import math
import sys
from functools import lru_cache
from pathlib import Path

from build123d import Plane, Polygon, Pos, Rot, export_stl, extrude

import b11_common as bc
from b11_common import KB_X, KB_Y, KB_T, block, cyl_z

# ==========================================
# ケースの寸法
# ==========================================
C_XY = 0.8           # キーボードの輪郭と凹みの壁のすき間 (片側)
C_Z = 1.0            # キーボードの厚さの上のすき間
WALL = 2.4           # 奥 (左) と上下の壁の厚さ
FLOOR = 2.0          # 下の板の厚さ
CEIL = 2.0           # 上の板の厚さ
R_OUT = 6.0          # 外形の角の丸み (上から見て)
MOUTH_EXTRA = 8.5    # 入口をキーボードの右の辺よりどれだけ先にするか
LEAD = 0.8           # 入口を広げる量 (差し込みやすく)
LEAD_L = 3.0         # 入口を広げる長さ
GRIP_R = 25.0        # 入口のつまむ切り欠きの半径 (キーボードが約 16mm 見える)。2026-12-04 に 17 → 25 (つまみやすく)。上下の端は 45° (grip2d)
GRIP_Y = 100.0       # 切り欠きの中心の Y (入口の曲線の上)
# 抜け止めの山 (天井の内側から下へ出る。キーボードの右の辺に沿う)
RIB_H = 1.3          # 天井から出る高さ。C_Z (1.0) を越えた分 (0.3) だけキーボードを押して越える
RIB_W = 2.4          # 山の根元の幅 (先は細くする)
RIB_GAP = 1.5        # キーボードの右の辺から山の手前までのすき間 (山の先は入口の広げの段より奥)
RIB_Y = [(30.0, 78.0), (122.0, 170.0)]   # 山を置く Y の範囲 (切り欠きを避けて 2 本)
MOUTH_TEST_Y1 = 45.0  # 入口の試し刷りの上の端 (下の端から約 48mm。山が 15mm 入る)

# USB-A の口 (ドングル)
DG_PLUG_C = 0.10     # コネクタと口のすき間 (片側)。2026-12-04 の試し刷り: 0.05 はきつくて入らない、0.10 は少しゆるい
# クラッシュリブ: コネクタの穴の広い面 (12mm の面) に立てる細い山。差すと少しつぶれてコネクタを押さえる (留める仕組み)
CRUSH_H = 0.20       # 山がコネクタに食い込む量。2026-12-04 の試し刷りで入ったのが 0.20
CRUSH_L = 5.0        # 山の長さ (コネクタの先の側の 5mm だけ)。2026-12-04 の 4 回目の試し刷りで決めた
CRUSH_SIDES = (1,)   # 山を付ける広い面 (片方だけ、山 2 本)。同上。ぬるっと入り、奥まで入れると抜けず、つまめばすっと抜ける
CRUSH_R = 0.5        # 山の丸みの半径
CRUSH_X = 3.5        # 山の位置 (コネクタの幅の真ん中から ±)
CRUSH_IN = 1.5       # 山はコネクタの穴の入口から CRUSH_IN 奥から始める (差し始めを楽に)
DG_C = 0.25          # 飛び出した部分と凹みのすき間 (片側)
DG_END_C = 0.3       # コネクタの先と口の奥のすき間
DG_STICK = 4.5       # 飛び出した部分の後ろの端を、段の面からこれだけ外へ出す (つまんで抜くため。4 回目の試し刷りで決めた)
DG_NOTCH = DG_STICK + DG_END_C  # 左上の角を、上の面からこれだけ段に削る (出した所が外形の線より内に入る)
DG_NOTCH_X1 = 22.0   # 段の右の端の X (ドングルの右の端 16.6 + 指の逃げ)
DG_NOTCH_R = 2.0     # 段の角の丸み
DG_X = 9.5           # ドングルの幅の真ん中の X (左上)
DG_GRIP_L = 4.5      # 飛び出した部分の上下をつまむ切り欠きの長さ (試し刷り用。本番は DG_STICK だけ外へ出すので使わない)

# USB ケーブルの凹み (左の詰まった所。上の面から、折りたたんだケーブルを押し込む)
CB_D = 3.6           # ケーブルの太さ (実測)。USB-A ↔ C、長さ 52cm (実測)、三つ折りで約 13cm (実測)
CB_WALL = 2.0        # 凹みとまわり (外の面・キーボードの凹み・ドングルの口) のあいだの壁
CB_DEPTH = 2 * CB_D + 0.8   # 凹みの深さ (ふちの下から)。ケーブル 2 段
CB_LIP_T = 1.2       # 口のふちの厚さ (上の面から)
CB_LIP = 1.0         # 口のふちの張り出し (片側)。2026-12-04 に 1.0 → 2.0 → 1.0 (2.0 は試し刷りで三つ折りのケーブルがぎりぎり入らない。細いケーブルを探す予定)
CB_OPEN_MIN = CB_D + 0.2   # 口の幅の最小。これより狭くなる所 (凹みの細い下の端) は口をふさぎ、ふちの下にもぐらせる
CB_MIN_W = 5.0       # これより細い所は凹みにしない (下の端)
CB_Y0 = 20.0         # 凹みを探す下の端の Y (実際は幅 CB_MIN_W の所から始まる)

# ハーフ版 (A1 mini など、180mm 角のプリンタ用): Y = HALF_Y で 2 つに分けて刷り、貼り合わせる
HALF_Y = 120.0       # 分け目 (山を避ける。左の詰まった所が約 23mm ある。つまむ切り欠きは Y 65〜135 で分け目をまたぐ)
LAP_T = 1.0          # 重ね合わせ: 上下の板の外側 LAP_T を、下の部品 (A) から上へ LAP_L 伸ばす
LAP_L = 8.0
PIN_D = 2.0          # 位置合わせのピンの穴 (1.75mm のフィラメントを切って差す)
PIN_DEPTH = 6.0      # ピンの穴の深さ (片側)
PIN_Z = (3.0, 6.5)   # ピンの穴の高さ (左の詰まった所に 2 つ。上はケーブルの凹みなので、その下に)
BED = 180.0          # プリンタの刷れる大きさ (A1 mini: 180 x 180 x 180)

CAV_H = KB_T + C_Z
H = FLOOR + CAV_H + CEIL                    # ケースの厚さ
Z_CEIL = FLOOR + CAV_H                      # 天井の内の面
X0 = -C_XY - WALL                           # 奥の外の面 (左)
Y0, Y1 = -C_XY - WALL, KB_Y + C_XY + WALL   # 下と上の外の面
DG_Z = H / 2                                # ドングルの厚さの真ん中


# ==========================================
# 上から見た形 (shapely で計算)
# ==========================================
def _k():
    from shapely.geometry import Polygon as SPoly
    return SPoly(bc.KB_OUTLINE)


def _sweep(poly, dx, L=400.0):
    """poly を X の向きに dx * L 引きずった形"""
    from shapely.affinity import translate
    from shapely.geometry import Polygon as SPoly
    from shapely.ops import unary_union
    pieces = [poly, translate(poly, dx * L, 0)]
    cs = list(poly.exterior.coords)
    for a, b in zip(cs, cs[1:]):
        q = SPoly([a, b, (b[0] + dx * L, b[1]), (a[0] + dx * L, a[1])])
        if q.area > 1e-6:
            pieces.append(q.buffer(0))
    return unary_union(pieces)


@lru_cache(None)
def _cavity2d(grow=C_XY):
    """凹み: キーボードを +X の側から差し込む道すじ全部を grow だけ広げた形"""
    return _sweep(_k(), +1).buffer(grow, quad_segs=8)


MOUTH_WIN = 6.0      # 入口の線: 前後 MOUTH_WIN の範囲でキーボードの右の辺がいちばん右の所 + MOUTH_EXTRA


def _right_edge(y):
    """キーボードの Y=y の行の右の端 (行がなければ None)"""
    from shapely.geometry import LineString
    g = _k().intersection(LineString([(-50, y), (KB_X + 50, y)]))
    return None if g.is_empty else g.bounds[2]


def mouth_x(y):
    """入口の線の X。上と下の壁の行 (キーボードの外) は、いちばん近い行の値を使う"""
    yc = min(max(y, 0.3), KB_Y - 0.3)
    xs = [_right_edge(yc + d) for d in [i * 0.5 - MOUTH_WIN for i in range(int(MOUTH_WIN * 4) + 1)]]
    return max(x for x in xs if x is not None) + MOUTH_EXTRA


@lru_cache(None)
def grip2d(cx):
    """入口のつまむ切り欠き (上から見て): 半径 GRIP_R の丸の、上と下の端を 45° の斜めの線にした形。
    立てて刷ると丸の上の端が真横の張り出しになるので、45° までにしてサポートなしで刷れるようにする
    (下の端は張り出しにならないが、見た目をそろえる)"""
    from shapely.geometry import Point, Polygon as SPoly
    r, y = GRIP_R, GRIP_Y
    k = r / math.sqrt(2)
    L = 2 * r   # 斜めの線を、入口の辺 (cx より右へずれている所もある) の外まで伸ばす
    tip = SPoly([(cx - k, y + k), (cx - k + L, y + k + L), (cx + 2 * L, y + k + L),
                 (cx + 2 * L, y - k - L), (cx - k + L, y - k - L), (cx - k, y - k)])
    return Point(cx, y).buffer(r, quad_segs=32).union(tip)


def cable_pocket2d():
    """ケーブルの凹み (上から見て): 左の詰まった所から、まわりに CB_WALL の壁を残した形。
    上の端はドングルの口の先から CB_WALL 手前。細い所 (CB_MIN_W 未満) は除く"""
    from shapely.geometry import box
    y1 = Y1 - DG_NOTCH + DG_STICK - (bc.DG_LEN + DG_END_C) - CB_WALL
    reg = _outer2d().buffer(-CB_WALL).difference(_cavity2d().buffer(CB_WALL)).intersection(
        box(X0 - 1, CB_Y0, KB_X / 2, y1))
    reg = reg.buffer(-CB_MIN_W / 2, quad_segs=8).buffer(CB_MIN_W / 2, quad_segs=8)
    return max(getattr(reg, "geoms", [reg]), key=lambda g: g.area)


def cable_pocket():
    """ケーブルの凹み (立体): 深さ CB_DEPTH の凹み + 上の面の口 (ふち CB_LIP の分だけ狭い)。
    口の幅が CB_OPEN_MIN より狭い所は口にしない (ケーブルが通らないので、ふさいで中へもぐらせる)"""
    pk = cable_pocket2d()
    z_lip = H - CB_LIP_T
    r = CB_OPEN_MIN / 2
    mouth = pk.buffer(-CB_LIP, quad_segs=8).buffer(-r, quad_segs=8).buffer(r, quad_segs=8)
    return _prism(pk, z_lip - CB_DEPTH, z_lip + 0.01) + _prism(mouth, z_lip, H + 1)


def _outer2d():
    """ケースの外形 (上から見て): _body2d() の左上の角を DG_NOTCH の段に削った形。
    ドングルの出した所が段の上に立ち、まわりがあくので上下からつまめる"""
    from shapely.geometry import box
    b = _body2d().difference(box(X0 - 10, Y1 - DG_NOTCH, DG_NOTCH_X1, Y1 + 10))
    r = DG_NOTCH_R
    return b.buffer(r, quad_segs=8).buffer(-2 * r, quad_segs=8).buffer(r, quad_segs=8)


def _body2d():
    """ケースの外形 (上から): 左は X0 のまっすぐ、右は入口の線 (キーボードの右の曲線に沿う)。角を R_OUT で丸める"""
    from shapely.geometry import Polygon as SPoly
    n = int((Y1 - Y0) / 0.5)
    ys = [Y0 + (Y1 - Y0) * i / n for i in range(n + 1)]
    pts = [(X0, Y0)] + [(mouth_x(y), y) for y in ys] + [(X0, Y1)]
    b = SPoly(pts).buffer(0)
    return b.buffer(-R_OUT, quad_segs=8).buffer(R_OUT, quad_segs=8)


def _to_face(sp):
    from shapely.geometry.polygon import orient
    sp = orient(sp.simplify(0.02), 1.0)   # 反時計回り (時計回りだと押し出しが下を向く)
    return Polygon(*list(sp.exterior.coords)[:-1], align=None)


def _prism(sp, z0, z1):
    return Pos(0, 0, z0) * extrude(_to_face(sp), amount=z1 - z0)


def wedge_max():
    """くさび形のすき間の最大の厚さ (mm, X, "上"/"下")。差し込む向きに沿う上と下の辺で、凹みがキーボード + C_XY より広い所"""
    # キーボードの縦の列ごとに、凹みの上下の端とキーボードの上下の端の差 (- C_XY) を測る
    from shapely.geometry import LineString
    cav, k, worst = _cavity2d(), _k(), (0.0, 0.0, "")
    for i in range(1, 143):
        x = float(i)
        line = LineString([(x, -50), (x, KB_Y + 50)])
        kc, cc = k.intersection(line), cav.intersection(line)
        # キーボードの列が上の辺から下の辺まで通っている所だけ (右の曲線の近くの列は入口の先を測ってしまう)
        if kc.is_empty or cc.is_empty or kc.bounds[3] - kc.bounds[1] < KB_Y - 12:
            continue
        for g, side in ((kc.bounds[1] - cc.bounds[1] - C_XY, "下"), (cc.bounds[3] - kc.bounds[3] - C_XY, "上")):
            if g > worst[0]:
                worst = (g, x, side)
    return worst


# ==========================================
# 実物モデル
# ==========================================
def keyboard_shape(dx=0.0):
    """実物モデル: キーボード (奥まで入れた位置から +X へ dx 戻した位置)"""
    return Pos(dx, 0, 0) * bc.keyboard_shape(FLOOR)


def _dongle_place(dy=0.0):
    """ドングルの座標 → ケースの座標 (コネクタが -Y、飛び出した部分の後ろの端が段の面 + DG_STICK = 上の面 - DG_END_C)。
    dy: 差し込む途中で +Y へ dy 戻した位置"""
    return Pos(DG_X, Y1 - DG_NOTCH + DG_STICK + dy, DG_Z) * Rot(0, 0, 180)


def dongle_shape(dy=0.0):
    return _dongle_place(dy) * bc.dongle_local()


# ==========================================
# 形の部品
# ==========================================
def port_local(plug_c=DG_PLUG_C, grip_h=None, crush_h=CRUSH_H, through=0.0, crush_l=CRUSH_L, crush_sides=CRUSH_SIDES):
    """USB-A の口 (ドングルの座標: コネクタが +Y、後ろの端が Y=0)。コネクタの穴 + 飛び出した部分の凹み
    + 飛び出した部分を上下からつまむ切り欠き (Z ±grip_h まで抜く)。
    コネクタの穴の広い面 (Z の向きの面) に、crush_h だけコネクタに食い込むクラッシュリブを 4 本残す。
    through: コネクタの穴をコネクタの先の奥へさらに伸ばす長さ (試し刷りで底を抜くとき)。
    crush_l: 山の長さ (コネクタの先の側から)。None は CRUSH_IN の所からコネクタの先まで全部。
      奥の側だけにすると、差し込みの終わりの crush_l だけ手応えがあり、抜くときも始めの crush_l だけ固い。
    crush_sides: 山を付ける広い面 (-1 / +1 の片方だけにすると、山は 2 本)。
    ドングルは飛び出した部分の段 (肩) が凹みの段に当たって止まるので、底を抜いても差す深さは同じ"""
    c = DG_C
    body = block(-bc.DG_BODY_W / 2 - c, -DG_END_C - 1, bc.DG_BODY_W / 2 + c, bc.DG_BODY_L + c,
                 -bc.DG_BODY_T / 2 - c, bc.DG_BODY_T / 2 + c)
    plug = block(-bc.DG_PLUG_W / 2 - plug_c, bc.DG_BODY_L, bc.DG_PLUG_W / 2 + plug_c, bc.DG_LEN + DG_END_C + through,
                 -bc.DG_PLUG_T / 2 - plug_c, bc.DG_PLUG_T / 2 + plug_c)
    if crush_h > 0:
        from build123d import Cylinder, Align
        y0, y1 = bc.DG_BODY_L + CRUSH_IN, bc.DG_LEN + DG_END_C
        if crush_l is not None:
            y0 = max(y0, bc.DG_LEN - crush_l)
        for sx in (-1, 1):
            for sz in crush_sides:
                zc = sz * (bc.DG_PLUG_T / 2 - crush_h + CRUSH_R)
                cyl = Pos(sx * CRUSH_X, (y0 + y1) / 2, zc) * Rot(90, 0, 0) * Cylinder(
                    CRUSH_R, y1 - y0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
                plug -= cyl
    port = body + plug
    if grip_h:
        port += block(-bc.DG_BODY_W / 2 + 1.5, -DG_END_C - 1, bc.DG_BODY_W / 2 - 1.5, DG_GRIP_L - DG_END_C,
                      -grip_h, grip_h)
    return port


def rib():
    """抜け止めの山: 天井の内の面から RIB_H 下へ出る帯 (キーボードの右の辺に沿う)。先を細くした台形の断面"""
    from shapely.geometry import box
    k = _k()
    d0 = C_XY + RIB_GAP
    band = k.buffer(d0 + RIB_W, quad_segs=8).difference(k.buffer(d0, quad_segs=8))
    band = band.intersection(_sweep(k, +1).difference(k))   # キーボードの右 (入口の側) だけ
    shape = None
    for y0, y1 in RIB_Y:
        piece = band.intersection(box(-10, y0, KB_X + 30, y1))
        for g in getattr(piece, "geoms", [piece]):
            if g.area < 1:
                continue
            # 根元 (天井) は RIB_W、先は 0.6 幅の台形: 2 段に分けて近似する
            s = _prism(g, Z_CEIL - RIB_H / 2, Z_CEIL + 0.01)
            g2 = g.buffer(-(RIB_W - 0.6) / 2 / 2, quad_segs=4)
            if not g2.is_empty:
                for g3 in getattr(g2, "geoms", [g2]):
                    s += _prism(g3, Z_CEIL - RIB_H, Z_CEIL - RIB_H / 2 + 0.01)
            shape = s if shape is None else shape + s
    return shape


def case_body(with_rib=True):
    """ケース。with_rib=False は、わざと当てる所 (抜け止めの山・USB の口のクラッシュリブ) なし (当たりの確認用)"""
    body = _prism(_outer2d(), 0, H)
    body -= _prism(_cavity2d(), FLOOR, Z_CEIL)
    # 入口を広げる (段): 入口の曲線から LEAD_L 内側まで
    from shapely.geometry import box
    mouth_band = _body2d().difference(_body2d().buffer(-LEAD_L)).intersection(_cavity2d(C_XY + LEAD))
    mouth_band = mouth_band.intersection(box(-10, 0.5, KB_X + 50, KB_Y - 0.5))
    # 入口の側 (キーボードの右の辺より右) だけ。左の奥の壁の縁まで広げないように
    right_of_kb = _sweep(_k(), +1).difference(_sweep(_k(), -1))
    mouth_band = mouth_band.intersection(right_of_kb.buffer(C_XY + LEAD + 0.5, quad_segs=8))
    for g in getattr(mouth_band, "geoms", [mouth_band]):
        if g.area > 0.5:
            body -= _prism(g, FLOOR - LEAD, Z_CEIL + LEAD)
    # つまむ切り欠き (入口の曲線の上、上下の面)
    mouth_x = max(x for x, y in _body2d().exterior.coords if abs(y - GRIP_Y) < 3)
    grip = _prism(grip2d(mouth_x), -1, H + 1)
    body -= grip
    body -= _dongle_place() * port_local(crush_h=CRUSH_H if with_rib else 0.0)
    body -= cable_pocket()
    if with_rib:
        body += rib() - grip
    return body


def pin_x():
    """位置合わせのピンの X: 分け目での左の詰まった所 (外の面 X0 から凹みまで) の真ん中"""
    from shapely.geometry import LineString
    g = _cavity2d().intersection(LineString([(-50, HALF_Y), (KB_X + 50, HALF_Y)]))
    return (X0 + g.bounds[0]) / 2


def halves(body=None):
    """ハーフ版: (A 下の部品 Y < HALF_Y、B 上の部品)。上下の板は外側 LAP_T を A から LAP_L 伸ばして重ね合わせる。
    左の詰まった所に、位置合わせのピンの穴 (両方に PIN_DEPTH)"""
    body = case_body() if body is None else body
    big = 400.0
    region_a = block(-big, -big, big, HALF_Y, -1, H + 1)
    region_a += block(-big, HALF_Y - 0.01, big, HALF_Y + LAP_L, -1, LAP_T)
    region_a += block(-big, HALF_Y - 0.01, big, HALF_Y + LAP_L, H - LAP_T, H + 1)
    a, b = body & region_a, body - region_a
    from build123d import Cylinder, Align
    for z in PIN_Z:
        pin = Pos(pin_x(), HALF_Y, z) * Rot(90, 0, 0) * Cylinder(PIN_D / 2, 2 * PIN_DEPTH,
                                                                  align=(Align.CENTER, Align.CENTER, Align.CENTER))
        a, b = a - pin, b - pin
    return a, b


def check_halves(body):
    """ハーフ版の確かめ: A と B が重ならない・足すと元の形・どちらもプリンタに入る。問題があれば 1"""
    a, b = halves(body)
    bad = 0
    print("■ ハーフ版")
    ov = (a & b).volume
    pins = len(PIN_Z) * 3.14159 * (PIN_D / 2) ** 2 * 2 * PIN_DEPTH
    lost = body.volume - a.volume - b.volume
    for label, ok, val in [("A と B の重なり (mm3)", ov < 1e-3, f"{ov:.3f}"),
                           ("元の形との差 = ピンの穴 (mm3)", abs(lost - pins) < 1.0, f"{lost:.1f} (ピンの穴 {pins:.1f})")]:
        bad += not ok
        print(f"  {'OK ' if ok else 'NG '} {label}: {val}")
    for name, part in (("A (下)", a), ("B (上)", b)):
        s = part.bounding_box().size
        ok = max(s.X, s.Y, s.Z) <= BED
        bad += not ok
        print(f"  {'OK ' if ok else 'NG '} {name} の大きさ: {s.X:.1f} x {s.Y:.1f} x {s.Z:.1f} mm (≦ {BED:.0f})")
    return bad


def port_fit_test():
    """USB の口の試し刷り (4 回目): 4 つの口 (口が上を向く)。印 (上の面の小さな丸い窪み) の数で見分ける。
    どれもすき間 0.10・山の高さ 0.20・出す長さ 4.5mm。山の長さと本数で、押す力を変える:
      1: 山 4 本・長さ全部 (3 回目の 2 と同じ)、2: 山 4 本・奥の 5mm だけ、
      3: 山 2 本 (片方の面)・長さ全部、4: 山 2 本・奥の 5mm だけ
    (1 回目 2026-12-04: すき間 0.05 はきつくて入らない、0.10 は少しゆるい (振ると抜ける)。
     2 回目 2026-12-04: すき間 0.075・山なし / 0.10・山 0.15 は入らない、0.10・山 0.10 はぎりぎり入る、
     0.10・山 0.20 は入りはちょうどよい。どれも奥まで入れる (面と同じ高さ) と、つまめず抜けない。
     3 回目 2026-12-04: 山 0.10 (出す 2.5 / 4) は入らない。山 0.20・出す 2.5 は力を入れると入り、ちょうどよい
     (奥まで入れると、つまむ所が足りず裏から押す)。山 0.20・出す 4 はきつい。
     CAD の口の幅は山 0.10 → 4.30、0.20 → 4.10 でねらいどおりなのに、2 回続けて逆の結果。
     山が細い (幅 1mm 弱) ので、山の高さは刷り上がりで決まらないとみて、高さは入った 0.20 に決め、長さと本数で調べる)
    抜くときは、出ている所をつまむ (上の切り欠きは本番と同じ)。コネクタの穴は底まで抜いてある (下から押し出すこともできる)"""
    w = bc.DG_BODY_W + 6
    t = bc.DG_BODY_T + 4
    d = bc.DG_LEN + DG_END_C
    piece = block(0, 0, w * 4, t, 0, d)
    stick = 4.5
    for i, (cl, sides) in enumerate([(None, (-1, 1)), (5.0, (-1, 1)), (None, (1,)), (5.0, (1,))]):
        xc = w * i + w / 2
        # ドングルの座標の +Y (コネクタ) をここの -Z (下) へ向ける。ドングルの後ろの端が上の面から stick だけ出る
        # つまむ切り欠きは本番と同じ (上の面から DG_GRIP_L、前後の面まで抜く)。コネクタの穴は底まで抜く (フィラメントの節約)
        piece -= Pos(xc, t / 2, d + stick) * Rot(-90, 0, 0) * port_local(plug_c=0.10, grip_h=t, crush_h=0.20,
                                                                         through=5.0 + stick, crush_l=cl,
                                                                         crush_sides=sides)
        for k in range(i + 1):
            piece -= Pos(xc - bc.DG_BODY_W / 2 - 1.0, 1.2 + 2.0 * k, d - 0.6) * cyl_z(0, 0, 0, 1, 0.7)
    return piece


def cable_fit_test():
    """ケーブルの凹みの試し刷り: 本番の凹みのまわりだけを切り出した形 (凹みの底の板から上、壁 CB_WALL を付けて)。
    束ねたケーブルを押し込んで、入るか・出てこないか・取り出せるかを見る"""
    pk = cable_pocket2d()
    z0 = H - CB_LIP_T - CB_DEPTH - FLOOR
    return case_body() & _prism(pk.buffer(CB_WALL + 0.01, quad_segs=8), z0, H + 1)


def mouth_fit_test():
    """入口の試し刷り: ケースの下の端から Y = MOUTH_TEST_Y1 までを切り出した形 (高さ約 48mm)。
    下の壁が土台になり、キーボードの下の辺がそこに当たって止まる。輪郭 (左下・下の辺)・入口の曲線・山の強さを見る。
    山は下の 1 本 (Y 30〜78) の始めの 15mm だけ入る。本番は 48mm が 2 本なので、押す力は長さの割合で読む"""
    return case_body() & block(-50, Y0 - 1, KB_X + 50, MOUTH_TEST_Y1, -1, H + 1)


def fit(out_png):
    body = case_body()
    body_nr = case_body(with_rib=False)
    kb, dg = keyboard_shape(), dongle_shape()
    zc_kb = FLOOR + KB_T / 2
    plug = _dongle_place() * bc.dongle_plug_local()
    dbody = _dongle_place() * bc.dongle_body_local()
    gaps = [
        (f"キーボードの左・上・下 (Z={zc_kb:.1f} の断面)", bc.section_gap(kb, body, Plane.XY.offset(zc_kb)), None),
        ("キーボードの上 → 天井", Z_CEIL - kb.bounding_box().max.Z, None),
        ("キーボードの右の辺 → 山", RIB_GAP, None),
        ("山がキーボードを押す量 (わざと。0.2〜0.5)", RIB_H - C_Z, 0.2),
        ("ドングルの飛び出した部分のまわり", dbody.distance_to(body_nr), None),
        ("ドングルのコネクタのまわり (クラッシュリブなし)", plug.distance_to(body_nr), 0.05),
        ("クラッシュリブがコネクタを押す量 (わざと)", CRUSH_H, 0.05),
        ("ドングル ↔ キーボードの凹み (壁の厚さ)", dg.distance_to(_prism(_cavity2d(), FLOOR, Z_CEIL)), 1.2),
        ("くさび形のすき間の最大 (参考。{2}の辺、X={1:.0f})".format(*wedge_max()), wedge_max()[0], 0.0),
    ]
    # ケーブルの凹みのまわりの壁 (凹みは実物モデルを置かず、壁の厚さで見る)
    cp = cable_pocket()
    from build123d import Cylinder, Align
    pins = None
    for z in PIN_Z:
        pin = Pos(pin_x(), HALF_Y, z) * Rot(90, 0, 0) * Cylinder(PIN_D / 2, 2 * PIN_DEPTH,
                                                                  align=(Align.CENTER, Align.CENTER, Align.CENTER))
        pins = pin if pins is None else pins + pin
    pk = cable_pocket2d()
    gaps += [
        ("ケーブルの凹み ↔ キーボードの凹み (壁の厚さ)", cp.distance_to(_prism(_cavity2d(), FLOOR, Z_CEIL)), CB_WALL - 0.05),
        ("ケーブルの凹み ↔ ドングルの口 (壁の厚さ)", cp.distance_to(_dongle_place() * port_local(crush_h=0.0)), CB_WALL - 0.05),
        ("ケーブルの凹み ↔ 外の面 (壁の厚さ)", pk.exterior.distance(_outer2d().exterior), CB_WALL - 0.05),
        ("ケーブルの凹みの底 ↔ ピンの穴 (ハーフ版)", cp.distance_to(pins), 1.0),
        ("ケーブルの凹みの底の板 (下の面から)", H - CB_LIP_T - CB_DEPTH, FLOOR),
        ("ケーブルの凹みの大きさ (参考。Y の範囲)", pk.bounds[3] - pk.bounds[1], 120.0),
    ]
    paths = [(f"キーボード (+X {t:.0f}mm 戻し)", keyboard_shape(t), "ケース (わざと当てる所なし)") for t in (3, 20, 60, 110, 160)]
    paths += [(f"ドングル (+Y {t:.0f}mm 戻し)", dongle_shape(t), "ケース (わざと当てる所なし)") for t in (3, 10, 25)]
    sections = [
        (f"上から Z={zc_kb:.1f} (キーボードの真ん中)", Plane.XY.offset(zc_kb), lambda p: (p.X, p.Y), None),
        (f"上から Z={DG_Z:.1f} (ドングルの真ん中)", Plane.XY.offset(DG_Z), lambda p: (p.X, p.Y),
         (X0 - 3, 45, 150, Y1 + 3)),
        ("横 Y=55 (入口と山を通る)", Plane.XZ.offset(-55), lambda p: (p.X, p.Z), (100, 150, -1, H + 1)),
        (f"縦 X={DG_X:.1f} (ドングルを通る)", Plane.YZ.offset(DG_X), lambda p: (p.Y, p.Z), (165, Y1 + 3, -1, H + 1)),
        (f"上から Z={H - CB_LIP_T - 1:.1f} (ケーブルの凹み)", Plane.XY.offset(H - CB_LIP_T - 1), lambda p: (p.X, p.Y),
         (X0 - 3, 40, 40, Y1 + 3)),
        ("横 Y=140 (ケーブルの凹みを通る)", Plane.XZ.offset(-140), lambda p: (p.X, p.Z), (X0 - 2, 30, -1, H + 1)),
    ]
    # 食い込みは、わざと当てる所なしのケースで見る。奥まで入れたキーボードは山を越えているので、山ありでも見る
    r = bc.fit_check({"ケース (わざと当てる所なし)": body_nr}, {"キーボード": kb, "ドングル": dg}, gaps,
                     extra_pairs=[("キーボード", "ドングル"), ("キーボード", "ケース")], paths=paths,
                     sections=sections, out_png=out_png, others={"ケース": body})
    bad = check_halves(body)
    if out_png:
        _draw_halves(body, out_png.replace(".png", "_half.png"))
    print("ハーフ版: 問題なし" if not bad else f"ハーフ版: {bad} 件の問題あり")
    return 1 if (r or bad) else 0


def _draw_halves(body, out_png):
    """ハーフ版の分け目の断面図: 横から (X = ピンの位置・X=80 の板の重ね合わせ)"""
    a, b = halves(body)
    lim = (HALF_Y - 12, HALF_Y + 14, -1, H + 1)
    sections = [
        (f"縦 X={pin_x():.1f} (ピンの穴を通る)", Plane.YZ.offset(pin_x()), lambda p: (p.Y, p.Z), lim),
        ("縦 X=80 (上下の板の重ね合わせ)", Plane.YZ.offset(80), lambda p: (p.Y, p.Z), lim),
    ]
    bc._draw_sections({"A (下)": a, "B (上)": b}, {}, sections, out_png)
    print(f"ハーフ版の断面図: {out_png}")


def main():
    ap = argparse.ArgumentParser(description="Keychron B11 Pro の折りたたみケース V3 横入れ")
    ap.add_argument("--export", action="store_true", help="STL を出す")
    ap.add_argument("--no-show", action="store_true", help="ビューアに表示しない")
    ap.add_argument("--fit", action="store_true", help="実物モデルを置いて当たりを調べる (FitCheck/v3_yokoire.png も描く)")
    args = ap.parse_args()
    here = Path(__file__).resolve().parent
    if args.fit:
        (here / "FitCheck").mkdir(exist_ok=True)
        sys.exit(fit(str(here / "FitCheck" / "v3_yokoire.png")))
    body = case_body()
    bb = body.bounding_box()
    print(f"外形: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
    if args.export:
        stand = Pos(0, 0, -Y0) * Rot(90, 0, 0) * body   # 下の辺を下にして立てる (+Y → +Z)
        parts = {
            "B11_V3_Yokoire_Case.stl": stand,
            "B11_V3_Yokoire_Port_FitTest.stl": port_fit_test(),
            "B11_V3_Yokoire_Mouth_FitTest.stl": Pos(0, 0, -Y0) * Rot(90, 0, 0) * mouth_fit_test(),   # 下の壁を下に
        }
        # 口を下にして寝かせる (ふちは最初の層で平らに刷れ、凹みの底は橋渡しで刷る。立てると細い先が下になり倒れやすい)
        cft = Rot(180, 0, 0) * cable_fit_test()
        parts["B11_V3_Yokoire_Cable_FitTest.stl"] = Pos(0, 0, -cft.bounding_box().min.Z) * cft
        # ハーフ版: A は下の辺を下に、B は分け目を下にして立てる
        a, b = halves(body)
        parts["B11_V3_Yokoire_Half_A.stl"] = Pos(0, 0, -Y0) * Rot(90, 0, 0) * a
        parts["B11_V3_Yokoire_Half_B.stl"] = Pos(0, 0, -HALF_Y) * Rot(90, 0, 0) * b
        for name, shape in parts.items():
            export_stl(shape, str(here / name))
            print(f"出力: {here / name}")
    if not args.no_show:
        from ocp_vscode import show
        show(body, keyboard_shape(), dongle_shape(),
             names=["Case", "B11 Pro (実物モデル)", "ドングル (実物モデル)"],
             colors=["#4fc3f7", "#404040", "#e53935"], alphas=[0.6, 0.8, 1.0])


if __name__ == "__main__":
    main()
