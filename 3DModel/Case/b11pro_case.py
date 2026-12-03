# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["build123d", "ocp_vscode"]
# ///
"""
Keychron B11 Pro を折りたたんだまま入れるケース (build123d)。USB-A の 2.4GHz レシーバー (ドングル) も一緒に入る。素案 (V0.1)。

■ 形
  - 本体 (base): 長方形の箱。中に折りたたんだキーボードの形の凹み (ポケット) と、ドングルの形の凹みがある。
  - ふた (lid): 平らな板 + まわりのスカート。本体の壁の上の段 (段差 REB_H) に外からかぶせる (はめ合いで留める)。
  - 折りたたんだキーボードは長方形ではなく、左右の長い辺が同じ向きに反った帯の形。
    外接する長方形 (196.3 x 143) の左上と右下に三角のすき間ができるので、左上にドングルを入れる。
    右下には指を入れる窪み (キーボードを取り出す用) を置く。左上にも 1 つ。

■ 座標 (このファイルの寸法はすべてこの座標の mm)
  - キーボードの外接長方形: X 0〜KB_X (143)、Y 0〜KB_Y (196.3)。Z 0 がケースの底の外の面。
  - 向きは ActualPhotos/b11pro_folded_bottom_with_receiver.png と同じ (写真の上が +Y)。
    写真は「ロゴ (Keychron) の面が上」なので、ケースにもロゴの面を上にして入れる (裏返すと形が鏡写しになり入らない)。
  - KB_OUTLINE は写真から輪郭を取り、外接寸法 196.3 x 143 (公式値) に合わせて伸ばした値。誤差 ±1mm くらいはありうる。
    → 先に `--export` で出る B11_Outline_FitTest.stl (薄い枠) を刷って、キーボードを置いて確かめる。

■ 刷り方
  - 本体: 底を下に (サポートなし)。ふた: 天板を下に (サポートなし)。PLA / PETG、0.2mm 積層・壁 3 本以上・インフィル 15%。
  - 本体の外形は約 149 x 203 mm。ベッドが 205mm 以上いる。

実行:
  uv run b11pro_case.py              ケースとキーボード (表示用) を OCP CAD Viewer に表示
  uv run b11pro_case.py --export     STL を出す (本体・ふた・輪郭の試し刷り・ドングルの試し刷り)
  uv run --with matplotlib b11pro_case.py --fit --no-show
                                   実物モデル (キーボード・ドングル) を置いて当たりを調べる。FitCheck/fit_check.png に断面図
"""
import argparse
import sys
from pathlib import Path

from build123d import (Align, Axis, Box, Compound, Cylinder, ShapeList, Kind, Plane, Polygon, Pos, Rot, chamfer, export_stl, extrude,
                       fillet, offset)

# ==========================================
# キーボード (折りたたみ時) の寸法
# ==========================================
KB_X = 143.0         # 外接長方形の幅 (公式値)
KB_Y = 196.3         # 外接長方形の長さ (公式値)
KB_T = 13.0          # 折りたたみ時の厚さ (実測)

# 写真から取った輪郭 (外接長方形に合わせる前の値。下の _fit_outline で KB_X x KB_Y に伸ばす)
_OUTLINE_RAW = [
    (70.4, 194.5), (63.4, 194.4), (56.4, 194.2), (49.5, 194.0), (42.7, 193.7), (37.3, 193.3), (33.5, 192.9),
    (30.7, 191.2), (28.4, 188.4), (26.8, 185.6), (25.5, 182.8), (24.4, 179.5), (23.9, 176.1), (23.8, 172.7),
    (23.8, 169.3), (23.7, 166.0), (23.6, 162.6), (23.5, 159.2), (23.3, 155.9), (23.2, 152.5), (23.1, 149.1),
    (22.9, 145.8), (22.7, 142.4), (22.4, 139.0), (22.2, 135.6), (21.9, 132.3), (21.6, 128.9), (21.3, 125.5),
    (21.0, 122.2), (20.6, 118.8), (20.2, 115.4), (19.8, 112.1), (19.3, 108.7), (18.8, 105.3), (18.3, 101.9),
    (17.8, 98.6), (17.2, 95.2), (16.6, 91.8), (15.9, 88.5), (15.2, 85.1), (14.5, 81.7), (13.7, 78.4), (12.9, 75.0),
    (12.1, 71.6), (11.3, 68.2), (10.5, 64.9), (9.7, 61.5), (8.9, 58.1), (8.0, 54.8), (7.1, 51.4), (6.1, 48.0),
    (5.2, 44.7), (4.3, 41.3), (3.4, 37.9), (2.6, 34.5), (1.7, 31.2), (1.0, 27.8), (0.5, 24.4), (0.2, 21.1),
    (0.1, 17.7), (0.0, 14.3), (0.1, 11.0), (0.6, 7.6), (1.4, 4.2), (4.1, 2.7), (8.6, 2.3), (14.8, 2.0), (22.5, 1.8),
    (30.3, 1.7), (38.0, 1.6), (45.8, 1.6), (53.6, 1.7), (61.3, 1.8), (69.1, 2.0), (76.9, 2.3), (84.7, 2.7),
    (92.5, 3.2), (100.2, 3.7), (107.6, 4.2), (113.6, 4.8), (117.1, 5.3), (119.2, 7.6), (120.2, 11.0), (121.1, 14.3),
    (122.1, 17.7), (123.0, 21.1), (123.9, 24.4), (124.8, 27.8), (125.6, 31.2), (126.5, 34.5), (127.3, 37.9),
    (128.0, 41.3), (128.8, 44.7), (129.6, 48.0), (130.3, 51.4), (131.0, 54.8), (131.6, 58.1), (132.3, 61.5),
    (132.9, 64.9), (133.5, 68.2), (134.1, 71.6), (134.7, 75.0), (135.3, 78.4), (135.8, 81.7), (136.4, 85.1),
    (136.9, 88.5), (137.4, 91.8), (137.8, 95.2), (138.3, 98.6), (138.7, 101.9), (139.2, 105.3), (139.6, 108.7),
    (140.0, 112.1), (140.3, 115.4), (140.7, 118.8), (141.0, 122.2), (141.3, 125.5), (141.5, 128.9), (141.8, 132.3),
    (142.0, 135.6), (142.2, 139.0), (142.4, 142.4), (142.6, 145.8), (142.8, 149.1), (142.9, 152.5), (143.0, 155.9),
    (143.1, 159.2), (143.1, 162.6), (143.1, 166.0), (143.1, 169.3), (143.1, 172.7), (143.0, 176.1), (143.0, 179.5),
    (142.6, 182.8), (141.6, 186.2), (139.8, 189.0), (136.0, 191.2), (132.3, 191.8), (126.0, 192.4), (119.3, 192.9),
    (112.4, 193.3), (105.5, 193.7), (98.5, 194.0), (91.5, 194.2), (84.5, 194.4), (77.5, 194.5),
]


def _fit_outline(pts):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    return [((x - x0) * KB_X / (x1 - x0), (y - y0) * KB_Y / (y1 - y0)) for x, y in pts]


KB_OUTLINE = _fit_outline(_OUTLINE_RAW)

# ==========================================
# ドングル (USB-A の 2.4GHz レシーバー)
# ==========================================
DG_LEN = 18.5        # 全長 (実測)
DG_BODY_L = 6.46     # USB-A のコネクタから飛び出した部分の長さ (実測)
DG_BODY_T = 6.0      # 飛び出した部分の高さ (実測)
DG_BODY_W = 14.15    # 飛び出した部分の幅 (実測)
DG_PLUG_W = 12.0     # USB-A のコネクタの幅 (実測)
DG_PLUG_T = 4.5      # USB-A のコネクタの厚さ (実測)。飛び出した部分の厚さの真ん中に付いている (実測)
DG_PLUG_L = DG_LEN - DG_BODY_L
DG_C = 0.25          # ドングルの凹みのすき間 (片側)
DG_CX, DG_CY = 9.5, 166.0   # ドングルの凹みの中心 (左上のすき間。コネクタを +Y に向けて寝かせる)
DG_PICK_R = 4.5      # ドングルをつまみ出すための窪みの半径 (飛び出した部分の後ろの端)

# ==========================================
# ケースの寸法
# ==========================================
C_XY = 0.8           # キーボードの輪郭と凹みの壁のすき間 (片側)
C_Z = 1.0            # キーボードの厚さの上のすき間
WALL = 2.4           # 外の壁の厚さ
FLOOR = 1.6          # 底の厚さ
LID_T = 1.6          # ふたの天板の厚さ
R_OUT = 6.0          # 外形の 4 隅の丸み
REB_H = 4.0          # 本体の壁の上の段の高さ (ふたのスカートがかぶる)
SKIRT_T = 1.2        # ふたのスカートの厚さ
LID_C = 0.15         # スカートと段のすき間 (きつければ増やす、ゆるければ減らす)
CH_BOT = 0.6         # 底のまわりの面取り (1 層目のはみ出し対策)
CH_TOP = 1.0         # ふたの天面のまわりの面取り
FINGER_R = 10.0      # キーボードを取り出す指の窪みの半径
FINGERS = [(127.0, 18.0), (15.0, 112.0)]   # 指の窪みの中心 (キーボードの縁にかかる位置)
THUMB_R = 7.0        # ふたを開ける親指の切り欠きの半径 (本体の外の壁、スカートのすぐ下)
THUMB_D = 1.2        # 親指の切り欠きの深さ

CAV_H = KB_T + C_Z                         # 凹みの深さ
H_BASE = FLOOR + CAV_H                     # 本体の高さ
X0, X1 = -C_XY - WALL, KB_X + C_XY + WALL  # 外形
Y0, Y1 = -C_XY - WALL, KB_Y + C_XY + WALL


# ==========================================
# 形の部品
# ==========================================
def block(x0, y0, x1, y1, z0, z1):
    """(x0, y0, z0) から (x1, y1, z1) までの箱"""
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def cyl_z(x, y, z0, z1, r):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def rounded_rect(inset, z0, z1):
    """外形の長方形 (inset だけ内に寄せる)。縦の辺を丸める"""
    b = block(X0 + inset, Y0 + inset, X1 - inset, Y1 - inset, z0, z1)
    return fillet(b.edges().filter_by(Axis.Z), radius=max(R_OUT - inset, 0.5))


def kb_outline(grow=0.0):
    """キーボードの輪郭 (面)。grow だけ外へ広げる"""
    sk = Polygon(*KB_OUTLINE, align=None)
    return offset(sk, amount=grow, kind=Kind.ARC) if grow else sk


def kb_pocket(z0, z1, grow=C_XY):
    return Pos(0, 0, z0) * extrude(kb_outline(grow), amount=z1 - z0)


def keyboard_shape():
    """実物モデル: 折りたたんだキーボード (底に置いた位置)"""
    return kb_pocket(FLOOR, FLOOR + KB_T, grow=0.0)


def dongle_shape():
    """実物モデル: ドングル (凹みの底に置いた位置)。コネクタは飛び出した部分の厚さの真ん中 (実測)"""
    yb0 = DG_CY - DG_LEN / 2
    z0 = H_BASE - DG_BODY_T - DG_C
    body = block(DG_CX - DG_BODY_W / 2, yb0, DG_CX + DG_BODY_W / 2, yb0 + DG_BODY_L, z0, z0 + DG_BODY_T)
    zp0 = z0 + (DG_BODY_T - DG_PLUG_T) / 2
    plug = block(DG_CX - DG_PLUG_W / 2, yb0 + DG_BODY_L, DG_CX + DG_PLUG_W / 2, yb0 + DG_LEN, zp0, zp0 + DG_PLUG_T)
    return body + plug


def dongle_pocket(z_top):
    """ドングルを寝かせて入れる凹み (上の面 z_top から掘る)。コネクタを +Y に向ける"""
    c = DG_C
    yb0 = DG_CY - DG_LEN / 2
    body = block(DG_CX - DG_BODY_W / 2 - c, yb0 - c, DG_CX + DG_BODY_W / 2 + c, yb0 + DG_BODY_L + c,
                 z_top - DG_BODY_T - c, z_top + 1)
    # コネクタは飛び出した部分の厚さの真ん中に付いている (実測) ので、下へ (DG_BODY_T - DG_PLUG_T) / 2 浮かせる
    zp0 = z_top - DG_BODY_T - c + (DG_BODY_T - DG_PLUG_T) / 2
    plug = block(DG_CX - DG_PLUG_W / 2 - c, yb0 + DG_BODY_L - 0.1, DG_CX + DG_PLUG_W / 2 + c, yb0 + DG_LEN + c,
                 zp0, z_top + 1)
    pocket = body + plug
    # つまみ出すための窪み (飛び出した部分の後ろの端。爪を掛けて起こす)
    pocket += cyl_z(DG_CX, yb0 - c, z_top - DG_BODY_T + 1.0, z_top + 1, DG_PICK_R)
    return pocket


def thumb_notch(x, y):
    """左右の外の壁の、ふたのスカートのすぐ下に掘る親指の切り欠き (壁に浅い円盤を当てる。半分がスカートの下に出る)"""
    disc = Cylinder(THUMB_R, 2 * THUMB_D, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    return Pos(x, y, H_BASE - REB_H) * Rot(0, 90, 0) * disc


def case_base():
    """本体: 底 + 壁。上の段 REB_H だけ外の壁を薄くして、ふたのスカートを受ける"""
    base = rounded_rect(0, 0, H_BASE)
    base = chamfer(base.edges().filter_by(lambda e: abs(e.center().Z) < 0.01), length=CH_BOT)
    # 上の段 (外を SKIRT_T + LID_C 削る)
    step = SKIRT_T + LID_C
    base -= rounded_rect(-5, H_BASE - REB_H, H_BASE + 1) - rounded_rect(step, H_BASE - REB_H - 1, H_BASE + 2)
    base -= kb_pocket(FLOOR, H_BASE + 1)
    base -= dongle_pocket(H_BASE)
    for x, y in FINGERS:
        base -= cyl_z(x, y, FLOOR, H_BASE + 1, FINGER_R)
    # ふたを開ける親指の切り欠き (左右の壁の、中が厚い所)
    base -= thumb_notch(X1, 95.0)
    base -= thumb_notch(X0, 135.0)
    return base


def case_lid():
    """ふた (閉じた位置、本体の座標)。天板 + スカート"""
    z0 = H_BASE - REB_H
    lid = rounded_rect(0, z0, H_BASE + LID_T)
    lid = chamfer(lid.edges().filter_by(lambda e: abs(e.center().Z - (H_BASE + LID_T)) < 0.01), length=CH_TOP)
    lid -= rounded_rect(SKIRT_T, z0 - 1, H_BASE)
    return lid


def outline_fit_test():
    """輪郭の試し刷り: 厚さ 0.8 の板の上に、凹みの壁だけ (高さ 4) を立てた枠。キーボードを置いて当たりを見る"""
    t = 0.8
    frame = kb_pocket(0, t + 4.0, grow=C_XY + 1.6) - kb_pocket(t, t + 5.0)
    frame -= kb_pocket(-1, t + 1, grow=C_XY - 12.0)   # 真ん中を抜いて刷る量を減らす
    return frame


def dongle_fit_test():
    """ドングルの凹みの試し刷り (小さな箱)"""
    x0, x1 = DG_CX - DG_BODY_W / 2 - 6, DG_CX + DG_BODY_W / 2 + 6
    y0, y1 = DG_CY - DG_LEN / 2 - 3, DG_CY + DG_LEN / 2 + 3
    h = DG_BODY_T + 2.0
    return block(x0, y0, x1, y1, 0, h) - dongle_pocket(h)


# ==========================================
# 当たりの確認 (--fit)
# ==========================================
FIT_MIN_GAP = 0.15   # これより狭いすき間は「きつい」と出す


def _section_xy(shape, z):
    sec = shape.intersect(Plane.XY.offset(z))
    return Compound(list(sec)) if isinstance(sec, (list, ShapeList)) else sec


def fit_check(out_png=None):
    """ケース (本体・閉じたふた) に実物モデル (キーボード・ドングル) を置いて、食い込みとすき間を調べる。
    問題があれば 1 を返す。out_png を渡すと断面図を描く"""
    base, lid = case_base(), case_lid()
    kb, dg = keyboard_shape(), dongle_shape()
    case_parts = {"本体": base, "ふた": lid}
    things = {"キーボード": kb, "ドングル": dg}
    bad = 0
    print("■ 食い込み (体積 mm3。0 でないと入らない)")
    pairs = [(a, b) for a in things for b in case_parts] + [("キーボード", "ドングル"), ("本体", "ふた")]
    for a, b in pairs:
        sa = things.get(a) or case_parts.get(a)
        sb = things.get(b) or case_parts.get(b)
        v = (sa & sb).volume
        ok = v < 1e-3
        bad += not ok
        print(f"  {'OK ' if ok else 'NG '} {a} x {b}: {v:.3f}")
    print("■ すき間 (mm)")
    rows = []
    # 横: 物の高さの真ん中で切った断面どうしの距離
    for name, sh in things.items():
        bb = sh.bounding_box()
        zc = (bb.min.Z + bb.max.Z) / 2
        rows.append((f"{name} の横 (Z={zc:.1f} の断面)", _section_xy(sh, zc).distance_to(_section_xy(base, zc))))
        rows.append((f"{name} の上 → ふたの裏", (H_BASE) - bb.max.Z))
    rows.append(("ドングル ↔ キーボード", dg.distance_to(kb)))
    for label, g in rows:
        ok = g >= FIT_MIN_GAP - 1e-6
        bad += not ok
        print(f"  {'OK ' if ok else 'NG '} {label}: {g:.2f}")
    if out_png:
        _draw_sections(base, lid, kb, dg, out_png)
        print(f"断面図: {out_png}")
    print("当たりなし" if not bad else f"{bad} 件の問題あり")
    return 1 if bad else 0


def _draw_sections(base, lid, kb, dg, out_png):
    """断面図: 上から (ドングルの高さ・キーボードの真ん中の高さ) と、ドングルを通る縦の断面 (X と Y)"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def plot(ax, shape, plane, color, to2d, lw=1.0):
        try:
            sec = shape.intersect(plane)
        except Exception:
            return
        if sec is None:
            return
        edges = [e for f in sec for e in f.edges()] if isinstance(sec, (list, ShapeList)) else sec.edges()
        for e in edges:
            pts = [e.position_at(t / 40) for t in range(41)]
            ax.plot([to2d(p)[0] for p in pts], [to2d(p)[1] for p in pts], color=color, lw=lw)

    parts = [(base, "#1f77b4", "本体"), (lid, "#2ca02c", "ふた"), (kb, "#444444", "キーボード"), (dg, "#d62728", "ドングル")]
    ycut = DG_CY + DG_LEN / 2 - DG_PLUG_L / 2        # コネクタを通る
    views = [
        (f"上から Z={H_BASE - DG_BODY_T / 2:.1f} (ドングルの高さ)", Plane.XY.offset(H_BASE - DG_BODY_T / 2),
         lambda p: (p.X, p.Y), None),
        (f"上から Z={FLOOR + KB_T / 2:.1f} (キーボードの真ん中)", Plane.XY.offset(FLOOR + KB_T / 2),
         lambda p: (p.X, p.Y), None),
        (f"縦 Y={ycut:.1f} (ドングルのコネクタを通る、左の端)", Plane.XZ.offset(-ycut), lambda p: (p.X, p.Z),
         (X0 - 2, 40, -1, H_BASE + LID_T + 1)),
        (f"縦 X={DG_CX:.1f} (ドングルの真ん中を通る)", Plane.YZ.offset(DG_CX), lambda p: (p.Y, p.Z),
         (DG_CY - 20, Y1 + 2, -1, H_BASE + LID_T + 1)),
    ]
    plt.rcParams["font.family"] = ["Yu Gothic", "Meiryo", "MS Gothic", "sans-serif"]
    fig, axes = plt.subplots(2, 2, figsize=(16, 14))
    for ax, (title, plane, to2d, lim) in zip(axes.flat, views):
        for shape, color, _ in parts:
            plot(ax, shape, plane, color, to2d)
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.grid(True, lw=0.3)
        if lim:
            ax.set_xlim(lim[0], lim[1])
            ax.set_ylim(lim[2], lim[3])
    for _, color, name in parts:
        axes.flat[0].plot([], [], color=color, label=name)
    axes.flat[0].legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(out_png, dpi=80)


def main():
    ap = argparse.ArgumentParser(description="Keychron B11 Pro の折りたたみケース")
    ap.add_argument("--export", action="store_true", help="STL を出す")
    ap.add_argument("--no-show", action="store_true", help="ビューアに表示しない")
    ap.add_argument("--fit", action="store_true", help="実物モデルを置いて当たりを調べる (FitCheck/fit_check.png も描く)")
    args = ap.parse_args()
    if args.fit:
        out = Path(__file__).resolve().parent / "FitCheck"
        out.mkdir(exist_ok=True)
        sys.exit(fit_check(str(out / "fit_check.png")))
    base, lid = case_base(), case_lid()
    print(f"外形: {X1 - X0:.1f} x {Y1 - Y0:.1f} x {H_BASE + LID_T:.1f} mm (本体の高さ {H_BASE:.1f})")
    if args.export:
        here = Path(__file__).resolve().parent
        parts = {
            "B11_Case_Base.stl": base,
            "B11_Case_Lid.stl": Pos(0, 0, H_BASE + LID_T) * Rot(180, 0, 0) * lid,   # 天板を下にして刷る
            "B11_Outline_FitTest.stl": outline_fit_test(),
            "B11_Dongle_FitTest.stl": dongle_fit_test(),
        }
        for name, shape in parts.items():
            export_stl(shape, str(here / name))
            print(f"出力: {here / name}")
    if not args.no_show:
        from ocp_vscode import show
        show(base, Pos(0, 0, 25) * lid, keyboard_shape(), dongle_shape(),
             names=["Base", "Lid (浮かせて表示)", "B11 Pro (実物モデル)", "ドングル (実物モデル)"],
             colors=["#4fc3f7", "#81c784", "#404040", "#e53935"], alphas=[1.0, 0.6, 0.5, 1.0])


if __name__ == "__main__":
    main()
