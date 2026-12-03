# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["build123d", "ocp_vscode"]
# ///
"""
Keychron B11 Pro の折りたたみケース V1「お弁当箱」型 (build123d)。箱にキーボードを上から入れて、ふたをかぶせる。
USB-A の 2.4GHz レシーバー (ドングル) も箱の中に入る。

実物の寸法・実物モデル・当たりの確認は b11_common.py (座標の決め方もそこ)。

■ 形
  - 本体 (base): 長方形の箱。中に折りたたんだキーボードの形の凹み (ポケット) と、ドングルの形の凹みがある。
  - ふた (lid): 平らな板 + まわりのスカート。本体の壁の上の段 (段差 REB_H) に外からかぶせる (はめ合いで留める)。
  - 折りたたんだキーボードは長方形ではなく、左右の長い辺が同じ向きに反った帯の形。
    外接する長方形 (196.3 x 143) の左上と右下に三角のすき間ができるので、左上にドングルを入れる。
    右下には指を入れる窪み (キーボードを取り出す用) を置く。左上にも 1 つ。
  - Z 0 がケースの底の外の面。キーボードは底の板の上 (Z = FLOOR) に置く。

■ 刷り方
  - 本体: 底を下に (サポートなし)。ふた: 天板を下に (サポートなし)。PLA / PETG、0.2mm 積層・壁 3 本以上・インフィル 15%。
  - 本体の外形は約 149 x 203 mm。ベッドが 205mm 以上いる。

実行:
  uv run b11pro_case_v1_bento.py              ケースと実物モデルを OCP CAD Viewer に表示
  uv run b11pro_case_v1_bento.py --export     STL を出す (本体・ふた・輪郭の試し刷り・ドングルの試し刷り)
  uv run --with matplotlib b11pro_case_v1_bento.py --fit --no-show
                                              実物モデルを置いて当たりを調べる。FitCheck/v1_bento.png に断面図
"""
import argparse
import sys
from pathlib import Path

from build123d import Align, Axis, Cylinder, Plane, Pos, Rot, chamfer, export_stl, fillet

import b11_common as bc
from b11_common import KB_X, KB_Y, KB_T, block, cyl_z

# ==========================================
# ドングルの凹み
# ==========================================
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
def rounded_rect(inset, z0, z1):
    """外形の長方形 (inset だけ内に寄せる)。縦の辺を丸める"""
    b = block(X0 + inset, Y0 + inset, X1 - inset, Y1 - inset, z0, z1)
    return fillet(b.edges().filter_by(Axis.Z), radius=max(R_OUT - inset, 0.5))


def keyboard_shape():
    """実物モデル: キーボード (底の板の上に置いた位置)"""
    return bc.keyboard_shape(FLOOR)


def dongle_shape():
    """実物モデル: ドングル (凹みの底に置いた位置。コネクタが +Y)"""
    return Pos(DG_CX, DG_CY - bc.DG_LEN / 2, H_BASE - DG_C - bc.DG_BODY_T / 2) * bc.dongle_local()


def dongle_pocket(z_top):
    """ドングルを寝かせて入れる凹み (上の面 z_top から掘る)。コネクタを +Y に向ける"""
    c = DG_C
    yb0 = DG_CY - bc.DG_LEN / 2
    body = block(DG_CX - bc.DG_BODY_W / 2 - c, yb0 - c, DG_CX + bc.DG_BODY_W / 2 + c, yb0 + bc.DG_BODY_L + c,
                 z_top - bc.DG_BODY_T - c, z_top + 1)
    # コネクタは飛び出した部分の厚さの真ん中に付いている (実測) ので、下へ (DG_BODY_T - DG_PLUG_T) / 2 浮かせる
    zp0 = z_top - bc.DG_BODY_T - c + (bc.DG_BODY_T - bc.DG_PLUG_T) / 2
    plug = block(DG_CX - bc.DG_PLUG_W / 2 - c, yb0 + bc.DG_BODY_L - 0.1, DG_CX + bc.DG_PLUG_W / 2 + c,
                 yb0 + bc.DG_LEN + c, zp0, z_top + 1)
    pocket = body + plug
    # つまみ出すための窪み (飛び出した部分の後ろの端。爪を掛けて起こす)
    pocket += cyl_z(DG_CX, yb0 - c, z_top - bc.DG_BODY_T + 1.0, z_top + 1, DG_PICK_R)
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
    base -= bc.kb_prism(FLOOR, H_BASE + 1, grow=C_XY)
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
    frame = bc.kb_prism(0, t + 4.0, grow=C_XY + 1.6) - bc.kb_prism(t, t + 5.0, grow=C_XY)
    frame -= bc.kb_prism(-1, t + 1, grow=C_XY - 12.0)   # 真ん中を抜いて刷る量を減らす
    return frame


def dongle_fit_test():
    """ドングルの凹みの試し刷り (小さな箱)"""
    x0, x1 = DG_CX - bc.DG_BODY_W / 2 - 6, DG_CX + bc.DG_BODY_W / 2 + 6
    y0, y1 = DG_CY - bc.DG_LEN / 2 - 3, DG_CY + bc.DG_LEN / 2 + 3
    h = bc.DG_BODY_T + 2.0
    return block(x0, y0, x1, y1, 0, h) - dongle_pocket(h)


def fit(out_png):
    base, lid = case_base(), case_lid()
    kb, dg = keyboard_shape(), dongle_shape()
    zc_kb, zc_dg = FLOOR + KB_T / 2, H_BASE - DG_C - bc.DG_BODY_T / 2
    gaps = [
        (f"キーボードの横 (Z={zc_kb:.1f} の断面)", bc.section_gap(kb, base, Plane.XY.offset(zc_kb)), None),
        ("キーボードの上 → ふたの裏", H_BASE - kb.bounding_box().max.Z, None),
        (f"ドングルの横 (Z={zc_dg:.1f} の断面)", bc.section_gap(dg, base, Plane.XY.offset(zc_dg)), None),
        ("ドングルの上 → ふたの裏", H_BASE - dg.bounding_box().max.Z, None),
        ("ドングル ↔ キーボード", dg.distance_to(kb), None),
    ]
    ycut = DG_CY + bc.DG_LEN / 2 - bc.DG_PLUG_L / 2
    sections = [
        (f"上から Z={zc_dg:.1f} (ドングルの高さ)", Plane.XY.offset(zc_dg), lambda p: (p.X, p.Y), None),
        (f"上から Z={zc_kb:.1f} (キーボードの真ん中)", Plane.XY.offset(zc_kb), lambda p: (p.X, p.Y), None),
        (f"縦 Y={ycut:.1f} (ドングルのコネクタを通る、左の端)", Plane.XZ.offset(-ycut), lambda p: (p.X, p.Z),
         (X0 - 2, 40, -1, H_BASE + LID_T + 1)),
        (f"縦 X={DG_CX:.1f} (ドングルの真ん中を通る)", Plane.YZ.offset(DG_CX), lambda p: (p.Y, p.Z),
         (DG_CY - 20, Y1 + 2, -1, H_BASE + LID_T + 1)),
    ]
    return bc.fit_check({"本体": base, "ふた": lid}, {"キーボード": kb, "ドングル": dg}, gaps,
                        extra_pairs=[("キーボード", "ドングル"), ("本体", "ふた")], sections=sections, out_png=out_png)


def main():
    ap = argparse.ArgumentParser(description="Keychron B11 Pro の折りたたみケース V1 お弁当箱")
    ap.add_argument("--export", action="store_true", help="STL を出す")
    ap.add_argument("--no-show", action="store_true", help="ビューアに表示しない")
    ap.add_argument("--fit", action="store_true", help="実物モデルを置いて当たりを調べる (FitCheck/v1_bento.png も描く)")
    args = ap.parse_args()
    here = Path(__file__).resolve().parent
    if args.fit:
        (here / "FitCheck").mkdir(exist_ok=True)
        sys.exit(fit(str(here / "FitCheck" / "v1_bento.png")))
    base, lid = case_base(), case_lid()
    print(f"外形: {X1 - X0:.1f} x {Y1 - Y0:.1f} x {H_BASE + LID_T:.1f} mm (本体の高さ {H_BASE:.1f})")
    if args.export:
        parts = {
            "B11_V1_Bento_Case_Base.stl": base,
            "B11_V1_Bento_Case_Lid.stl": Pos(0, 0, H_BASE + LID_T) * Rot(180, 0, 0) * lid,   # 天板を下にして刷る
            "B11_V1_Bento_Outline_FitTest.stl": outline_fit_test(),
            "B11_V1_Bento_Dongle_FitTest.stl": dongle_fit_test(),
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
