# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["build123d", "ocp_vscode", "shapely"]
# ///
"""
Keychron B11 Pro の折りたたみケース V2「縦入れ」型 (build123d)。ふたのない袋 (スリーブ) に、上の短い辺から
キーボードをスポッと差し込む。USB-A の 2.4GHz レシーバー (ドングル) は、ケースの横の USB の口に差して留める。

実物の寸法・実物モデル・当たりの確認は b11_common.py (座標の決め方もそこ)。

■ 形
  - 折りたたんだキーボードは、左右の長い辺が同じ向きに反った帯の形。これを +Y の端 (上の短い辺) から -Y の向きに
    差し込むので、凹みは「キーボードが入口から奥まで通る道すじ全部」の形 (shapely で計算) になる:
      右の辺はキーボードの曲線に沿う。左の辺は、キーボードの左下の角が通るのでまっすぐ (X=0)。
      → 入口側の左に、最大で約 24mm のくさび形のすき間が残る。入れ終わったキーボードは、左下の角と右の曲線で
        挟まれるので、横にはガタつかない。
  - 右下 (キーボードが通らない所) は詰まっているので、そこに USB-A の口を掘る。ドングルは右の側面から差す。
  - 入口はキーボードの上の辺より MOUTH_EXTRA だけ先。その間の天井に、低い山 (RIB) があり、キーボードは
    押し込んで山を越える (抜け止め)。入口の真ん中の上下の面に、つまむための半円の切り欠き。
  - Z 0 がケースの下の面。キーボードは下の板の上 (Z = FLOOR) に置く。

■ 刷り方
  - 入口を上にして立てて刷る (STL はその向き)。高さ約 206mm。サポートなし。ブリム推奨。
    寝かせて刷ると天井 (幅 140mm) がブリッジになるので不可。
  - PLA / PETG、0.2mm 積層・壁 3 本以上・インフィル 15%。

実行:
  uv run b11pro_case_v2_tateire.py              ケースと実物モデルを OCP CAD Viewer に表示
  uv run b11pro_case_v2_tateire.py --export     STL を出す (ケース・USB の口の試し刷り)
  uv run --with matplotlib b11pro_case_v2_tateire.py --fit --no-show
                                                実物モデルを置いて当たりを調べる。FitCheck/v2_tateire.png に断面図
"""
import argparse
import sys
from pathlib import Path

from build123d import Axis, Plane, Polygon, Pos, Rot, export_stl, extrude, fillet, Cylinder, Align

import b11_common as bc
from b11_common import KB_X, KB_Y, KB_T, block, cyl_z

# ==========================================
# ケースの寸法
# ==========================================
C_XY = 0.8           # キーボードの輪郭と凹みの壁のすき間 (片側)
C_Z = 1.0            # キーボードの厚さの上のすき間
WALL = 2.4           # 左右と奥の壁の厚さ
FLOOR = 2.0          # 下の板の厚さ
CEIL = 2.0           # 上の板の厚さ
R_OUT = 6.0          # 外形の 4 隅の丸み
MOUTH_EXTRA = 8.5    # 入口をキーボードの上の辺よりどれだけ先にするか (山と入口の広げの段を離す)
LEAD = 0.8           # 入口を広げる量 (差し込みやすく)
LEAD_L = 3.0         # 入口を広げる長さ
GRIP_R = 17.0        # 入口のつまむ切り欠きの半径 (キーボードが約 8mm 見える)
GRIP_X = 83.0        # 切り欠きの中心の X (入口でのキーボードの真ん中あたり)
# 抜け止めの山 (天井の内側から下へ出る、X の向きの半円柱)
RIB_H = 1.3          # 天井から出る高さ。C_Z (1.0) を越えた分 (0.3) だけキーボードを押して越える
RIB_R = 1.5          # 山の丸みの半径
RIB_X0, RIB_X1 = 45.0, 115.0    # 山の範囲 (真ん中だけ。天井の入口の縁がしなって越えられるように)
RIB_GAP = 2.0        # キーボードの上の辺から山の手前までのすき間

# USB-A の口 (ドングル)
DG_PLUG_C = 0.05     # コネクタと口のすき間 (片側)。きつめにして摩擦で留める。試し刷りで決める
DG_C = 0.25          # 飛び出した部分と凹みのすき間 (片側)
DG_END_C = 0.3       # コネクタの先と口の奥のすき間
DG_Y = 10.0          # ドングルの幅の真ん中の Y (右下)
DG_GRIP_L = 4.5      # 飛び出した部分の上下をつまむ切り欠きの長さ (右の側面から)

CAV_H = KB_T + C_Z
H = FLOOR + CAV_H + CEIL                    # ケースの厚さ
X0, X1 = -C_XY - WALL, KB_X + C_XY + WALL   # 外形
Y0 = -C_XY - WALL
Y_MOUTH = KB_Y + C_XY + MOUTH_EXTRA         # 入口
Y_RIB = KB_Y + C_XY + RIB_GAP + RIB_R       # 山の中心
Z_CEIL = FLOOR + CAV_H                      # 天井の内の面
DG_Z = H / 2                                # ドングルの厚さの真ん中


# ==========================================
# 凹み (差し込む道すじ) の計算
# ==========================================
def _swept_outline(grow):
    """キーボードの輪郭を +Y へ引きずった形 (入口から奥まで通る道すじ全部) を grow だけ広げた輪郭の点"""
    from shapely.affinity import translate
    from shapely.geometry import Polygon as SPoly, box
    from shapely.geometry.polygon import orient
    from shapely.ops import unary_union

    k = SPoly(bc.KB_OUTLINE)
    L = KB_Y + 50.0
    pieces = [k, translate(k, 0, L)]
    cs = list(k.exterior.coords)
    for a, b in zip(cs, cs[1:]):
        q = SPoly([a, b, (b[0], b[1] + L), (a[0], a[1] + L)])
        if q.area > 1e-6:
            pieces.append(q.buffer(0))
    sw = unary_union(pieces).buffer(grow, quad_segs=8).intersection(box(-50, -50, KB_X + 50, Y_MOUTH + 10))
    sw = orient(sw.simplify(0.02), 1.0)   # 反時計回り (時計回りだと押し出しが下を向く)
    return list(sw.exterior.coords)[:-1]


def cavity(grow=C_XY, z0=FLOOR, z1=FLOOR + CAV_H):
    pts = _swept_outline(grow)
    return Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), amount=z1 - z0)


def cavity_left_gap_at(y):
    """入口側で、凹みの左の壁とキーボードの左の辺の間 (くさび形のすき間) の幅"""
    from shapely.geometry import LineString, Polygon as SPoly
    line = LineString([(-50, y), (KB_X + 50, y)])
    xl = SPoly(_swept_outline(C_XY)).intersection(line).bounds[0]
    kl = SPoly(bc.KB_OUTLINE).intersection(line).bounds[0]
    return kl - xl


# ==========================================
# 実物モデル
# ==========================================
def keyboard_shape(dy=0.0):
    """実物モデル: キーボード (奥まで入れた位置から +Y へ dy 戻した位置)"""
    return Pos(0, dy, 0) * bc.keyboard_shape(FLOOR)


def _dongle_place(dx=0.0):
    """ドングルの座標 → ケースの座標 (コネクタが -X、飛び出した部分の後ろの端が右の側面 - (DG_END_C) の所)。
    dx: 差し込む途中で +X へ dx 戻した位置"""
    return Pos(X1 - DG_END_C + dx, DG_Y, DG_Z) * Rot(0, 0, 90)


def dongle_shape(dx=0.0):
    return _dongle_place(dx) * bc.dongle_local()


# ==========================================
# 形の部品
# ==========================================
def dongle_port():
    """USB-A の口: コネクタの穴 (きつめ) + 飛び出した部分の凹み + つまむ切り欠き。右の側面 (X1) から掘る"""
    xb = X1 - DG_END_C                      # 飛び出した部分の後ろの端 (入れたとき)
    x_sh = xb - bc.DG_BODY_L                # 肩 (コネクタの付け根)
    x_tip = xb - bc.DG_LEN                  # コネクタの先
    c, pc = DG_C, DG_PLUG_C
    body = block(x_sh - c, DG_Y - bc.DG_BODY_W / 2 - c, X1 + 1, DG_Y + bc.DG_BODY_W / 2 + c,
                 DG_Z - bc.DG_BODY_T / 2 - c, DG_Z + bc.DG_BODY_T / 2 + c)
    plug = block(x_tip - DG_END_C, DG_Y - bc.DG_PLUG_W / 2 - pc, x_sh, DG_Y + bc.DG_PLUG_W / 2 + pc,
                 DG_Z - bc.DG_PLUG_T / 2 - pc, DG_Z + bc.DG_PLUG_T / 2 + pc)
    # 飛び出した部分を上下からつまむ切り欠き (上の面と下の面まで抜く)
    grip = block(X1 - DG_GRIP_L, DG_Y - bc.DG_BODY_W / 2 + 1.5, X1 + 1, DG_Y + bc.DG_BODY_W / 2 - 1.5, -1, H + 1)
    return body + plug + grip


def outer():
    b = block(X0, Y0, X1, Y_MOUTH, 0, H)
    return fillet(b.edges().filter_by(Axis.Z), radius=R_OUT)


def rib():
    """抜け止めの山: 天井の内の面から RIB_H 下へ出る、X の向きの円柱の一部"""
    cyl = Cylinder(RIB_R, RIB_X1 - RIB_X0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    c = Pos((RIB_X0 + RIB_X1) / 2, Y_RIB, Z_CEIL + RIB_R - RIB_H) * Rot(0, 90, 0) * cyl
    return c & block(RIB_X0 - 1, Y_RIB - RIB_R - 1, RIB_X1 + 1, Y_RIB + RIB_R + 1, Z_CEIL - RIB_H - 0.01, Z_CEIL + 0.5)


def case_body(with_rib=True):
    body = outer() - cavity()
    # 入口を広げる (段)
    body -= cavity(grow=C_XY + LEAD, z0=FLOOR - LEAD, z1=Z_CEIL + LEAD) & block(-50, Y_MOUTH - LEAD_L, KB_X + 50,
                                                                                 Y_MOUTH + 1, -1, H + 1)
    # つまむ切り欠き (入口の真ん中、上下の面)
    grip = cyl_z(GRIP_X, Y_MOUTH, -1, H + 1, GRIP_R)
    body -= grip
    body -= dongle_port()
    if with_rib:
        body += rib() - grip   # 切り欠きの所は天井がないので、山はその左右の 2 本になる
    return body


def port_fit_test():
    """USB の口の試し刷り: コネクタの穴のすき間を 0 / 0.05 / 0.1 / 0.15 にした 4 つの口。
    すき間 0 の口の上に印 1 つ、0.05 に 2 つ … (上の面の小さな丸い窪み)"""
    w = bc.DG_BODY_W + 6
    n = 4
    t = bc.DG_BODY_T + 4
    d = bc.DG_LEN + 3
    piece = block(0, 0, d, w * n, 0, t)
    for i, pc in enumerate([0.0, 0.05, 0.10, 0.15]):
        yc = w * i + w / 2
        xb = d - DG_END_C
        x_sh, x_tip = xb - bc.DG_BODY_L, xb - bc.DG_LEN
        piece -= block(x_sh - DG_C, yc - bc.DG_BODY_W / 2 - DG_C, d + 1, yc + bc.DG_BODY_W / 2 + DG_C,
                       t / 2 - bc.DG_BODY_T / 2 - DG_C, t / 2 + bc.DG_BODY_T / 2 + DG_C)
        piece -= block(x_tip - DG_END_C, yc - bc.DG_PLUG_W / 2 - pc, x_sh, yc + bc.DG_PLUG_W / 2 + pc,
                       t / 2 - bc.DG_PLUG_T / 2 - pc, t / 2 + bc.DG_PLUG_T / 2 + pc)
        for k in range(i + 1):
            piece -= cyl_z(2.5 + 2.5 * k, yc, t - 0.6, t + 1, 0.8)
    return piece


def fit(out_png):
    body = case_body()
    body_nr = case_body(with_rib=False)
    kb, dg = keyboard_shape(), dongle_shape()
    zc_kb = FLOOR + KB_T / 2
    plug = _dongle_place() * bc.dongle_plug_local()
    dbody = _dongle_place() * bc.dongle_body_local()
    gaps = [
        (f"キーボードの右・下 (Z={zc_kb:.1f} の断面)", bc.section_gap(kb, body, Plane.XY.offset(zc_kb)), None),
        ("キーボードの上 → 天井", Z_CEIL - kb.bounding_box().max.Z, None),
        ("キーボードの上の辺 → 山", Y_RIB - RIB_R - KB_Y, None),
        ("山がキーボードを押す量 (わざと。0.2〜0.5)", RIB_H - C_Z, 0.2),
        ("ドングルの飛び出した部分のまわり", dbody.distance_to(body), None),
        ("ドングルのコネクタのまわり (わざときつめ)", plug.distance_to(body), 0.0),
        ("ドングル ↔ キーボードの凹み", dg.distance_to(cavity()), 1.2),
        (f"入口側の左のくさび形のすき間 (Y={KB_Y - 15:.0f}、参考)", cavity_left_gap_at(KB_Y - 15), 0.0),
    ]
    # 差し込む途中: キーボードを +Y へ戻した位置で、山なしの本体と当たらないか (山はわざと当たる)
    paths = [(f"キーボード (+Y {t:.0f}mm 戻し)", keyboard_shape(t), "ケース (山なし)") for t in (3, 30, 80, 150, 210)]
    paths += [(f"ドングル (+X {t:.0f}mm 戻し)", dongle_shape(t), "ケース (山なし)") for t in (3, 10, 25)]
    sections = [
        (f"上から Z={zc_kb:.1f} (キーボードの真ん中)", Plane.XY.offset(zc_kb), lambda p: (p.X, p.Y), None),
        (f"上から Z={DG_Z:.1f} (ドングルの真ん中)", Plane.XY.offset(DG_Z), lambda p: (p.X, p.Y),
         (95, X1 + 3, Y0 - 3, 40)),
        (f"縦 X={RIB_X0 + 10:.0f} (入口と山を通る)", Plane.YZ.offset(RIB_X0 + 10),
         lambda p: (p.Y, p.Z), (KB_Y - 20, Y_MOUTH + 3, -1, H + 1)),
        (f"縦 Y={DG_Y:.0f} (ドングルを通る)", Plane.XZ.offset(-DG_Y), lambda p: (p.X, p.Z), (95, X1 + 3, -1, H + 1)),
    ]
    return bc.fit_check({"ケース": body, "ケース (山なし)": body_nr}, {"キーボード": kb, "ドングル": dg}, gaps,
                        extra_pairs=[("キーボード", "ドングル")], paths=paths, sections=sections, out_png=out_png)


def main():
    ap = argparse.ArgumentParser(description="Keychron B11 Pro の折りたたみケース V2 縦入れ")
    ap.add_argument("--export", action="store_true", help="STL を出す")
    ap.add_argument("--no-show", action="store_true", help="ビューアに表示しない")
    ap.add_argument("--fit", action="store_true", help="実物モデルを置いて当たりを調べる (FitCheck/v2_tateire.png も描く)")
    args = ap.parse_args()
    here = Path(__file__).resolve().parent
    if args.fit:
        (here / "FitCheck").mkdir(exist_ok=True)
        sys.exit(fit(str(here / "FitCheck" / "v2_tateire.png")))
    body = case_body()
    print(f"外形: {X1 - X0:.1f} x {Y_MOUTH - Y0:.1f} x {H:.1f} mm")
    if args.export:
        stand = Pos(0, 0, -Y0) * Rot(90, 0, 0) * body   # 入口を上にして立てる (+Y → +Z)
        parts = {"B11_V2_Tateire_Case.stl": stand, "B11_V2_Tateire_Port_FitTest.stl": port_fit_test()}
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
