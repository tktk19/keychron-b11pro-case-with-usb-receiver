"""
Keychron B11 Pro のケース (V1・V2 …) で共通に使う部品: 実物の寸法・実物モデル・形の部品・当たりの確認。

ケースのスクリプト (b11pro_case_v*.py) から
    import b11_common as bc
で読む。このファイルだけでは動かさない。

■ 座標 (どのバージョンも同じ)
  - キーボードの外接長方形: X 0〜KB_X (143)、Y 0〜KB_Y (196.3)。
  - 向きは ActualPhotos/b11pro_folded_bottom_with_receiver.png と同じ (写真の上が +Y)。ロゴの面を上にして置く。
  - Z はバージョンごとに決める (keyboard_shape(z0) の z0 にキーボードの下の面の高さを渡す)。

■ 実物モデル
  実物の形そのもの (すき間を足さない)。すき間はケースの側で取る。実物と違えば当たりの確認は意味がないので、
  実測の値がわかったらまずここを直す。
"""
from build123d import Align, Box, Compound, Cylinder, Polygon, Pos, ShapeList, extrude, offset, Kind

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


# ==========================================
# 形の部品
# ==========================================
def block(x0, y0, x1, y1, z0, z1):
    """(x0, y0, z0) から (x1, y1, z1) までの箱"""
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN))


def cyl_z(x, y, z0, z1, r):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def kb_outline(grow=0.0):
    """キーボードの輪郭 (面)。grow だけ外へ広げる"""
    sk = Polygon(*KB_OUTLINE, align=None)
    return offset(sk, amount=grow, kind=Kind.ARC) if grow else sk


def kb_prism(z0, z1, grow=0.0):
    """キーボードの輪郭を z0〜z1 に押し出した形 (grow だけ外へ広げる)"""
    return Pos(0, 0, z0) * extrude(kb_outline(grow), amount=z1 - z0)


# ==========================================
# 実物モデル
# ==========================================
def keyboard_shape(z0):
    """実物モデル: 折りたたんだキーボード。下の面を z0 に置く"""
    return kb_prism(z0, z0 + KB_T)


def dongle_body_local():
    """実物モデル: ドングルの飛び出した部分 (dongle_local と同じ座標)"""
    return block(-DG_BODY_W / 2, 0, DG_BODY_W / 2, DG_BODY_L, -DG_BODY_T / 2, DG_BODY_T / 2)


def dongle_plug_local():
    """実物モデル: ドングルの USB-A のコネクタ (dongle_local と同じ座標)"""
    return block(-DG_PLUG_W / 2, DG_BODY_L, DG_PLUG_W / 2, DG_LEN, -DG_PLUG_T / 2, DG_PLUG_T / 2)


def dongle_local():
    """実物モデル: ドングル (自分の座標)。コネクタの向きが +Y、飛び出した部分の後ろの端が Y=0、
    幅の真ん中が X=0、厚さの真ん中が Z=0。コネクタは飛び出した部分の厚さの真ん中に付いている (実測)"""
    return dongle_body_local() + dongle_plug_local()


# ==========================================
# 当たりの確認
# ==========================================
FIT_MIN_GAP = 0.15   # これより狭いすき間は「きつい」と出す


def _as_shape(sec):
    return Compound(list(sec)) if isinstance(sec, (list, ShapeList)) else sec


def section_gap(thing, case, plane):
    """thing と case を plane で切った断面どうしの距離 (横のすき間)"""
    return _as_shape(thing.intersect(plane)).distance_to(_as_shape(case.intersect(plane)))


def fit_check(case_parts, things, gaps, extra_pairs=(), paths=(), sections=(), out_png=None, min_gap=FIT_MIN_GAP,
              others=None):
    """当たりを調べて表示する。問題があれば 1 を返す。
    case_parts / things: {名前: 形}。ケースの部品と実物モデル。things x case_parts の食い込みを全部見る。
    gaps: [(名前, すき間 mm, 下限 or None)]。下限 None は min_gap。
    extra_pairs: [(名前 a, 名前 b)]。ほかに食い込みを見る組 (物どうし・部品どうし)。
    paths: [(名前, 形, ケースの部品の名前)]。入れる途中の物の形 (入れる道すじで当たらないか)。
    sections: [(題, Plane, 3D→2D の関数, (x0, x1, y0, y1) or None)]。out_png に断面図を描く。
    others: {名前: 形}。extra_pairs で使う・断面図に描くほかの形 (わざと当てる所のあるケースなど)。"""
    others = others or {}
    allp = {**case_parts, **others, **things}
    bad = 0
    print("■ 食い込み (体積 mm3。0 でないと入らない)")
    pairs = [(a, b) for a in things for b in case_parts] + list(extra_pairs)
    for a, b in pairs:
        v = (allp[a] & allp[b]).volume
        ok = v < 1e-3
        bad += not ok
        print(f"  {'OK ' if ok else 'NG '} {a} x {b}: {v:.3f}")
    if paths:
        print("■ 入れる途中 (体積 mm3)")
        for label, shape, part in paths:
            v = (shape & case_parts[part]).volume
            ok = v < 1e-3
            bad += not ok
            print(f"  {'OK ' if ok else 'NG '} {label} x {part}: {v:.3f}")
    print("■ すき間 (mm)")
    for label, g, lo in gaps:
        lo = min_gap if lo is None else lo
        ok = g >= lo - 1e-6
        bad += not ok
        print(f"  {'OK ' if ok else 'NG '} {label}: {g:.2f}")
    if out_png and sections:
        _draw_sections({**case_parts, **others}, things, sections, out_png)
        print(f"断面図: {out_png}")
    print("当たりなし" if not bad else f"{bad} 件の問題あり")
    return 1 if bad else 0


_COLORS = ["#1f77b4", "#2ca02c", "#9467bd", "#444444", "#d62728", "#ff7f0e"]


def _draw_sections(case_parts, things, sections, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parts = list(case_parts.items()) + list(things.items())
    n = len(sections)
    cols = 2
    rows = (n + 1) // 2
    plt.rcParams["font.family"] = ["Yu Gothic", "Meiryo", "MS Gothic", "sans-serif"]
    fig, axes = plt.subplots(rows, cols, figsize=(16, 7 * rows))
    axes = list(axes.flat) if hasattr(axes, "flat") else [axes]
    for ax, (title, plane, to2d, lim) in zip(axes, sections):
        for i, (_, shape) in enumerate(parts):
            try:
                sec = shape.intersect(plane)
            except Exception:
                continue
            if sec is None:
                continue
            edges = [e for f in sec for e in f.edges()] if isinstance(sec, (list, ShapeList)) else sec.edges()
            for e in edges:
                pts = [to2d(e.position_at(t / 40)) for t in range(41)]
                ax.plot([p[0] for p in pts], [p[1] for p in pts], color=_COLORS[i % len(_COLORS)], lw=1.0)
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.grid(True, lw=0.3)
        if lim:
            ax.set_xlim(lim[0], lim[1])
            ax.set_ylim(lim[2], lim[3])
    for i, (name, _) in enumerate(parts):
        axes[0].plot([], [], color=_COLORS[i % len(_COLORS)], label=name)
    axes[0].legend(loc="upper right")
    for ax in axes[n:]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(out_png, dpi=80)
