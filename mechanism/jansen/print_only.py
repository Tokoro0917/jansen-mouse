"""3D プリントの部品だけで組める 1 組（前の脚 + 後ろの脚）。フィラメントも接着剤も使わない。

試作キット（print_kit.py）との違い:
- ピンも刷る。各関節のピンは、その関節でいちばん層の小さい部品（根元の部品）と一緒に上向きに刷る
  （根元の段 = 次の部品までの隙間を埋める太い軸、その先が細いピン）。どの部品も出っ張りは上面だけなので平らに刷れる
- ピンの先は、いちばん上の部品を通したあと、刷った「キャップ」を押し込んで抜け止めにする。
  先のすぐ外側を別の部品が通る関節（D・D'）は、上の部品にざぐりを付け、キャップをその中に沈める
- クランクピン A は、外側のクランクウェブの穴に圧入する（2 枚のウェブとピンが 1 つのクランクになる）
- フレーム板の柱の先は、外側のフレーム板の穴に圧入する

ピンの太さ・段の太さは、関節ごとに「その層を通る別の部品までの距離」（クランク 1 回転で最小）から決める。
組み上がりを、クランク 1 回転の各角度で、全部品の立体どうしが重ならないことを確かめる（check_collisions）。

    python -m jansen.cli printonly -o ../cad/print_only_generated.scad
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from shapely import affinity
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

from .assembly import BuildParams, _module_poses, _shape, module_parts, solve_layers
from .linkage import JansenLeg
from .parts_list import LINK_NAME, pin_specs

PLAY = 0.1            # 段・ボスの高さを隙間より低くする分（回るための遊び）
HOLE_CLEAR = 0.2      # ピン穴 = ピン径 + この値（設計値。FDM では SCAD 側で FDM_CLEAR を足す）
WALL = 0.8            # ボスの肉厚
MARGIN = 0.25         # 段・ピンの外周と、隣を通る部品との最小の隙間
PIN_MIN, PIN_MAX = 3.0, 3.5
CAP_H = 1.2           # キャップの高さ
CAP_WALL = 1.0        # キャップの肉厚
CB_DEPTH = 0.9        # ざぐりの深さ（面一のキャップ用）
CAP_FLUSH_H = 0.75    # ざぐりに沈めるキャップの高さ
PRESS = 0.1           # 圧入: 穴 = 軸 - この値
HEX_AF = 3.0          # 印刷する六角軸（ウェブの六角穴 3.15 に差す）
HEX_HOLE_AF = 3.15
JOURNAL = 3.8
TIE_HOLE = 2.2
POST_D = 4.0
MOTOR_SHAFT_D = 3.0      # モータの出力軸（N20 ウォーム: φ3 D カット）
MOTOR_SHAFT_FLAT = 2.5   # D カットの平面までの寸法


@dataclass
class Joint:
    name: str
    members: list[tuple[int, str]]    # (層, 部品名)。部品名: 脚の部品名 / "web0" / "web6" / "frame_outer"
    free: float                       # 根元〜先の層で、別の部品までの最小距離（ピンの中心から）[mm]
    pin_d: float
    shoulder_d: float
    hole_d: float
    tip: str                          # "cap" / "flush" / "press"
    above_free: float


@dataclass
class Solid:
    """立体 = 平面の形 × 高さの範囲。part は持ち主（クランク角で一緒に動く部品）。"""
    part: str
    shape: object
    z0: float
    z1: float
    kind: str = ""                    # 確認で、意図した圧入の組を除くための印


def _free_radius(leg, bp, joint, layers, samples=144) -> dict[int, float]:
    lay = solve_layers(leg, bp)
    n = lay.n_layers
    parts = module_parts()
    web_r = leg.length("m") + bp.link_width / 2 + 1.0
    out: dict[int, float] = {}
    for k in range(samples):
        pose = _module_poses(leg, 2 * math.pi * k / samples)
        c = Point(pose[joint])
        for name, js in parts.items():
            if joint in js:
                continue
            L = lay.layers[name]
            if L in layers:
                out[L] = min(out.get(L, 99.0), _shape(name, js, pose, leg, bp).distance(c))
        if joint != "A":
            d = max(0.0, c.distance(Point(pose["O"])) - web_r)
            for L in (0, n + 1):
                if L in layers:
                    out[L] = min(out.get(L, 99.0), d)
    return out


def joints(leg: JansenLeg, bp: BuildParams) -> list[Joint]:
    lay = solve_layers(leg, bp)
    n = lay.n_layers
    out = []
    for p in pin_specs(leg, bp):
        mem = []
        for l, nm in p.members:
            mem.append((l, f"web{l}" if nm == "ウェブ" else ("frame_outer" if nm == "フレーム板" else nm)))
        ls = [l for l, _ in mem]
        lo, hi = min(ls), max(ls)
        fr = _free_radius(leg, bp, p.joint, set(range(lo, hi + 2)))
        inside = min([fr.get(L, 99.0) for L in range(lo, hi + 1)] + [99.0])
        above = fr.get(hi + 1, 99.0)
        pin_d = max(PIN_MIN, min(PIN_MAX, 2 * (inside - MARGIN) - 0.6))
        hole_d = pin_d + HOLE_CLEAR
        shoulder_d = min(pin_d + 2.0, 2 * (inside - MARGIN))
        if p.joint == "A":
            tip = "press"
        elif above < (pin_d / 2 + CAP_WALL) + MARGIN:
            tip = "flush"
        else:
            tip = "cap"
        out.append(Joint(p.joint, mem, inside, pin_d, shoulder_d, hole_d, tip, above))
    return out


@dataclass
class PrintPart:
    name: str
    label: str
    solids: list[Solid] = field(default_factory=list)   # 組み上がりの位置（クランク角 0）
    print_origin: tuple[float, float, float] = (0.0, 0.0, 0.0)


def _outline(pts, d):
    return unary_union([Point(x, y).buffer(d / 2, 32) for x, y in pts]).convex_hull


def _hexagon(x, y, af):
    r = af / 2 / math.cos(math.radians(30))
    return Polygon([(x + r * math.cos(math.radians(60 * i)), y + r * math.sin(math.radians(60 * i))) for i in range(6)])


def build(leg: JansenLeg, bp: BuildParams, fdm_clear: float = 0.0,
          web0_hole: str = "hex") -> tuple[list[PrintPart], list[Joint]]:
    """fdm_clear: FDM の 3D プリンタで穴が小さめにできる分。すべての穴（回る穴・圧入の穴）の径に足す。"""
    lay = solve_layers(leg, bp)
    n = lay.n_layers
    t = bp.plate
    pitch = t + bp.washer
    w = bp.link_width
    pose = {k: tuple(v) for k, v in _module_poses(leg, 0.0).items()}
    js = joints(leg, bp)
    jd = {j.name: j for j in js}

    def z(layer):
        return layer * pitch

    # 部品ごとの板（外形 - 穴）
    plates: dict[str, tuple[Polygon, float]] = {}
    for name, jl in module_parts().items():
        plates[name] = (_outline([pose[j] for j in jl], w), z(lay.layers[name]))
    ox, oy = pose["O"]
    ax_, ay_ = pose["A"]
    web_shape = unary_union([Point(ox, oy).buffer((w + 2) / 2, 32), Point(ax_, ay_).buffer(w / 2, 32)]).convex_hull
    plates["web0"] = (web_shape, z(0))
    plates[f"web{n + 1}"] = (web_shape, z(n + 1))
    la, ll = leg.length("a"), leg.length("l")
    fpts = [(-la, -ll, w + 2), (la, -ll, w + 2), (0, 0, w + 4), (-la, bp.spacer_y, 7), (la, bp.spacer_y, 7)]
    frame_shape = unary_union([Point(ox + x, oy + y).buffer(d / 2, 32) for x, y, d in fpts]).convex_hull
    plates["frame_outer"] = (frame_shape, z(n + 2))
    plates["frame_inner"] = (frame_shape, z(-1))

    holes: dict[str, list] = {k: [] for k in plates}
    tops: dict[str, list[Solid]] = {k: [] for k in plates}     # 上面の出っ張り
    cuts: dict[str, list] = {k: [] for k in plates}            # 上面のざぐり（深さつき）
    caps: list[PrintPart] = []
    for j in js:
        x, y = pose[j.name]
        mem = j.members
        root = mem[0][1]
        top = mem[-1][1]
        # 根元の段（次の部品の下面まで）と、その先のピン
        z_root_top = z(mem[0][0]) + t
        z_next = z(mem[1][0])
        tops[root].append(Solid(root, Point(x, y).buffer(j.shoulder_d / 2, 32), z_root_top, z_next - PLAY, "shoulder"))
        z_top = z(mem[-1][0]) + t
        if j.tip == "cap":
            z_end = z_top + CAP_H
        elif j.tip == "flush":
            z_end = z_top - 0.1
        else:
            z_end = z_top
        tops[root].append(Solid(root, Point(x, y).buffer(j.pin_d / 2, 32), z_next - PLAY, z_end, f"pin:{j.name}"))
        # 根元以外の部品の穴と、下側の部品のボス（隙間が 0.3 mm、または周りに余裕がある所）
        for (la_, a), (lb, b) in zip(mem, mem[1:]):
            if a != root:
                gap_top = z(lb) - PLAY
                boss_d = j.hole_d + 2 * WALL
                if lb - la_ == 1 or boss_d / 2 + MARGIN <= j.free:
                    tops[a].append(Solid(a, Point(x, y).buffer(boss_d / 2, 32).difference(
                        Point(x, y).buffer(j.hole_d / 2, 32)), z(la_) + t, gap_top, "boss"))
        for l, part in mem[1:]:
            if j.tip == "press" and part == top:
                holes[part].append(Point(x, y).buffer((j.pin_d - PRESS + fdm_clear) / 2, 32))
            else:
                holes[part].append(Point(x, y).buffer((j.hole_d + fdm_clear) / 2, 32))
        cap_od = j.pin_d + 2 * CAP_WALL
        if j.tip == "flush":
            cuts[top].append((Point(x, y).buffer((cap_od + 0.4) / 2, 32), CB_DEPTH))
            zc = z_top - 0.1 - CAP_FLUSH_H
            caps.append(PrintPart(f"cap_{j.name.replace(chr(39), '_back')}", f"ざぐりに沈めるキャップ（{j.name}）", [
                Solid(root, Point(x, y).buffer(cap_od / 2, 32).difference(
                    Point(x, y).buffer((j.pin_d - PRESS + fdm_clear) / 2, 32)), zc, zc + CAP_FLUSH_H, f"cap:{j.name}")],
                (x, y, zc)))
        elif j.tip == "cap":
            caps.append(PrintPart(f"cap_{j.name.replace(chr(39), '_back')}", f"キャップ（{j.name}）", [
                Solid(root, Point(x, y).buffer(cap_od / 2, 32).difference(
                    Point(x, y).buffer((j.pin_d - PRESS + fdm_clear) / 2, 32)), z_top + 0.1, z_top + CAP_H, f"cap:{j.name}")],
                (x, y, z_top + 0.1)))
    # クランク軸・フレーム板
    if web0_hole == "dcut":   # モータの出力軸（φ3、D カットの平面まで 2.5 mm）を直接差す
        d = MOTOR_SHAFT_D + fdm_clear + 0.1
        flat = MOTOR_SHAFT_FLAT - MOTOR_SHAFT_D / 2 + (fdm_clear + 0.1) / 2
        holes["web0"].append(Point(ox, oy).buffer(d / 2, 32).intersection(
            Polygon([(ox - d, oy - d), (ox + flat, oy - d), (ox + flat, oy + d), (ox - d, oy + d)])))
    else:
        holes["web0"].append(_hexagon(ox, oy, HEX_HOLE_AF + fdm_clear))
    tops[f"web{n + 1}"].append(Solid(f"web{n + 1}", _hexagon(ox, oy, HEX_AF), z(n + 1) + t,
                                     z(n + 1) + t + bp.washer + t + bp.washer + t, "hexstub"))
    for fr in ("frame_outer", "frame_inner"):
        holes[fr].append(Point(ox, oy).buffer((JOURNAL + fdm_clear) / 2, 32))
    for sx in (-1, 1):
        px, py = ox + sx * la, oy + bp.spacer_y
        holes["frame_outer"].append(Point(px, py).buffer((TIE_HOLE + fdm_clear) / 2, 32))
        tops["frame_inner"].append(Solid("frame_inner", Point(px, py).buffer(POST_D / 2, 32), z(-1) + t, z(n + 2), "post"))
        tops["frame_inner"].append(Solid("frame_inner", Point(px, py).buffer((TIE_HOLE + PRESS) / 2, 32), z(n + 2),
                                         z(n + 2) + t, "peg"))

    parts: list[PrintPart] = []
    labels = {"web0": "クランクウェブ（内側。クランクピン A つき、六角穴）",
              f"web{n + 1}": "クランクウェブ（外側。六角軸つき、A を圧入）",
              "frame_outer": "フレーム板（外側）", "frame_inner": "フレーム板（内側。柱つき）"}
    for name, (shape, z0) in plates.items():
        body = shape.difference(unary_union(holes[name])) if holes[name] else shape
        solids = [Solid(name, body, z0, z0 + t, "plate")]
        for cshape, depth in cuts[name]:   # ざぐり: 上面から depth を除く
            solids = [Solid(name, body.difference(cshape), z0 + t - depth, z0 + t, "plate"),
                      Solid(name, body, z0, z0 + t - depth, "plate")]
        solids += tops[name]
        base = name.rstrip("'")
        if name in LINK_NAME or base in LINK_NAME:
            label = LINK_NAME[base] + ("（後ろの脚）" if name.endswith("'") else "（前の脚）")
        else:
            label = labels[name]
        pname = {"web0": "web_inner", f"web{n + 1}": "web_outer"}.get(name, name.replace("'", "_back"))
        if name in module_parts():
            pname = base + ("_back" if name.endswith("'") else "_front")
        parts.append(PrintPart(pname, label, solids, (shape.centroid.x, shape.centroid.y, z0)))
    # 内側の軸 + つまみ（内側のフレーム板の下から、軸受を通して内側ウェブの六角穴へ）
    knob = Solid("web0", Point(ox, oy).buffer(5.0, 32), z(-1) - bp.washer - t, z(-1) - bp.washer, "knob")
    shaft = Solid("web0", _hexagon(ox, oy, HEX_AF), z(-1) - bp.washer, z(0) + t, "hexaxle")
    parts.append(PrintPart("hex_axle", "六角軸 + つまみ（手で回す）", [knob, shaft], (ox, oy, knob.z0)))
    parts += caps
    return parts, js


def _owner_transform(leg, bp, theta):
    """部品名 → クランク角 theta での位置への変換（クランク角 0 の位置から）。"""
    p0 = _module_poses(leg, 0.0)
    p1 = _module_poses(leg, theta)
    lay = solve_layers(leg, bp)
    n = lay.n_layers
    out = {}

    def rigid(a, b):
        a0, b0, a1, b1 = p0[a], p0[b], p1[a], p1[b]
        ang = math.atan2(b1[1] - a1[1], b1[0] - a1[0]) - math.atan2(b0[1] - a0[1], b0[0] - a0[0])

        def f(g):
            g = affinity.rotate(g, ang, origin=(a0[0], a0[1]), use_radians=True)
            return affinity.translate(g, a1[0] - a0[0], a1[1] - a0[1])
        return f
    for name, jl in module_parts().items():
        out[name] = rigid(jl[0], jl[1])
    crank = rigid("O", "A")
    out["web0"] = crank
    out[f"web{n + 1}"] = crank
    out["frame_outer"] = out["frame_inner"] = (lambda g: g)
    return out


def check_collisions(leg: JansenLeg, bp: BuildParams, samples: int = 72, min_area: float = 0.02) -> list[str]:
    """クランク 1 回転の各角度で、持ち主の違う立体どうしが重ならないか（面積 min_area mm² 以上で重なりとする）。"""
    parts, js = build(leg, bp)
    solids = [s for p in parts for s in p.solids]
    problems = []
    for k in range(samples):
        th = 2 * math.pi * k / samples
        tf = _owner_transform(leg, bp, th)
        placed = [(s, tf[s.part](s.shape)) for s in solids]
        for i in range(len(placed)):
            si, gi = placed[i]
            for jj in range(i + 1, len(placed)):
                sj, gj = placed[jj]
                if si.part == sj.part:
                    continue
                if min(si.z1, sj.z1) - max(si.z0, sj.z0) <= 1e-6:
                    continue
                # 意図した圧入（クランクピン A ↔ 外側ウェブ、キャップ ↔ ピン、柱の先 ↔ 外側のフレーム板）は除く
                kinds = {si.kind, sj.kind}
                if any(kd.startswith("cap:") for kd in kinds) and any(kd.startswith("pin:") for kd in kinds):
                    continue
                if "peg" in kinds and "plate" in kinds and "frame_outer" in (si.part, sj.part):
                    continue
                if "pin:A" in kinds and "plate" in kinds and {si.part, sj.part} == {"web0", f"web{solve_layers(leg, bp).n_layers + 1}"}:
                    continue
                if not gi.intersects(gj):
                    continue
                a = gi.intersection(gj).area
                if a > min_area:
                    problems.append(f"{math.degrees(th):.0f}°: {si.part}({si.kind}) と {sj.part}({sj.kind}) が {a:.2f} mm² 重なる")
    return problems


def _poly_scad(g) -> list[str]:
    """shapely の (Multi)Polygon → OpenSCAD の polygon()。"""
    geoms = list(g.geoms) if hasattr(g, "geoms") else [g]
    out = []
    for pg in geoms:
        if pg.is_empty:
            continue
        pts, paths = [], []
        for ring in [pg.exterior, *pg.interiors]:
            cs = list(ring.coords)[:-1]
            paths.append(list(range(len(pts), len(pts) + len(cs))))
            pts += cs
        ps = ",".join(f"[{x:.3f},{y:.3f}]" for x, y in pts)
        out.append(f"polygon(points=[{ps}], paths={paths});")
    return out


def build_scad(leg: JansenLeg, bp: BuildParams, fdm_clear: float = 0.2) -> str:
    parts, js = build(leg, bp, fdm_clear)
    out = ["// 自動生成: python -m jansen.cli printonly -o ../cad/print_only_generated.scad （手で編集しないこと）",
           f"// 3D プリントの部品だけで組める 1 組（jansen/print_only.py）。穴は FDM 用に {fdm_clear} mm 大きくしてある。",
           "// PART = 部品名 で 1 つずつ（造形の向き）、\"assembled\" で組み上がり、\"all\" で全部を並べる。",
           "PART = \"all\";"]
    for p in parts:
        out.append(f"module po_{p.name}() {{")
        for sd in p.solids:
            body = " ".join(_poly_scad(sd.shape))
            out.append(f"  translate([0,0,{sd.z0:.3f}]) linear_extrude({sd.z1 - sd.z0:.3f}) {{ {body} }}")
        out.append("}")
    for p in parts:
        x, y, z0 = p.print_origin
        out.append(f"if (PART == \"{p.name}\") translate([{-x:.3f},{-y:.3f},{-z0:.3f}]) po_{p.name}();")
    out.append("if (PART == \"assembled\") {")
    for p in parts:
        out.append(f"  po_{p.name}();")
    out.append("}")
    out.append("if (PART == \"all\") {")
    for i, p in enumerate(parts):
        x, y, z0 = p.print_origin
        out.append(f"  translate([{(i % 6) * 48:.1f},{-(i // 6) * 45:.1f},0]) translate([{-x:.3f},{-y:.3f},{-z0:.3f}]) po_{p.name}();")
    out.append("}")
    return "\n".join(out) + "\n"


def part_table(leg: JansenLeg, bp: BuildParams) -> list[str]:
    parts, js = build(leg, bp)
    lines = ["| ファイル | 部品 |", "|---|---|"]
    for p in parts:
        lines.append(f"| `po_{p.name}.stl` | {p.label} |")
    lines += ["", "| 関節 | ピンの太さ | 根元の段の太さ | 根元の部品 | 先の止め方 | 別の部品までの距離 |", "|---|---|---|---|---|---|"]
    tip = {"cap": "キャップを押し込む", "flush": "ざぐりにキャップを沈める", "press": "外側のウェブに圧入"}
    for j in js:
        root = j.members[0][1]
        rname = LINK_NAME.get(root.rstrip("'"), {"web0": "内側のウェブ"}.get(root, root))
        rname += "'" if root.endswith("'") else ""
        lines.append(f"| {j.name} | φ{j.pin_d:.1f} | φ{j.shoulder_d:.1f} | {rname} | {tip[j.tip]} | {j.free:.2f} mm |")
    return lines
