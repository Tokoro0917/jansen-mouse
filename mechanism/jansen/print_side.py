"""3D プリントの部品だけで組む片側（3 組 = 脚 6 本）+ モータの受け。モータを付けて速度を試すための試作。

print_only.py の 1 組を、クランク位相 0° / 120° / 240° で 3 つ重ね、フレーム板 4 枚でつなぐ。
- いちばん内側のクランクウェブはモータ軸用（φ3 D カットの穴）。モータの出力軸を直接差す
- 組と組の間は、外側のウェブに刷った六角軸を、間のフレーム板の軸受を通して次の組の内側ウェブの六角穴に差す
  （六角は 60° ごとに入るので、120° ずつずらして差す）
- フレーム板は 4 枚: 内側（モータの受けを差す穴 + 柱）、間 2 枚（下の組の固定ピン B・B' の穴 + 柱）、外側
- モータの受け（cradle）と蓋は、モータの寸法を変数にした OpenSCAD で描く（寸法は仮定。届いたら測って直す）

モータの出力軸は 8 mm と長く、そのまま内側のフレーム板に付けると、ウェブを突き抜けて層 1 に出て、
クランク中心の上を通るリンク j・k に当たる。受けの上の段（スペーサ）で、軸の先がウェブの上面に揃う位置に下げる。

    python -m jansen.cli printside -o ../cad/print_side_generated.scad
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from shapely.geometry import Point
from shapely.ops import unary_union

from .assembly import BuildParams, _module_poses, solve_layers
from .linkage import JansenLeg
from .print_only import (JOURNAL, POST_D, PRESS, TIE_HOLE, PrintPart, Solid, _owner_transform, _poly_scad, build,
                         joints)

THROWS = 3
# モータの寸法（仮定。N20 ウォームギヤ。届いたら測って cad/print_side_generated.scad の変数を直す）
MOTOR = {
    "MOTOR_X0": -34.0,   # 出力軸を原点とした、本体の後ろ端（前後方向）[mm]
    "MOTOR_X1": 7.0,     # 前端
    "MOTOR_H": 14.0,     # 高さ（出力軸を中心として上下に半分ずつ）
    "MOTOR_T": 12.0,     # ギヤボックスの、出力軸方向の厚み
    "SHAFT_LEN": 8.0,    # ギヤボックスの面からの出力軸の長さ
}
CRADLE_WALL = 1.6
CRADLE_CLEAR = 0.2
CRADLE_PEGS = [(-13.0, 5.5), (5.0, -5.5)]   # 受けを内側のフレーム板に差すピン（フレーム板の外形の内側）


@dataclass
class SidePart:
    name: str
    label: str
    count: int
    print_solids: list[Solid]             # 刷る形（1 個分、組の座標）
    print_origin: tuple[float, float, float]
    placed: list[Solid] = field(default_factory=list)   # 組み上がりでの立体（全部の個数分）


def _pitch(bp):
    return bp.plate + bp.washer


def module_pitch(leg, bp) -> float:
    """組と組のフレーム板の間隔（ウェブ 2 枚 + 脚の層 + ワッシャ N+3 枚 + フレーム板）。"""
    n = solve_layers(leg, bp).n_layers
    return (n + 3) * _pitch(bp)


def _frame_outline(leg, bp, pose):
    ox, oy = pose["O"]
    la, ll = leg.length("a"), leg.length("l")
    w = bp.link_width
    fpts = [(-la, -ll, w + 2), (la, -ll, w + 2), (0, 0, w + 4), (-la, bp.spacer_y, 7), (la, bp.spacer_y, 7)]
    return unary_union([Point(ox + x, oy + y).buffer(d / 2, 32) for x, y, d in fpts]).convex_hull


def build_side(leg: JansenLeg, bp: BuildParams, fdm_clear: float = 0.0, throws: int = THROWS) -> list[SidePart]:
    n = solve_layers(leg, bp).n_layers
    pitch = _pitch(bp)
    t = bp.plate
    P = module_pitch(leg, bp)
    pose = {k: tuple(v) for k, v in _module_poses(leg, 0.0).items()}
    ox, oy = pose["O"]
    la = leg.length("a")
    base, js = build(leg, bp, fdm_clear)
    motor, _ = build(leg, bp, fdm_clear, web0_hole="dcut")
    jd = {j.name: j for j in js}
    skip = {"frame_outer", "frame_inner", "hex_axle"}

    def shifted(solids, m):
        return [Solid(f"m{m}:{s.part}", s.shape, s.z0 + m * P, s.z1 + m * P, s.kind) for s in solids]

    parts: list[SidePart] = []
    for p in base:
        if p.name in skip:
            continue
        mods = list(range(throws))
        if p.name == "web_inner":
            mods = list(range(1, throws))
        placed = [s for m in mods for s in shifted(p.solids, m)]
        parts.append(SidePart(p.name, p.label, len(mods), p.solids, p.print_origin, placed))
    wm = next(p for p in motor if p.name == "web_inner")
    parts.append(SidePart("web_motor", "クランクウェブ（いちばん内側。クランクピン A つき、モータ軸の D カット穴）", 1,
                          wm.solids, wm.print_origin, shifted(wm.solids, 0)))

    # フレーム板 4 枚（組の座標で、内側 = 組 0 の層 -1、外側 = 組 throws-1 の層 N+2）
    outline = _frame_outline(leg, bp, pose)
    tie = [(ox + sx * la, oy + bp.spacer_y) for sx in (-1, 1)]
    b_holes = [Point(*pose[j]).buffer((jd[j].hole_d + fdm_clear) / 2, 32) for j in ("B", "B'")]
    journal = Point(ox, oy).buffer((JOURNAL + fdm_clear) / 2, 32)
    tie_holes = [Point(x, y).buffer((TIE_HOLE + fdm_clear) / 2, 32) for x, y in tie]
    gap = (n + 3) * pitch - t   # フレーム板の上面 → 次のフレーム板の下面

    def frame(name, z0, holes, posts):
        body = outline.difference(unary_union(holes))
        solids = [Solid(name, body, z0, z0 + t, "plate")]
        if posts:
            for x, y in tie:
                solids.append(Solid(name, Point(x, y).buffer(POST_D / 2, 32), z0 + t, z0 + t + gap, "post"))
                solids.append(Solid(name, Point(x, y).buffer((TIE_HOLE + PRESS) / 2, 32), z0 + t + gap,
                                    z0 + 2 * t + gap, "peg"))
        return solids

    z_in = -pitch
    peg_holes = [Point(ox + x, oy + y).buffer((TIE_HOLE + fdm_clear) / 2, 32) for x, y in CRADLE_PEGS]
    f0 = frame("frame_motor", z_in, [journal] + peg_holes, True)
    parts.append(SidePart("frame_motor", "フレーム板（いちばん内側。柱つき、モータの受けを差す穴）", 1, f0,
                          (ox, oy, z_in), f0))
    mids = []
    for k in range(1, throws):
        mids += frame("frame_mid", z_in + k * P, [journal] + b_holes + tie_holes, True)
    fm = frame("frame_mid", z_in, [journal] + b_holes + tie_holes, True)
    parts.append(SidePart("frame_mid", "フレーム板（組と組の間。下の組の固定ピンの穴 + 柱）", throws - 1, fm,
                          (ox, oy, z_in), mids))
    fo = frame("frame_outer", z_in + throws * P, [journal] + b_holes + tie_holes, False)
    parts.append(SidePart("frame_outer", "フレーム板（いちばん外側）", 1, fo, (ox, oy, z_in + throws * P), fo))
    return parts


def check_side_collisions(leg: JansenLeg, bp: BuildParams, samples: int = 36, min_area: float = 0.02,
                          throws: int = THROWS) -> list[str]:
    """片側を組んだ状態で、クランク 1 回転の各角度で立体どうしが重ならないか。組 m はクランク位相 360°·m/throws。"""
    parts = build_side(leg, bp, 0.0, throws)
    solids = [s for p in parts for s in p.placed]
    n = solve_layers(leg, bp).n_layers
    problems = []
    for k in range(samples):
        th = 2 * math.pi * k / samples
        tfs = [_owner_transform(leg, bp, th + 2 * math.pi * m / throws) for m in range(throws)]
        placed = []
        for s in solids:
            if ":" in s.part:
                m, owner = s.part.split(":", 1)
                g = tfs[int(m[1:])][owner](s.shape)
            else:
                g = s.shape
            placed.append((s, g))
        for i in range(len(placed)):
            si, gi = placed[i]
            for jj in range(i + 1, len(placed)):
                sj, gj = placed[jj]
                if si.part == sj.part:
                    continue
                # 同じ組の中の部品どうしは print_only.check_collisions で確認済みなので、組をまたぐ組と、フレーム板だけを見る
                mi = si.part.split(":")[0] if ":" in si.part else "f"
                mj = sj.part.split(":")[0] if ":" in sj.part else "f"
                if mi == mj and mi != "f":
                    continue
                if min(si.z1, sj.z1) - max(si.z0, sj.z0) <= 1e-6:
                    continue
                kinds = {si.kind, sj.kind}
                if "peg" in kinds and "plate" in kinds:   # 柱の先 → 上のフレーム板（圧入）
                    continue
                if not gi.intersects(gj):
                    continue
                a = gi.intersection(gj).area
                if a > min_area:
                    problems.append(f"{math.degrees(th):.0f}°: {si.part}({si.kind}) と {sj.part}({sj.kind}) が {a:.2f} mm²")
    del n
    return problems


def _cradle_scad(leg, bp, pose, z_frame_bottom) -> list[str]:
    """モータの受けと蓋（変数つきの OpenSCAD）。組の座標で、内側のフレーム板の下に付く。"""
    t, wsh = bp.plate, bp.washer
    ox, oy = pose["O"]
    lines = ["// ---- モータの受け（寸法は仮定。モータが届いたら測って直す）"]
    lines += [f"{k} = {v};" for k, v in MOTOR.items()]
    lines += [f"CR_WALL = {CRADLE_WALL}; CR_CLEAR = {CRADLE_CLEAR};",
              f"// 出力軸の先が、いちばん内側のウェブの上面に揃うように、ギヤボックスの面を下げる段（スペーサ）の厚さ",
              f"CR_SPACER = SHAFT_LEN - ({t} + {wsh} + {t}) - {wsh};",
              f"Z_FRAME = {z_frame_bottom:.3f};   // 内側のフレーム板の下面",
              f"O = [{ox:.3f}, {oy:.3f}];",
              "CR_X0 = MOTOR_X0 - CR_CLEAR - CR_WALL; CR_X1 = MOTOR_X1 + CR_CLEAR + CR_WALL;",
              "CR_Y = MOTOR_H / 2 + CR_CLEAR + CR_WALL;",
              "CR_DEPTH = CR_SPACER + MOTOR_T + CR_CLEAR;",
              "module cradle() {",
              "  translate([O[0], O[1], Z_FRAME - CR_DEPTH]) difference() {",
              "    union() {",
              "      translate([CR_X0, -CR_Y, 0]) cube([CR_X1 - CR_X0, 2 * CR_Y, CR_DEPTH]);",
              f"      for (p = {[list(p) for p in CRADLE_PEGS]}) translate([p[0], p[1], CR_DEPTH]) "
              f"cylinder(d = {TIE_HOLE + PRESS}, h = {t - 0.2:.2f}, $fn = 24);",
              "    }",
              "    // モータが入る空間（下から入れる）",
              "    translate([MOTOR_X0 - CR_CLEAR, -MOTOR_H / 2 - CR_CLEAR, -1]) "
              "cube([MOTOR_X1 - MOTOR_X0 + 2 * CR_CLEAR, MOTOR_H + 2 * CR_CLEAR, MOTOR_T + CR_CLEAR + 1]);",
              "    // 出力軸の穴（スペーサを貫く）",
              "    translate([0, 0, -1]) cylinder(d = 4.0, h = CR_DEPTH + 2, $fn = 32);",
              "    // エンコーダの線を出す切り欠き（後ろ）",
              "    translate([CR_X0 - 1, -4, -1]) cube([CR_WALL + 2, 8, MOTOR_T]);",
              "    // 蓋を差す穴",
              "    for (x = [CR_X0 + CR_WALL / 2, CR_X1 - CR_WALL / 2]) for (y = [-CR_Y + CR_WALL / 2, CR_Y - CR_WALL / 2])",
              "      translate([x, y, -1]) cylinder(d = 1.2, h = 5, $fn = 16);",
              "  }",
              "}",
              "module cradle_lid() {",
              "  translate([O[0], O[1], Z_FRAME - CR_DEPTH - CR_WALL]) union() {",
              "    translate([CR_X0, -CR_Y, 0]) cube([CR_X1 - CR_X0, 2 * CR_Y, CR_WALL]);",
              "    for (x = [CR_X0 + CR_WALL / 2, CR_X1 - CR_WALL / 2]) for (y = [-CR_Y + CR_WALL / 2, CR_Y - CR_WALL / 2])",
              "      translate([x, y, CR_WALL]) cylinder(d = 1.2 + 0.1, h = 2.5, $fn = 16);",
              "  }",
              "}",
              "// モータ（仮定の外形。組み上がりの図だけに描く）",
              "module motor_dummy() {",
              "  translate([O[0], O[1], Z_FRAME - CR_SPACER - MOTOR_T]) {",
              "    translate([MOTOR_X0, -MOTOR_H / 2, 0]) cube([MOTOR_X1 - MOTOR_X0, MOTOR_H, MOTOR_T]);",
              "    translate([0, 0, MOTOR_T]) cylinder(d = 3, h = SHAFT_LEN, $fn = 24);",
              "  }",
              "}"]
    return lines


def build_side_scad(leg: JansenLeg, bp: BuildParams, fdm_clear: float = 0.2, throws: int = THROWS) -> str:
    parts = build_side(leg, bp, fdm_clear, throws)
    pose = {k: tuple(v) for k, v in _module_poses(leg, 0.0).items()}
    t = bp.plate
    z_frame_bottom = -_pitch(bp)
    out = ["// 自動生成: python -m jansen.cli printside -o ../cad/print_side_generated.scad （手で編集しないこと。",
           "// ただしモータの寸法の変数は、届いたモータに合わせて直してよい）",
           f"// 3D プリントの部品だけで組む片側（{throws} 組 = 脚 {2 * throws} 本）+ モータの受け（jansen/print_side.py）。"
           f"穴は FDM 用に {fdm_clear} mm 大きくしてある。",
           "// PART = 部品名 で 1 つずつ（造形の向き）、\"assembled\" で組み上がり（クランク角 0）。",
           "PART = \"assembled\";"]
    out += _cradle_scad(leg, bp, pose, z_frame_bottom)
    for p in parts:
        out.append(f"module ps_{p.name}() {{")
        for sd in p.print_solids:
            out.append(f"  translate([0,0,{sd.z0:.3f}]) linear_extrude({sd.z1 - sd.z0:.3f}) {{ {' '.join(_poly_scad(sd.shape))} }}")
        out.append("}")
    for p in parts:
        x, y, z0 = p.print_origin
        out.append(f"if (PART == \"{p.name}\") translate([{-x:.3f},{-y:.3f},{-z0:.3f}]) ps_{p.name}();")
    out.append("if (PART == \"cradle\") translate([-O[0], -O[1], -(Z_FRAME - CR_DEPTH)]) cradle();")
    out.append("if (PART == \"cradle_lid\") translate([-O[0], -O[1], -(Z_FRAME - CR_DEPTH - CR_WALL)]) cradle_lid();")
    # 組み上がり: 組 m の部品は、クランク位相 120°·m の姿勢に置く
    out.append("if (PART == \"assembled\") {")
    for p in parts:
        groups: dict[str, list[Solid]] = {}
        for s in p.placed:
            groups.setdefault(s.part.split(":")[0] if ":" in s.part else "f", []).append(s)
        for key, sl in groups.items():
            if key == "f":
                for sd in sl:
                    out.append(f"  translate([0,0,{sd.z0:.3f}]) linear_extrude({sd.z1 - sd.z0:.3f}) "
                               f"{{ {' '.join(_poly_scad(sd.shape))} }}")
                continue
            m = int(key[1:])
            tf = _owner_transform(leg, bp, 2 * math.pi * m / throws)
            for sd in sl:
                owner = sd.part.split(":", 1)[1]
                g = tf[owner](sd.shape)
                out.append(f"  translate([0,0,{sd.z0:.3f}]) linear_extrude({sd.z1 - sd.z0:.3f}) {{ {' '.join(_poly_scad(g))} }}")
    out.append("  color(\"LightSteelBlue\") cradle(); color(\"LightSteelBlue\") cradle_lid(); color(\"Silver\") motor_dummy();")
    out.append("}")
    del t
    return "\n".join(out) + "\n"


def side_table(leg: JansenLeg, bp: BuildParams, throws: int = THROWS) -> list[str]:
    parts = build_side(leg, bp, 0.0, throws)
    lines = ["| ファイル | 部品 | 数 |", "|---|---|---|"]
    for p in parts:
        lines.append(f"| `ps_{p.name}.stl` | {p.label} | {p.count} |")
    lines += ["| `ps_cradle.stl` | モータの受け（スペーサつき。寸法は仮定） | 1 |",
              "| `ps_cradle_lid.stl` | モータの受けの蓋 | 1 |"]
    total = sum(p.count for p in parts) + 2
    lines += ["", f"合計 {total} 個。"]
    return lines


__all__ = ["build_side", "check_side_collisions", "build_side_scad", "side_table", "module_pitch", "joints"]
