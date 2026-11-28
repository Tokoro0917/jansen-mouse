"""機体（脚以外）の配置と検証: 部品の干渉、壁センサの見通し、旋回半径、重量・重心。

座標系（機体）: x = 前方、y = 左、z = 上（床が 0）。クランク軸は x = 0, z = クランク高さ。
脚モジュールは左右の |y| = CENTER_WIDTH/2 より外側にあり、クランク 1 回転で掃引する範囲は
xz 平面の多角形 × モジュールの y 範囲で表す。部品は直方体で表す。

脚が占めない場所は「中央の溝（|y| < CENTER_WIDTH/2）」「最も外側のフレーム板の外」「脚より上」だけで、
部品と壁センサはそこに置く必要がある。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from shapely.geometry import LineString, MultiPoint, Point, box
from shapely.ops import unary_union

from .assembly import BuildParams, _module_poses, _shape, layer_offset, module_parts, solve_layers
from .linkage import JansenLeg, gait_metrics

WALL_HALF_GAP = 84.0     # 区画中心から壁面まで（180/2 - 6）[mm]
WALL_HEIGHT = 50.0       # 迷路の壁の高さ [mm]
FR4_DENSITY = 1.85e-3    # [g/mm^3]
BEAM_HALF_ANGLE = 10.0   # 壁センサの光の広がり（円すいの半角）[deg]。KOGUMA Mk4 と同じく円すいで遮りを調べる

# 壁センサのホルダ（KOGUMA Mk4 / ToraNeko.Mk3 と同じ形。黒い樹脂で発光の光が受光に直接入らないようにする）
# 基板の裏（下）にさかさまに付け、発光 OPV332 を基板から遠い穴、受光 SFH 229 FA を近い穴に入れる。
# 基板は脚の上（高さ 64 mm 前後）にあり、壁（高さ 50 mm）より下に光を出すため、ホルダを縦に長くして下げる。
HOLDER_W, HOLDER_D = 6.0, 4.04                   # 幅（光と直角）、奥行き（光の向き）[mm]
HOLE_PITCH = 4.4                                 # 発光と受光の穴の間隔 [mm]（Mk4 のホルダと同じ）
HOLDER_BOTTOM_WALL = 2.3                         # 発光の穴の下の肉厚 [mm]
BEAM_Z = 42.0                                    # 光の高さ（発光と受光の中間）[mm]。壁の上端 50 mm より 8 mm 下
STEEL_DENSITY = 7.85e-3
MOTOR_MASS_G = 15.0   # N20 ウォームギヤ 6 V 59:1（42:1 の品と同じ約 15 g と仮定）
# モータの出力軸（φ3 D カット）。ギヤボックスの面は内側のフレーム板から MOTOR_FACE_GAP 離れ、軸はフレーム板の軸受穴・
# ワッシャを通って、最も内側のクランクウェブ（web_motor()）の D カット穴に入る。ウェブの外側の面のすぐ外は脚の層 1 で、
# リンク j, k が回転中にクランク中心 O の上を通るので、軸の先端がウェブから出てはいけない（motor_shaft_problems）。
# 買ったままの軸（約 8 mm）ではウェブから 4.2 mm 出る。モータを中央に寄せると左右のギヤボックス（12 mm ずつ）が
# 重なり（両方の軸がクランク軸と同軸なので、前後・上下にずらしても逃げられない）、溝を広げるなら 26 → 35 mm（機体が 9 mm 太る）。
# そこで軸を motor_shaft_length()（3.5 mm）に切る。
MOTOR_GEARBOX_T = 12.0     # ギヤボックスの出力軸方向の厚み [mm]（仮定。購入前に確かめる）
MOTOR_FACE_GAP = 0.5       # ギヤボックスの面と内側のフレーム板の内側の面の隙間 [mm]
MOTOR_SHAFT_STOCK = 8.0    # 買ったままの出力軸の長さ（ギヤボックスの面から）[mm]（仮定。購入前に確かめる）
SHAFT_TIP_MARGIN = 0.3     # 軸の先端を、内側のウェブの外側の面（脚の層 1 の側）からこれだけ引っ込める [mm]
SHAFT_MIN_ENGAGE = 1.0     # 軸がウェブの D カット穴にかかる長さの最小 [mm]


@dataclass
class Component:
    """直方体の部品。mount はその部品が取り付く相手（干渉判定から除く）。"""

    name: str
    x: tuple[float, float]
    y: tuple[float, float]
    z: tuple[float, float]
    mass_g: float
    color: str = "SlateGray"
    note: str = ""

    def center(self):
        return tuple(sum(r) / 2 for r in (self.x, self.y, self.z))


@dataclass
class Sensor:
    name: str
    origin: tuple[float, float, float]   # 発光・受光部の位置
    direction_deg: float                 # xy 平面での向き（前 = 0, 左 = +90）
    board: str                           # 取り付く基板（見通し判定から除く）


@dataclass
class Shaft:
    """モータの出力軸。ギヤボックスの面 face_y から side（+1 = 左 / -1 = 右）の向きに length だけ出る。"""

    name: str
    face_y: float
    side: int
    length: float

    @property
    def tip_y(self) -> float:
        return self.face_y + self.side * self.length


@dataclass
class Obstacle:
    """y 範囲 [y0, y1] に、xz 平面の多角形 poly で表される脚・フレームの占有域。"""

    name: str
    y0: float
    y1: float
    poly: object


@dataclass
class BodyDesign:
    scale: float
    throws: int
    center_width: float
    build: BuildParams
    components: list[Component] = field(default_factory=list)
    sensors: list[Sensor] = field(default_factory=list)
    shafts: list[Shaft] = field(default_factory=list)


# ---------------------------------------------------------------- 脚・フレームの占有域
def leg_obstacles(scale: float, throws: int, center_width: float, bp: BuildParams) -> tuple[list[Obstacle], float]:
    leg = JansenLeg(scale=scale)
    h = -gait_metrics(leg).ground_y
    layout = solve_layers(leg, bp)
    parts = module_parts()
    sweep = unary_union([
        _shape(n, js, _module_poses(leg, 2 * math.pi * s / bp.samples), leg, bp)
        for s in range(bp.samples) for n, js in parts.items()])
    web = Point(0, 0).buffer(leg.length("m") + bp.link_width / 2 + 1.0)
    module_xy = unary_union([sweep, web])
    r = bp.link_width / 2
    la, ll = leg.length("a"), leg.length("l")
    frame = MultiPoint([(-la, -ll), (la, -ll), (0, 0), (-la, bp.spacer_y), (la, bp.spacer_y)]).convex_hull.buffer(r + 1)

    def to_xz(poly):  # 脚座標 (x, y_rel) -> 機体 (x, z)
        from shapely import affinity
        return affinity.translate(poly, 0, h)

    obs = []
    # 脚の範囲 = 内側のウェブの下面 〜 外側のウェブの上面（両側のフレーム板との間にワッシャ 1 枚ずつ）
    legs_lo = layer_offset(0, bp)
    legs_hi = layer_offset(layout.n_layers + 1, bp) + bp.plate
    for side in (1, -1):
        for m in range(throws + 1):
            y = center_width / 2 + m * layout.thickness
            obs.append(Obstacle(f"frame{m}{'L' if side > 0 else 'R'}", *sorted((side * y, side * (y + bp.plate))), to_xz(frame)))
            if m < throws:
                obs.append(Obstacle(f"legs{m}{'L' if side > 0 else 'R'}",
                                    *sorted((side * (y + legs_lo), side * (y + legs_hi))), to_xz(module_xy)))
    return obs, h


# ---------------------------------------------------------------- モータの出力軸
def inner_web_faces(center_width: float, bp: BuildParams) -> tuple[float, float]:
    """最も内側のクランクウェブ（モータ軸が入る）の両面の |y| [mm]。外側の面のすぐ外が脚の層 1。"""
    lo = center_width / 2 + layer_offset(0, bp)
    return lo, lo + bp.plate


def motor_shaft_length(bp: BuildParams) -> float:
    """取り付けるときの出力軸の長さ（ギヤボックスの面から）[mm]。

    隙間 + フレーム板 + ワッシャ + ウェブ = 0.5 + 1.5 + 0.3 + 1.5 = 3.8 mm から SHAFT_TIP_MARGIN を引いた長さ。
    買ったままの軸（MOTOR_SHAFT_STOCK）をこの長さに切る。
    """
    return MOTOR_FACE_GAP + layer_offset(0, bp) + bp.plate - SHAFT_TIP_MARGIN


def motor_shaft_problems(d: BodyDesign) -> list[str]:
    """出力軸の先端が内側のウェブから脚の層 1 に出ていないか、ウェブの D カット穴に十分かかっているか。"""
    web_lo, web_hi = inner_web_faces(d.center_width, d.build)
    problems = []
    for s in d.shafts:
        tip = s.side * s.tip_y
        if tip > web_hi - SHAFT_TIP_MARGIN + 1e-6:
            where = (f"内側のウェブから {tip - web_hi:.1f} mm 出て脚の層 1（リンク j, k の通り道）に入る" if tip > web_hi
                     else f"内側のウェブの外側の面まで {web_hi - tip:.1f} mm しかない（{SHAFT_TIP_MARGIN} mm 以上ほしい）")
            problems.append(f"{s.name} の先端が{where}")
        if tip < web_lo + SHAFT_MIN_ENGAGE - 1e-6:
            problems.append(f"{s.name} がウェブの D カット穴に {max(tip - web_lo, 0):.1f} mm しかかからない"
                            f"（{SHAFT_MIN_ENGAGE} mm 以上ほしい）")
    return problems


# ---------------------------------------------------------------- 標準の配置
def default_design(scale: float, throws: int, center_width: float, bp: BuildParams) -> BodyDesign:
    """標準の部品配置。寸法・重量は代表的な市販品の値で、購入品に合わせて直す（docs/hardware.md）。

    基板は 1 枚で脚の上に置く。壁センサは基板の前端より内側の裏に縦長のホルダで下げ、壁より下に光を出す。
    電池の位置は、重心が機体の中心（クランク軸の真上）に来るように計算で決める。
    """
    obs, h = leg_obstacles(scale, throws, center_width, bp)
    frame_top = max(o.poly.bounds[3] for o in obs if o.name.startswith("frame"))
    deck_z = frame_top + 2.0
    top = deck_z + 1.0
    cw = center_width / 2
    la = JansenLeg(scale=scale).length("a")
    motor_x = (-34.0, 7.0)
    clamp_x = (motor_x[0] - 4, motor_x[1] + 4)       # モータ押さえのネジ（モータの前後の端の外）
    bridge_x = (clamp_x[0] - 3, max(clamp_x[1], la) + 3)
    bridge_z = (h + 7.5, deck_z)
    bw = center_width - 1
    bh = bridge_z[1] - bridge_z[0]
    # ブリッジの体積: 天板 2.5 mm + タイロッドの所のリブ 5 mm × 2 + モータ押さえのボス φ6 × 2（樹脂は 6 割）
    bridge_vol = ((bridge_x[1] - bridge_x[0]) * bw * 2.5 + 2 * 5.0 * bw * bh + 2 * math.pi * 3.0 ** 2 * bh)
    d = BodyDesign(scale, throws, center_width, bp)
    face = cw - MOTOR_FACE_GAP                      # ギヤボックスの出力軸側の面（|y|）
    motor_y = (face - MOTOR_GEARBOX_T, face)
    d.components = [
        # 中央の溝にモータ 2 個を横に並べる。出力軸（直交）がクランク軸と同軸で、内側のフレーム板を貫いて
        # 最初のクランクウェブに直接入る。本体は後ろ向きに伸ばし、前方は壁センサのために空ける。
        # 出力軸は買ったまま（8 mm）だと内側のウェブから出て脚の層 1 に入るので、motor_shaft_length() に切る。
        Component("motor_L", motor_x, motor_y, (h - 7, h + 7), MOTOR_MASS_G, "Silver",
                  "N20 ウォームギヤ 6 V 59:1 + エンコーダ（約 15 g。外形 12 x 14 x 41 は仮定、図面で確認）。"
                  f"出力軸は {motor_shaft_length(bp):.1f} mm に切る"),
        Component("motor_R", motor_x, (-motor_y[1], -motor_y[0]), (h - 7, h + 7), MOTOR_MASS_G, "Silver",
                  "同上"),
        # 基板（1 枚）: 脚とフレーム板より上。壁センサは前端の裏に下げる（前に突き出さない）
        Component("deck", (-40, BOARD_FRONT_X), (-30, 30), (deck_z, top),
                  (BOARD_FRONT_X + 40) * 60 * 1.0 * FR4_DENSITY + 2.0, "DarkGreen",
                  "基板 80 x 60 x t1.0（壁センサの回路を含む部品 約 2 g）。ブリッジの上面にネジ止め"),
        Component("mcu", (-13.0, 40.0), (9, 30), (top, top + 4), 4.5, "Navy", "Black Pill（ピンヘッダなし、直付け）"),
        Component("imu", (27, 37), (-28, -18), (top, top + 1), 1.0, "Purple", "ICM-20602 基板"),
        Component("driver", (15, 25), (-28, -18), (top, top + 2), 1.0, "Maroon", "DRV8835 基板"),
        # ブリッジ（3D プリント）: 左右の内側フレーム板をタイロッドでつなぎ、モータを上から押さえ、
        # 上面に基板を付ける。必要な所（天板・リブ・ボス）だけの形。
        Component("bridge", bridge_x, (-(cw - 0.5), cw - 0.5), bridge_z, bridge_vol * 0.6 * 1.24e-3,
                  "LightSteelBlue", "ブリッジ（PLA）。天板とタイロッドの所のリブだけ"),
    ]
    d.shafts = [Shaft("motor_L の出力軸", face, 1, motor_shaft_length(bp)),
                Shaft("motor_R の出力軸", -face, -1, motor_shaft_length(bp))]
    for name, (x, y), a in SENSOR_LAYOUT:
        d.components.append(holder_component(name, x, y, a, deck_z))
    d.sensors = [Sensor(name, (x, y, BEAM_Z), a, f"holder_{name}") for name, (x, y), a in SENSOR_LAYOUT]
    # 電池（13 g）: ほかの部品の重心の反対側に置き、全体の重心を機体の中心 (x, y) = (0, 0) にする。
    # 脚・フレーム・ピンは左右対称でクランク軸の真下にあるので、部品だけで釣り合わせればよい。
    battery_mass, battery_size = 13.0, (34.0, 18.0)
    mx = sum(c.mass_g * c.center()[0] for c in d.components)
    my = sum(c.mass_g * c.center()[1] for c in d.components)
    bx, by = -mx / battery_mass, -my / battery_mass
    d.components.append(Component(
        "battery", (bx - battery_size[0] / 2, bx + battery_size[0] / 2),
        (by - battery_size[1] / 2, by + battery_size[1] / 2), (top, top + 12.0), battery_mass, "Gold",
        "2S LiPo 200 mAh。重心が機体の中心に来る位置に置く"))
    return d


# 壁センサの配置（ホルダの前の面の真ん中、光の向き [deg]: 前 = 0, 左 = +90）。4 本とも基板の前端（x 40）より内側の裏に下げ、
# 前に突き出さない。センサの高さ（42 mm）では脚は前後 33 mm までしか来ないので、x 34 より前から光を出せば脚に当たらない。
# - FL / FR: 外側（中央の溝の端）で真正面。左右の間隔 18 mm で前の壁に対する傾きを見る。前の壁まで 50 mm
# - L / R: 内側から斜め前 75° に向け、FL / FR のホルダの前を通して横の壁を見る。光が横の壁に当たる点は
#   機体中心の 58 mm 前（真横向きのセンサを x 58 に置いたのと同じ所を見る）
BOARD_FRONT_X = 40.0     # 基板の前端 [mm]
SENSOR_LAYOUT = [
    ("FL", (34.0, 9.0), 0.0),
    ("FR", (34.0, -9.0), 0.0),
    ("L", (37.0, 5.0), 75.0),
    ("R", (37.0, -5.0), -75.0),
]


def side_sensor_geometry() -> tuple[float, float]:
    """左右センサの光が、区画中央にいるときに横の壁に当たる点の前方距離と、そこまでの光の長さ [mm]。"""
    _, (x, y), a = next(s for s in SENSOR_LAYOUT if s[0] == "L")
    r = math.radians(a)
    return x + (WALL_HALF_GAP - y) / math.tan(r), (WALL_HALF_GAP - y) / math.sin(r)


def holder_dims(board_bottom: float) -> tuple[float, float, float]:
    """縦長のホルダの (高さ, 発光の穴の深さ, 受光の穴の深さ)（基板の下面から）。光の高さを BEAM_Z にする。"""
    emitter = board_bottom - (BEAM_Z - HOLE_PITCH / 2)
    receiver = board_bottom - (BEAM_Z + HOLE_PITCH / 2)
    return emitter + HOLDER_BOTTOM_WALL, emitter, receiver


def holder_corners(x: float, y: float, a_deg: float) -> list[tuple[float, float]]:
    """ホルダの xy 外形の 4 隅（前の面の真ん中 (x, y)、光の向き a）。"""
    a = math.radians(a_deg)
    ux, uy = math.cos(a), math.sin(a)       # 光の向き
    nx, ny = -uy, ux                        # 光と直角
    hw, d = HOLDER_W / 2, HOLDER_D
    return [(x + nx * hw, y + ny * hw), (x - nx * hw, y - ny * hw),
            (x - nx * hw - ux * d, y - ny * hw - uy * d), (x + nx * hw - ux * d, y + ny * hw - uy * d)]


def holder_component(name: str, x: float, y: float, a_deg: float, board_bottom: float) -> Component:
    """ホルダの外形を、斜めの直方体を囲む直方体で表す（干渉判定は安全側になる）。"""
    pts = holder_corners(x, y, a_deg)
    xs = (min(p[0] for p in pts), max(p[0] for p in pts))
    ys = (min(p[1] for p in pts), max(p[1] for p in pts))
    height = holder_dims(board_bottom)[0]
    return Component(f"holder_{name}", xs, ys, (board_bottom - height, board_bottom), 0.22 * height / 9.9, "Black",
                     "壁センサのホルダ（黒い樹脂）+ OPV332 + SFH 229 FA")


def legacy_sensors() -> list[Sensor]:
    """以前の配置（脚の掃引域を考えていなかった）。検証で不可能なことを示すために残す。"""
    return [
        Sensor("FL(旧)", (45.0, 20.0, 30.0), 0.0, ""),
        Sensor("FR(旧)", (45.0, -20.0, 30.0), 0.0, ""),
        Sensor("L(旧)", (35.0, 15.0, 30.0), 90.0, ""),
        Sensor("R(旧)", (35.0, -15.0, 30.0), -90.0, ""),
    ]


# ---------------------------------------------------------------- 検証
def _xz(c: Component):
    return box(c.x[0], c.z[0], c.x[1], c.z[1])


def _overlap(a0, a1, b0, b1, margin=0.0):
    return a0 < b1 - margin and b0 < a1 - margin


def component_interference(d: BodyDesign, obs: list[Obstacle], clearance: float = 0.5) -> list[str]:
    problems = []
    for c in d.components:
        for o in obs:
            if _overlap(c.y[0], c.y[1], o.y0, o.y1) and _xz(c).distance(o.poly) < clearance:
                problems.append(f"{c.name} が {o.name} と干渉")
    for i, a in enumerate(d.components):
        for b in d.components[i + 1:]:
            if (_overlap(a.x[0], a.x[1], b.x[0], b.x[1]) and _overlap(a.y[0], a.y[1], b.y[0], b.y[1])
                    and _overlap(a.z[0], a.z[1], b.z[0], b.z[1])):
                problems.append(f"{a.name} と {b.name} が重なる")
    return problems


def sensor_ray(s: Sensor) -> tuple[tuple[float, float], tuple[float, float]]:
    """センサから、区画中心にいるときの壁面（前壁 x = 84 / 横壁 |y| = 84）までの xy 線分。"""
    ox, oy, _ = s.origin
    a = math.radians(s.direction_deg)
    dx, dy = math.cos(a), math.sin(a)
    t = (WALL_HALF_GAP - (ox if abs(dx) > abs(dy) else abs(oy))) / max(abs(dx), abs(dy))
    return (ox, oy), (ox + dx * t, oy + dy * t)


def sensor_blockers(d: BodyDesign, obs: list[Obstacle], sensors: list[Sensor] | None = None,
                    half_angle_deg: float = BEAM_HALF_ANGLE) -> dict[str, list[str]]:
    """各センサの光（半角 half_angle_deg の円すい）を遮るもの。円すいの中心・上下・左右の 5 本の線で調べる。"""
    out = {}
    t_half = math.tan(math.radians(half_angle_deg))
    for s in sensors if sensors is not None else d.sensors:
        (x0, y0), (x1, y1) = sensor_ray(s)
        length = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        nx, ny = -uy, ux  # 水平で光と直角
        z0 = s.origin[2]
        blockers = []
        n = 120
        for i in range(1, n + 1):
            dist = length * i / n
            spread = 1.0 + dist * t_half  # 発光部の大きさ（φ3）+ 広がり
            for off_h, off_v in ((0, 0), (spread, 0), (-spread, 0), (0, spread), (0, -spread)):
                px = x0 + ux * dist + nx * off_h
                py = y0 + uy * dist + ny * off_h
                pz = z0 + off_v
                for o in obs:
                    if o.name not in blockers and o.y0 <= py <= o.y1 and o.poly.contains(Point(px, pz)):
                        blockers.append(o.name)
                for c in d.components:
                    if c.name == s.board or c.name in blockers:
                        continue
                    if c.x[0] <= px <= c.x[1] and c.y[0] <= py <= c.y[1] and c.z[0] <= pz <= c.z[1]:
                        blockers.append(c.name)
        if z0 > WALL_HEIGHT - 5:
            blockers.append(f"高さ {z0:.0f} mm が壁（{WALL_HEIGHT:.0f} mm）に近すぎる")
        out[s.name] = blockers
    return out


def turning_radius(d: BodyDesign, obs: list[Obstacle]) -> tuple[float, str]:
    """超信地旋回で掃引する円の半径（機体中心から最も遠い点）。"""
    best, who = 0.0, ""
    for o in obs:
        xmax = max(abs(o.poly.bounds[0]), abs(o.poly.bounds[2]))
        r = math.hypot(xmax, max(abs(o.y0), abs(o.y1)))
        if r > best:
            best, who = r, o.name
    for c in d.components:
        for x in c.x:
            for y in c.y:
                r = math.hypot(x, y)
                if r > best:
                    best, who = r, c.name
    return best, who


def link_masses(scale: float, throws: int, bp: BuildParams, density: float) -> dict[str, float]:
    """脚・フレーム・ピンの重量 [g]（板は外形の面積 x 板厚、穴は無視）。"""
    leg = JansenLeg(scale=scale)
    pose = _module_poses(leg, 0.3)
    parts = module_parts()
    links = sum(_shape(n, js, pose, leg, bp).area for n, js in parts.items()) * bp.plate * density
    la, ll = leg.length("a"), leg.length("l")
    r = bp.link_width / 2
    frame_area = MultiPoint([(-la, -ll), (la, -ll), (0, 0), (-la, bp.spacer_y), (la, bp.spacer_y)]).convex_hull.buffer(r + 1).area
    web_area = LineString([(0, 0), (leg.length("m"), 0)]).buffer(r + 1).area
    lay = solve_layers(leg, bp)
    n_modules = 2 * throws
    pitch = bp.plate + bp.washer
    # 各関節のピンの長さ = つなぐ部品の層の範囲 + 抜け止め 3 mm
    joints: dict[str, list[int]] = {}
    for name, js in parts.items():
        for j in js:
            if j not in ("P", "P'"):
                joints.setdefault(j, []).append(lay.layers[name])
    pin_lengths = []
    for j, ls in joints.items():
        if j == "A":
            span = lay.n_layers + 2  # ウェブ間を通す
        elif j in ("B", "B'"):
            side = lay.fixed_pin_side[j]
            span = (lay.n_layers + 2 - min(ls)) if side == "high" else (max(ls) + 1)  # フレーム板から片持ち
        else:
            span = max(ls) - min(ls) + 1
        pin_lengths.append(span * pitch + 3)
    pins = sum(math.pi * 1.5 ** 2 * length * STEEL_DENSITY + 0.2 for length in pin_lengths)  # φ3 + E リング
    return {
        "脚リンク": links * n_modules,
        "フレーム板": frame_area * bp.plate * density * 2 * (throws + 1),
        "クランクウェブ": web_area * bp.plate * density * 2 * n_modules,
        "ピン・E リング": pins * n_modules,
        "六角シャフト・スペーサ・ネジ": 12.0,
        "配線・コネクタ": 6.0,
        "足のゴム": 0.2 * 4 * n_modules,
    }


def support_half_width(d: BodyDesign, n: int = 180) -> float:
    """横方向の最小支持幅の半分 [mm]: クランク 1 回転のうち、接地している足の最も外側の横位置が最も内側に来るとき。

    左右のクランクは独立に回るので、片側ずつの最悪値をとる。
    """
    from .gait import LegMount, foot_position

    leg = JansenLeg(scale=d.scale)
    lay = solve_layers(leg, d.build)
    feet = []  # (クランク位相, 鏡像か, 横位置 = 足三角形の板の中心)
    for m in range(d.throws):
        base = d.center_width / 2 + m * lay.thickness
        for name, mirror in (("T", False), ("T'", True)):
            feet.append((360.0 * m / d.throws, mirror,
                         base + layer_offset(lay.layers[name], d.build) + d.build.plate / 2))
    worst = math.inf
    for i in range(n):
        th = 2 * math.pi * i / n
        ys = [foot_position(leg, th, LegMount(ph, mir))[1] for ph, mir, _ in feet]
        low = min(ys)
        outer = max(lat for (ph, mir, lat), y in zip(feet, ys) if y <= low + 0.5)
        worst = min(worst, outer)
    return worst


@dataclass
class BodyReport:
    interference: list[str]
    motor_shaft: list[str]
    blockers: dict[str, list[str]]
    legacy_blockers: dict[str, list[str]]
    turning_radius: float
    turning_limiter: str
    mass_items: dict[str, float]
    total_mass: float
    cog: tuple[float, float, float]
    min_ground_clearance: float
    support_half_width: float
    tip_angle_deg: float


def evaluate(d: BodyDesign, density: float = 1.41e-3) -> BodyReport:
    obs, h = leg_obstacles(d.scale, d.throws, d.center_width, d.build)
    radius, who = turning_radius(d, obs)
    items = link_masses(d.scale, d.throws, d.build, density)
    items.update({c.name: c.mass_g for c in d.components})
    total = sum(items.values())
    # 重心: 部品は各々の中心、脚・フレーム類はクランク軸の高さに集中しているとみなす
    legs_mass = sum(v for k, v in items.items() if k not in {c.name for c in d.components})
    sx = sum(c.mass_g * c.center()[0] for c in d.components)
    sy = sum(c.mass_g * c.center()[1] for c in d.components)
    sz = sum(c.mass_g * c.center()[2] for c in d.components) + legs_mass * h
    cog = tuple(round(c, 2) + 0.0 for c in (sx / total, sy / total, sz / total))  # -0.0 を 0.0 に
    support_half = support_half_width(d)
    tip = math.degrees(math.atan2(support_half - abs(cog[1]), cog[2]))
    return BodyReport(
        interference=component_interference(d, obs),
        motor_shaft=motor_shaft_problems(d),
        blockers=sensor_blockers(d, obs),
        legacy_blockers=sensor_blockers(BodyDesign(d.scale, d.throws, d.center_width, d.build), obs, legacy_sensors()),
        turning_radius=radius, turning_limiter=who,
        mass_items=items, total_mass=total, cog=cog,
        min_ground_clearance=min(c.z[0] for c in d.components),
        support_half_width=support_half,
        tip_angle_deg=tip,
    )
