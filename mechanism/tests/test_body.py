import pytest

from jansen.body import Sensor, default_design, evaluate, leg_obstacles, sensor_blockers, side_sensor_geometry
from jansen.cli import BUILD, CENTER_WIDTH, DEFAULT_SCALE, DEFAULT_THROWS, MASS_KG, build_header


@pytest.fixture(scope="module")
def design():
    return default_design(DEFAULT_SCALE, DEFAULT_THROWS, CENTER_WIDTH, BUILD)


@pytest.fixture(scope="module")
def report(design):
    return evaluate(design)


def test_components_do_not_hit_legs_or_each_other(report):
    assert report.interference == []


def test_motor_shafts_stay_inside_the_inner_web(design, report):
    """モータの出力軸の先端は、最も内側のクランクウェブの外側の面より内側で止まる（脚の層 1 に出ない）。

    層 1 はリンク j, k がクランク中心 O の上を通る所なので、軸が出ていると当たる。
    """
    from jansen.assembly import layer_offset
    from jansen.body import SHAFT_MIN_ENGAGE, inner_web_faces

    assert report.motor_shaft == []
    web_lo, web_hi = inner_web_faces(CENTER_WIDTH, BUILD)
    layer1 = CENTER_WIDTH / 2 + layer_offset(1, BUILD)  # 脚の層 1 の下面
    assert web_hi < layer1
    assert len(design.shafts) == 2
    for s in design.shafts:
        tip = s.side * s.tip_y
        assert web_lo + SHAFT_MIN_ENGAGE <= tip < web_hi, s.name
        # 軸はモータのギヤボックスの面から出ている
        motor = next(c for c in design.components if c.name == ("motor_L" if s.side > 0 else "motor_R"))
        assert s.face_y == (motor.y[1] if s.side > 0 else motor.y[0])


def test_uncut_motor_shaft_is_caught():
    """買ったままの 8 mm の軸は層 1 に 4.2 mm 出る。検査がそれを見つけること（短すぎてウェブにかからない軸も）。"""
    from dataclasses import replace

    from jansen.body import MOTOR_SHAFT_STOCK, motor_shaft_problems

    d = default_design(DEFAULT_SCALE, DEFAULT_THROWS, CENTER_WIDTH, BUILD)
    d.shafts = [replace(s, length=MOTOR_SHAFT_STOCK) for s in d.shafts]
    problems = motor_shaft_problems(d)
    assert len(problems) == 2 and all("4.2 mm 出て" in p for p in problems), problems
    d.shafts = [replace(s, length=2.5) for s in d.shafts]
    assert len(motor_shaft_problems(d)) == 2


def test_motors_cannot_be_moved_inward_instead_of_cutting_the_shaft():
    """軸を切らずにモータを中央に寄せると、左右のギヤボックスが重なる（だから軸を切る）。"""
    from jansen.body import MOTOR_GEARBOX_T, MOTOR_SHAFT_STOCK, SHAFT_TIP_MARGIN, inner_web_faces

    face = inner_web_faces(CENTER_WIDTH, BUILD)[1] - SHAFT_TIP_MARGIN - MOTOR_SHAFT_STOCK
    assert face - MOTOR_GEARBOX_T < 0  # 中心線を越える = 反対側のモータと重なる


def test_wall_sensors_have_clear_line_of_sight(report):
    assert all(not b for b in report.blockers.values()), report.blockers


def test_previous_sensor_layout_was_blocked_by_legs():
    # 最初の配置（8 脚・縮尺 0.45・板厚 2 mm のとき）は脚の掃引域を通っていた（この設計変更の理由）
    from dataclasses import replace

    old = evaluate(default_design(0.45, 2, CENTER_WIDTH, replace(BUILD, plate=2.0)))
    assert all(old.legacy_blockers.values())


def test_cone_check_catches_a_side_sensor_too_close_to_the_legs():
    d = default_design(DEFAULT_SCALE, DEFAULT_THROWS, CENTER_WIDTH, BUILD)
    obs, _ = leg_obstacles(DEFAULT_SCALE, DEFAULT_THROWS, CENTER_WIDTH, BUILD)
    # 光の高さで脚が届く前後の範囲を求め、その 3 mm 前に置く: 光の中心線は脚の前を通るが、円すい（±10°）は脚に当たる
    from shapely.geometry import box

    z = d.sensors[2].origin[2]
    band = box(-200, z - 1, 200, z + 1)
    reach = max(max(abs(o.poly.intersection(band).bounds[0]), abs(o.poly.intersection(band).bounds[2]))
                for o in obs if not o.poly.intersection(band).is_empty)
    near = Sensor("L(脚の近く)", (reach + 3.0, 13.0, z), 90.0, "")
    assert sensor_blockers(d, obs, [near])["L(脚の近く)"]
    far = Sensor("L(脚から離す)", (reach + 15.0, 13.0, z), 90.0, "")
    assert not sensor_blockers(d, obs, [far])["L(脚から離す)"]


def test_robot_can_spin_between_walls(report):
    assert report.turning_radius < 84.0 - 10.0


def test_mass_matches_the_torque_assumption(report):
    # 駆動トルクの見積もり（MASS_KG）を 10 % 以上超えないこと
    assert report.total_mass < MASS_KG * 1000 * 1.1


def test_stability_and_clearance(report):
    assert report.tip_angle_deg > 25.0
    assert report.min_ground_clearance > 10.0  # 床の継ぎ目・足上げ高さより上


def test_header_exports_sensor_geometry():
    h = build_header(DEFAULT_SCALE, DEFAULT_THROWS)
    for name in ("kFrontSensorForwardMm", "kFrontSensorLateralMm", "kSideSensorForwardMm", "kSideSensorLateralMm",
                 "kSideSensorAngleDeg", "kSideSensorSin", "kSideLookAheadMm", "kSideBeamToWallMm"):
        assert name in h


def test_sensors_do_not_stick_out_of_the_board(design):
    """壁センサのホルダはすべて基板の下に収まる（前に突き出す舌を作らない）。"""
    comps = {c.name: c for c in design.components}
    deck = comps["deck"]
    for c in design.components:
        if c.name.startswith("holder_") or c.name == "battery":
            assert deck.x[0] <= c.x[0] and c.x[1] <= deck.x[1], c.name
            assert deck.y[0] <= c.y[0] and c.y[1] <= deck.y[1], c.name


def test_side_sensor_looks_inside_the_cell():
    """左右センサの光は、区画中央にいるとき柱（区画中心から 84〜96 mm）より手前の横壁に当たる。"""
    look, beam = side_sensor_geometry()
    assert 30.0 < look < 84.0 - 15.0
    assert beam > 0


def test_parts_list_counts():
    """部品表の数: リンク・三角形 72、ピン 60 + クランクピン 6（1 モジュール 11 本 × 6）。"""
    from jansen import JansenLeg
    from jansen.parts_list import build_parts_list, pin_specs

    text = build_parts_list(DEFAULT_SCALE, DEFAULT_THROWS, CENTER_WIDTH, BUILD)
    assert "リンク・三角形 72 個" in text
    pins = pin_specs(JansenLeg(scale=DEFAULT_SCALE), BUILD)
    assert len(pins) == 11
    for p in pins:  # ピンはつなぐ部品の範囲より長い
        assert p.length >= (p.members[-1][0] - p.members[0][0]) * (BUILD.plate + BUILD.washer) + BUILD.plate - 1e-9


def test_every_pin_keeps_one_retaining_end():
    """面一（接着）にする端があっても、クランクピン以外のどのピンにも E リングの端が 1 つは残る。"""
    from jansen import JansenLeg
    from jansen.parts_list import RING, pin_specs

    for p in pin_specs(JansenLeg(scale=DEFAULT_SCALE), BUILD):
        if p.joint != "A":
            assert RING in p.ends, p.joint


def test_print_kit_bosses_and_pins():
    """試作キット: ボスは正の高さで、どの部品も片面だけ。ピンの両端は頭か接着で、どれも抜けない。"""
    from jansen import JansenLeg
    from jansen.print_kit import boss_plan, kit_parts, pin_plan

    leg = JansenLeg(scale=DEFAULT_SCALE)
    plan = boss_plan(leg, BUILD)
    assert all(0.1 < h < 6.0 for h in plan.values())
    assert "frame" not in {o for o, _ in plan}  # フレーム板にはボスなし（外側の面は次のモジュール用に空ける）
    parts = kit_parts(leg, BUILD)
    assert len(parts) == 17
    for p in pin_plan(leg, BUILD):
        assert all(e in ("頭", "接着", "接着（面一）") for e in p["ends"])
        assert p["length"] > 0


def test_print_only_module_has_no_collisions():
    """ピンも刷る 1 組: クランク 1 回転で、どの部品の立体も重ならない（CI は 30° ごと。手元では 5° ごとで確認済み）。"""
    from jansen import JansenLeg
    from jansen.print_only import build, check_collisions

    leg = JansenLeg(scale=DEFAULT_SCALE)
    parts, js = build(leg, BUILD)
    assert len(js) == 11
    assert all(j.pin_d >= 3.0 for j in js)
    assert {j.name for j in js if j.tip == "flush"} == {"D", "D'"}
    assert check_collisions(leg, BUILD, samples=12) == []
