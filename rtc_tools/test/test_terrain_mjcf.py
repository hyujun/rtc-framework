"""rtc_tools.validation.terrain_mjcf: the floor changes as the spec says, nothing else does."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import pytest

from rtc_tools.validation import terrain_mjcf as tm

MJCF = """<mujoco>
  <compiler angle="radian" meshdir="assets"/>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05" pos="0 0 0.01" friction="0.8 0.005 0.0001"/>
    <body name="base" pos="0 0 0.5"><freejoint/>
      <inertial pos="0 0 0" mass="2" diaginertia="0.02 0.03 0.04"/>
      <geom name="foot" type="box" size="0.09 0.03 0.005" pos="0 0 -0.3"/>
    </body>
  </worldbody>
</mujoco>"""
FLOOR_Z = 0.01
GRID = "grid:cell=0.3,amp=0.005,seed=7,x=-0.6/1.8,y=-0.6/0.6,clear=0.4"
OBJECTS = "objects:n=6,h=0.015,size=0.05/0.04,x=0.5/1.5,y=-0.3/0.3,seed=3"


@pytest.fixture
def source(tmp_path):
    path = tmp_path / "model" / "r.xml"
    path.parent.mkdir()
    path.write_text(MJCF)
    return path


def made(source, tmp_path, spec):
    out = tmp_path / "run" / "terrain.xml"
    out.parent.mkdir(exist_ok=True)
    terrain = tm.parse_spec(spec)
    return out, terrain, tm.generate(source, out, terrain)


def geoms(path):
    return {g.get("name"): g for g in ET.parse(path).getroot().iter("geom")}


def test_the_flat_copy_compiles_to_the_source(source, tmp_path):
    pytest.importorskip("mujoco")
    out, terrain, record = made(source, tmp_path, "flat")
    assert terrain.is_flat and record["geoms_added"] == 0
    assert tm.compiled_differences(source, out) == []
    # The copy lives elsewhere: its asset directory is the source's, absolute.
    compiler = ET.parse(out).getroot().find("compiler")
    assert compiler.get("meshdir") == str((source.parent / "assets").resolve())
    assert compiler.get("texturedir") == str(source.parent.resolve())


@pytest.mark.parametrize(
    "spec, pitch, roll, pivot",
    [
        ("tilt:pitch=2", 2.0, 0.0, (0.0, 0.0)),
        ("tilt:pitch=-5,roll=3,pivot=0.4/-0.2", -5.0, 3.0, (0.4, -0.2)),
        ("tilt:roll=5", 0.0, 5.0, (0.0, 0.0)),
    ],
)
def test_a_tilt_turns_the_floor_about_its_pivot_and_nothing_else(
    source, tmp_path, spec, pitch, roll, pivot
):
    mujoco = pytest.importorskip("mujoco")
    out, terrain, record = made(source, tmp_path, spec)
    assert record["geoms_added"] == 0 and not terrain.is_flat
    # Only the floor's pose differs from the source's compiled model: gravity,
    # the bodies and every other geom are the source's.
    # (geom_sameframe and the bounding volumes are derived from the floor's pose.)
    assert set(tm.compiled_differences(source, out)) <= {
        "geom_pos",
        "geom_quat",
        "geom_sameframe",
        "geom_aabb",
        "bvh_aabb",
    }
    assert "opt.gravity" not in tm.compiled_differences(source, out)
    before = mujoco.MjModel.from_xml_path(str(source))
    after = mujoco.MjModel.from_xml_path(str(out))
    floor = mujoco.mj_name2id(after, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    others = [g for g in range(after.ngeom) if g != floor]
    assert (after.geom_pos[others] == before.geom_pos[others]).all()
    assert (after.geom_quat[others] == before.geom_quat[others]).all()
    # The plane's slopes are the spec's, and it passes through the pivot.
    gx, gy = math.tan(math.radians(pitch)), math.tan(math.radians(roll))
    assert tm.surface_height(after, *pivot) == pytest.approx(FLOOR_Z, abs=1e-12)
    assert tm.surface_height(after, pivot[0] + 1.0, pivot[1]) - FLOOR_Z == pytest.approx(
        gx, abs=1e-9
    )
    assert tm.surface_height(after, pivot[0], pivot[1] + 1.0) - FLOOR_Z == pytest.approx(
        gy, abs=1e-9
    )
    normal_angle = math.acos(1.0 / math.sqrt(gx * gx + gy * gy + 1.0))
    w = after.geom_quat[floor][0]
    assert 2.0 * math.acos(w) == pytest.approx(normal_angle, abs=1e-9)
    assert tm.height_at(terrain, pivot[0] + 2.0, pivot[1] - 1.0) == pytest.approx(2.0 * gx - gy)


@pytest.mark.parametrize(
    "spec",
    [
        "step:x0=1.5,h=0.02",
        "step:x0=1.5,h=-0.02",
        "step:x0=1.0,h=0.03,yaw=30",
        GRID,
        "tilt:pitch=2,from=0.5",
        "tilt:pitch=-5,from=0.5",
        "tilt:roll=5,from=0.5",
        "tilt:pitch=-3,roll=-4,from=0.7,length=10,width=8",
        OBJECTS,
        OBJECTS.replace("seed=3", "seed=4") + ",yaw=35",
    ],
)
def test_steps_and_tiles_are_world_geoms_at_the_spec_heights(source, tmp_path, spec):
    mujoco = pytest.importorskip("mujoco")
    out, terrain, record = made(source, tmp_path, spec)
    before = mujoco.MjModel.from_xml_path(str(source))
    after = mujoco.MjModel.from_xml_path(str(out))
    assert after.nbody == before.nbody and after.nq == before.nq
    assert after.ngeom == before.ngeom + record["geoms_added"] > before.ngeom
    added = [
        g
        for g in range(after.ngeom)
        if (mujoco.mj_id2name(after, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("terrain_")
    ]
    assert len(added) == record["geoms_added"]
    assert all(after.geom_bodyid[g] == 0 for g in added)  # children of the world
    floor = mujoco.mj_name2id(after, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    assert all((after.geom_friction[g] == after.geom_friction[floor]).all() for g in added)
    # The compiled surface is the source's floor plus height_at, away from the edges.
    points = [(0.137 * i - 0.55, 0.093 * j - 0.52) for i in range(18) for j in range(12)]
    assert tm.compiled_height_error(out, source, terrain, points) < 1e-9
    assert tm.height_at(terrain, 0.0, 0.0) == 0.0  # the start zone


@pytest.mark.parametrize(
    "spec", ["tilt:pitch=2,from=0.5", "tilt:pitch=-5,roll=3,from=0.5", "tilt:roll=-5,from=0.5"]
)
def test_a_slope_from_a_line_is_what_a_ray_from_above_hits(source, tmp_path, spec):
    # Independent of surface_height: the simulator's own ray against the compiled geoms.
    mujoco = pytest.importorskip("mujoco")
    np = pytest.importorskip("numpy")
    out, terrain, _ = made(source, tmp_path, spec)
    model = mujoco.MjModel.from_xml_path(str(out))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    z_floor = mujoco.MjModel.from_xml_path(str(source)).geom_pos[floor][2]
    hit = np.zeros(1, dtype=np.int32)
    checked = 0
    for x, y in [(-1.0, 0.4), (0.2, -0.3), (0.49, 0.9), (0.51, 0.9), (0.51, -0.9), (3.0, -1.2)]:
        origin = np.array([x, y, 5.0])
        distance = mujoco.mj_ray(model, data, origin, np.array([0.0, 0.0, -1.0]), None, 1, -1, hit)
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(hit[0]))
        if not name.startswith("terrain_"):
            continue  # the fixture's robot stands over this point
        assert 5.0 - distance == pytest.approx(z_floor + tm.height_at(terrain, x, y), abs=1e-9)
        checked += 1
    assert checked >= 4


def test_a_slope_from_a_line_is_level_before_it():
    t = tm.parse_spec("tilt:pitch=2,roll=5,from=0.5")
    gx, gy = math.tan(math.radians(2.0)), math.tan(math.radians(5.0))
    assert [tm.height_at(t, x, 0.3) for x in (-3.0, 0.0, 0.499)] == [0.0, 0.0, 0.0]
    assert tm.height_at(t, 1.5, 0.3) == pytest.approx(gx + 0.3 * gy)
    assert tm.height_at(t, 0.5, -0.3) == 0.0  # on the line: the higher box
    assert tm.height_at(t, 0.5, 0.3) == pytest.approx(0.3 * gy)
    assert not t.is_flat and tm.parse_spec("tilt:from=0.5").is_flat


def test_a_step_is_a_plateau_on_either_side_of_its_line():
    up, down = tm.parse_spec("step:x0=1.5,h=0.02"), tm.parse_spec("step:x0=1.5,h=-0.02")
    assert [tm.height_at(up, x, 0.3) for x in (0.0, 1.49, 1.5, 9.0)] == [0.0, 0.0, 0.02, 0.02]
    assert [tm.height_at(down, x, -0.3) for x in (0.0, 1.49, 1.51)] == [0.0, 0.0, -0.02]
    turned = tm.parse_spec("step:x0=1.0,h=0.01,yaw=90")
    assert tm.height_at(turned, 5.0, 0.9) == 0.0 and tm.height_at(turned, -5.0, 1.1) == 0.01


def test_a_grid_is_named_by_its_seed_and_keeps_its_start_zone(source, tmp_path):
    a, b = tm.parse_spec(GRID), tm.parse_spec(GRID)
    other = tm.parse_spec(GRID.replace("seed=7", "seed=8"))
    assert a.heights == b.heights != other.heights
    flat = [h for col in a.heights for h in col]
    assert len(flat) == 8 * 4 and max(flat) <= 0.005 and min(flat) == 0.0
    assert sum(h > 0.0 for h in flat) >= 20
    for x in (-0.39, 0.0, 0.39):
        for y in (-0.39, 0.0, 0.39):
            if math.hypot(x, y) < 0.4:
                assert tm.height_at(a, x, y) == 0.0
    # `clear` zeroes tiles; it does not move the others.
    open_grid = tm.parse_spec(GRID.replace(",clear=0.4", ""))
    assert all(
        h == o or h == 0.0
        for col, ocol in zip(a.heights, open_grid.heights, strict=True)
        for h, o in zip(col, ocol, strict=True)
    )
    assert tm.height_at(a, 5.0, 0.0) == 0.0  # outside the rectangle
    first = made(source, tmp_path, GRID)
    text = first[0].read_text()
    assert made(source, tmp_path, GRID)[0].read_text() == text  # the same file again
    assert first[2]["sha256"] == made(source, tmp_path, GRID)[2]["sha256"]


def test_objects_are_named_by_their_seed_and_lie_in_their_rectangle(source, tmp_path):
    a, b = tm.parse_spec(OBJECTS), tm.parse_spec(OBJECTS)
    other = tm.parse_spec(OBJECTS.replace("seed=3", "seed=4"))
    assert a.centres == b.centres != other.centres
    assert len(a.centres) == 6
    assert all(0.5 <= x <= 1.5 and -0.3 <= y <= 0.3 for x, y in a.centres)
    for cx, cy in a.centres:  # the top of each box, and the floor just past its footprint
        assert tm.height_at(a, cx + 0.024, cy - 0.019) == 0.015
    assert tm.height_at(a, 0.0, 0.0) == 0.0 and tm.height_at(a, 3.0, 0.0) == 0.0
    # LO == HI pins a coordinate: every box on the line y = 0.1.
    line = tm.parse_spec(OBJECTS.replace("y=-0.3/0.3", "y=0.1/0.1"))
    assert all(y == 0.1 for _, y in line.centres)
    assert tm.height_at(line, line.centres[0][0], 0.1 + 0.021) == 0.0  # 0.02 half-width
    # yaw turns each footprint about its own centre.
    turned = tm.parse_spec("objects:n=1,h=0.01,size=0.2/0.02,x=1/1,y=0/0,seed=1,yaw=90")
    assert tm.height_at(turned, 1.0, 0.09) == 0.01 and tm.height_at(turned, 1.09, 0.0) == 0.0
    assert made(source, tmp_path, OBJECTS)[2]["geoms_added"] == 6


@pytest.mark.parametrize(
    "spec",
    [
        "hill",
        "tilt:pitch=two",
        "tilt:pitch=50",
        "tilt:slope=2",
        "tilt:pitch=1,pitch=2",
        "step:x0=1.5",
        "tilt:pitch=2,from=0.5,pivot=0/0",
        "tilt:pitch=2,length=10",
        "tilt:pitch=2,from=0.5,width=0",
        "step:x0=1.5,h=0.02,width=0",
        "grid:cell=0,amp=0.005,seed=1,x=0/1,y=0/1",
        "grid:cell=0.3,amp=-0.005,seed=1,x=0/1,y=0/1",
        "grid:cell=0.3,amp=0.005,seed=1.5,x=0/1,y=0/1",
        "grid:cell=0.3,amp=0.005,seed=1,x=1/0,y=0/1",
        "grid:cell=0.3,amp=0.005,seed=1,x=0,y=0/1",
        "step:x0=nan,h=0.02",
        "objects:n=0,h=0.01,size=0.05/0.04,x=0/1,y=0/1,seed=1",
        "objects:n=1.5,h=0.01,size=0.05/0.04,x=0/1,y=0/1,seed=1",
        "objects:n=2,h=0,size=0.05/0.04,x=0/1,y=0/1,seed=1",
        "objects:n=2,h=-0.01,size=0.05/0.04,x=0/1,y=0/1,seed=1",
        "objects:n=2,h=0.01,size=0/0.04,x=0/1,y=0/1,seed=1",
        "objects:n=2,h=0.01,size=0.05,x=0/1,y=0/1,seed=1",
        "objects:n=2,h=0.01,size=0.05/0.04,x=1/0,y=0/1,seed=1",
        "objects:n=2,h=0.01,size=0.05/0.04,x=0/1,y=0/1",
        "objects:n=2,h=0.01,size=0.05/0.04,x=0/1,y=0/1,seed=1,clear=0.3",
    ],
)
def test_a_spec_it_does_not_understand_is_refused(spec):
    with pytest.raises(ValueError):
        tm.parse_spec(spec)


@pytest.mark.parametrize(
    "edit",
    [
        lambda s: s.replace('name="floor"', 'name="ground"'),
        lambda s: s.replace('type="plane"', 'type="box"'),
        lambda s: s.replace('pos="0 0 0.01"', 'pos="0 0 0.01" euler="0.1 0 0"'),
        lambda s: s.replace("<worldbody>", '<include file="x.xml"/><worldbody>'),
        lambda s: s.replace('name="foot"', 'name="terrain_0"'),
    ],
)
def test_a_source_it_cannot_change_safely_is_refused(source, tmp_path, edit):
    source.write_text(edit(MJCF))
    out = tmp_path / "o.xml"
    with pytest.raises(ValueError):
        tm.generate(source, out, tm.parse_spec("tilt:pitch=2"))
    assert not out.exists()
    assert tm.main([str(source), str(out), "--terrain", "tilt:pitch=2"]) == 2
    with pytest.raises(ValueError):
        tm.generate(source, source, tm.parse_spec("flat"))


def test_the_floor_name_is_the_callers(source, tmp_path, capsys):
    source.write_text(MJCF.replace('name="floor"', 'name="ground"'))
    out = tmp_path / "o.xml"
    assert (
        tm.main([str(source), str(out), "--terrain", "step:x0=1,h=0.01", "--floor", "ground"]) == 0
    )
    assert "1 geoms added" in capsys.readouterr().out
    assert "terrain_0" in geoms(out)


JOINTED = """<mujoco>
  <default><joint damping="0.5"/></default>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05"/>
    <body name="base" pos="0 0 0.5"><freejoint/>
      <inertial pos="0 0 0" mass="2" diaginertia="0.02 0.03 0.04"/>
      <body name="leg" pos="0 0 -0.1">
        <joint name="knee" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 -0.1" mass="1" diaginertia="0.01 0.01 0.01"/>
        <body name="shin" pos="0 0 -0.2">
          <joint name="ankle" axis="1 0 0" frictionloss="0.1"/>
          <joint name="ankle_ball" type="ball"/>
          <inertial pos="0 0 -0.05" mass="0.5" diaginertia="0.005 0.005 0.005"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>"""


@pytest.fixture
def jointed(tmp_path):
    path = tmp_path / "model" / "j.xml"
    path.parent.mkdir()
    path.write_text(JOINTED)
    return path


def test_joints_set_their_friction_and_nothing_else(jointed, tmp_path):
    pytest.importorskip("mujoco")
    out = tmp_path / "run" / "terrain.xml"
    out.parent.mkdir()
    joints = {"knee": {"frictionloss": 1.25, "damping": 0.0}, "ankle": {"damping": 2.0}}
    record = tm.generate(jointed, out, tm.parse_spec("flat"), joints=joints)
    assert record["joints"] == {
        "ankle": {"damping": 2.0},
        "knee": {"frictionloss": 1.25, "damping": 0.0},
    }
    # Absolute values: the class default is overridden, the source's own value kept
    # where it was not asked for.
    assert tm.compiled_joint_error(out, joints) == 0.0
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(out))
    ankle = int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "ankle")])
    assert model.dof_frictionloss[ankle] == pytest.approx(0.1)
    assert sorted(tm.compiled_differences(jointed, out)) == ["dof_damping", "dof_frictionloss"]
    assert jointed.read_text() == JOINTED  # the source is never written


def test_no_joints_is_the_copy_without_them(jointed, tmp_path):
    out = tmp_path / "terrain.xml"
    record = tm.generate(jointed, out, tm.parse_spec("flat"), joints=None)
    assert "joints" not in record


@pytest.mark.parametrize(
    ("joints", "message"),
    [
        ({"hip": {"damping": 1.0}}, "0 times"),
        ({"ankle_ball": {"damping": 1.0}}, "not a hinge or slide"),
        ({"knee": {"armature": 1.0}}, "unknown attribute 'armature'"),
        ({"knee": {"damping": -1.0}}, "finite and >= 0"),
        ({"knee": {"damping": float("nan")}}, "finite and >= 0"),
        ({"knee": {"damping": True}}, "not a number"),
        ({"knee": {}}, "not a mapping"),
    ],
)
def test_joints_it_cannot_set_are_refused(jointed, tmp_path, joints, message):
    out = tmp_path / "terrain.xml"
    with pytest.raises(ValueError, match=message):
        tm.generate(jointed, out, tm.parse_spec("flat"), joints=joints)
    assert not out.exists()


def test_joints_come_from_a_yaml_file(jointed, tmp_path, capsys):
    good = tmp_path / "j.yaml"
    good.write_text("knee: {frictionloss: 0.5}\n")
    assert tm.load_joints(good) == {"knee": {"frictionloss": 0.5}}
    out = tmp_path / "run.xml"
    assert tm.main([str(jointed), str(out), "--terrain", "flat", "--joints", str(good)]) == 0
    bad = tmp_path / "bad.yaml"
    bad.write_text("knee: [1\n")
    assert tm.main([str(jointed), str(out), "--terrain", "flat", "--joints", str(bad)]) == 2
    assert "terrain_mjcf:" in capsys.readouterr().err
    empty = tmp_path / "empty.yaml"
    empty.write_text("")
    with pytest.raises(ValueError, match="not a mapping of joint names"):
        tm.load_joints(empty)
