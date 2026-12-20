"""fit_capsules: a drafted capsule contains its mesh, `check` judges a link by
the union of its capsules, a link without a mesh is a skip, not a failure."""

from __future__ import annotations

import pathlib
import struct

import numpy as np
import pytest
import yaml

from rtc_tools.validation import fit_capsules as fc


def _write_binary_stl(path: pathlib.Path, triangles: np.ndarray) -> None:
    with path.open("wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", len(triangles)))
        for tri in triangles:
            f.write(struct.pack("<3f", 0.0, 0.0, 0.0))
            for v in tri:
                f.write(struct.pack("<3f", *v))
            f.write(struct.pack("<H", 0))


def _tube_triangles(length: float, radius: float, n: int = 24) -> np.ndarray:
    """A tube along +x from 0 to `length`, as triangles (the vertices matter)."""
    ang = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    ring0 = np.stack([np.zeros(n), radius * np.cos(ang), radius * np.sin(ang)], axis=1)
    ring1 = ring0 + np.array([length, 0.0, 0.0])
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris.append([ring0[i], ring0[j], ring1[i]])
        tris.append([ring1[i], ring0[j], ring1[j]])
    return np.asarray(tris)


def _urdf(mesh_uri: str, xyz: str = "0 0 0", rpy: str = "0 0 0") -> str:
    return f"""<robot name="t">
  <link name="base"/>
  <link name="tube">
    <collision><origin xyz="{xyz}" rpy="{rpy}"/>
      <geometry><mesh filename="{mesh_uri}"/></geometry></collision>
  </link>
  <link name="bare"/>
  <joint name="j" type="revolute"><parent link="base"/><child link="tube"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
  <joint name="k" type="fixed"><parent link="tube"/><child link="bare"/></joint>
</robot>"""


def _spec(capsules: list[dict]) -> str:
    return yaml.safe_dump(
        {"collision_capsules": {"capsules": capsules, "pairs": [], "ball_capsules": []}}
    )


@pytest.fixture
def scene(tmp_path: pathlib.Path) -> dict:
    mesh = tmp_path / "tube.stl"
    _write_binary_stl(mesh, _tube_triangles(0.3, 0.04))
    urdf = tmp_path / "t.urdf"
    # The mesh is rotated into the link's y axis and shifted: the fit must
    # read the origin, or the capsule lands on the wrong axis.
    urdf.write_text(_urdf(mesh.as_uri(), xyz="0.1 0 0", rpy="0 0 1.5707963267948966"))
    return {"mesh": mesh, "urdf": urdf, "tmp": tmp_path}


def test_fit_contains_every_vertex_and_reads_the_origin(scene: dict) -> None:
    out = scene["tmp"] / "caps.yaml"
    argv = ["fit", "--urdf", str(scene["urdf"]), "--links", "tube", "--tighten", "--out", str(out)]
    assert fc.main(argv) == 0
    spec = yaml.safe_load(out.read_text())["collision_capsules"]
    assert spec["pairs"] == [] and spec["ball_capsules"] == []
    (cap,) = spec["capsules"]
    assert cap["link"] == "tube"
    p0, p1 = np.asarray(cap["p0"]), np.asarray(cap["p1"])
    # The tube runs along +y from (0.1, 0, 0) after the origin. A tube has no
    # end caps to shrink into, so the tightened segment keeps the tube's length.
    axis = p1 - p0
    assert abs(abs(axis[1]) - np.linalg.norm(axis)) < 1e-6
    assert abs(np.linalg.norm(axis) - 0.3) < 1e-3
    assert abs(p0[0] - 0.1) < 1e-3 and abs(p1[0] - 0.1) < 1e-3
    assert 0.04 <= cap["radius"] <= 0.0402
    # Every vertex inside, by the tool's own measure.
    root = fc.load_urdf(scene["urdf"])
    v, why = fc.link_vertices(root, "tube", {})
    assert why == "ok"
    assert float(fc.segment_distances(v, p0, p1).max()) <= cap["radius"] + 1e-9


def test_check_judges_by_name_and_skips_links_without_a_mesh(scene: dict, capsys) -> None:
    caps = scene["tmp"] / "caps.yaml"
    caps.write_text(
        _spec(
            [
                {
                    "name": "thin",
                    "link": "tube",
                    "p0": [0.1, 0, 0],
                    "p1": [0.1, 0.3, 0],
                    "radius": 0.02,
                },
                {
                    "name": "no_mesh",
                    "link": "bare",
                    "p0": [0, 0, 0],
                    "p1": [0, 0, 0.1],
                    "radius": 0.01,
                },
                {
                    "name": "no_link",
                    "link": "ghost",
                    "p0": [0, 0, 0],
                    "p1": [0, 0, 0.1],
                    "radius": 0.01,
                },
            ]
        )
    )
    rc = fc.main(["check", "--urdf", str(scene["urdf"]), "--capsules", str(caps)])
    out = capsys.readouterr().out
    assert rc == 1
    assert "thin: FAIL" in out
    assert "no_mesh: SKIP (no mesh geometry)" in out
    assert "no_link: SKIP (link not in the URDF)" in out
    assert "checked 1, skipped 2, failed 1" in out


def test_a_link_covered_by_two_capsules_passes_as_their_union(scene: dict, capsys) -> None:
    # Two half-tube capsules: each alone leaves the other half outside, the
    # union covers the tube.
    near = {
        "name": "near",
        "link": "tube",
        "p0": [0.1, 0, 0],
        "p1": [0.1, 0.15, 0],
        "radius": 0.041,
    }
    far = {
        "name": "far",
        "link": "tube",
        "p0": [0.1, 0.15, 0],
        "p1": [0.1, 0.3, 0],
        "radius": 0.041,
    }
    caps = scene["tmp"] / "caps.yaml"
    for subset, expect, rc in (([near], "near: FAIL", 1), ([near, far], "near, far: ok", 0)):
        caps.write_text(_spec(subset))
        assert fc.main(["check", "--urdf", str(scene["urdf"]), "--capsules", str(caps)]) == rc
        assert expect in capsys.readouterr().out


def test_a_missing_mesh_file_is_a_skip(scene: dict, capsys) -> None:
    urdf = scene["tmp"] / "missing.urdf"
    urdf.write_text(_urdf("package://nowhere/meshes/x.STL"))
    caps = scene["tmp"] / "caps.yaml"
    caps.write_text(
        _spec([{"name": "c", "link": "tube", "p0": [0, 0, 0], "p1": [0, 0.3, 0], "radius": 0.05}])
    )
    assert fc.main(["check", "--urdf", str(urdf), "--capsules", str(caps)]) == 0
    assert "checked 0, skipped 1, failed 0" in capsys.readouterr().out
    # ... and the fit reports it, failing only under --strict.
    draft = str(scene["tmp"] / "d.yaml")
    assert fc.main(["fit", "--urdf", str(urdf), "--links", "tube", "--out", draft]) == 0
    assert (
        fc.main(["fit", "--urdf", str(urdf), "--links", "tube", "--strict", "--out", draft]) == 1
    )


def test_ascii_stl_reads_like_binary(tmp_path: pathlib.Path) -> None:
    tris = _tube_triangles(0.2, 0.03, n=8)
    binary = tmp_path / "b.stl"
    _write_binary_stl(binary, tris)
    ascii_path = tmp_path / "a.stl"
    lines = ["solid t"]
    for tri in tris:
        lines += ["facet normal 0 0 0", "outer loop"]
        lines += [f"vertex {v[0]} {v[1]} {v[2]}" for v in tri]
        lines += ["endloop", "endfacet"]
    lines.append("endsolid t")
    ascii_path.write_text("\n".join(lines))
    a = fc.read_stl_vertices(ascii_path)
    b = fc.read_stl_vertices(binary)
    assert a.shape == b.shape
    assert np.allclose(np.sort(a, axis=0), np.sort(b, axis=0), atol=1e-6)


# ── pair_groups · reach · error · view ───────────────────────────────────────


def _cap(name: str, link: str, p0, p1, radius: float) -> dict:
    return {"name": name, "link": link, "p0": list(p0), "p1": list(p1), "radius": radius}


_FOUR = [_cap(n, "tube", (0, 0, 0), (0.1, 0, 0), 0.02) for n in "cdfg"]


def _spec_text(pairs=None, groups=None, balls=None, capsules=None) -> str:
    top: dict = {"capsules": capsules or _FOUR, "pairs": pairs or [], "ball_capsules": balls or []}
    if groups is not None:
        top["pair_groups"] = groups
    return yaml.safe_dump({"collision_capsules": top}, sort_keys=False)


def test_pair_groups_parse_keeps_order_and_accepts_the_plain_spec() -> None:
    spec = fc.parse_spec(
        _spec_text(pairs=[["c", "d"]], groups={"b": [["f", "g"]], "a": [["c", "f"], ["d", "g"]]})
    )
    assert spec.pairs == [("c", "d")]
    assert list(spec.groups) == ["b", "a"]  # document order
    assert spec.selected_pairs(["a"]) == [("a", "c", "f"), ("a", "d", "g")]
    assert fc.parse_spec(_spec_text()).groups == {}


@pytest.mark.parametrize(
    ("kwargs", "text"),
    [
        ({"groups": [["c", "d"]]}, "must be a map"),
        ({"groups": {"": [["c", "d"]]}}, "non-empty string"),
        ({"groups": {"a": []}}, "non-empty list"),
        ({"groups": {"a": [["c", "zz"]]}}, "unregistered"),
        ({"groups": {"a": [["c", "c"]]}}, "itself"),
        ({"groups": {"a": [["c"]]}}, "two capsule names"),
        ({"groups": {"a": [["c", "d"], ["d", "c"]]}}, "duplicate"),
        ({"pairs": [["c", "d"]], "groups": {"a": [["d", "c"]]}}, "duplicate"),
        ({"groups": {"a": [["c", "d"]], "b": [["c", "d"]]}}, "duplicate"),
    ],
)
def test_pair_groups_rejections(kwargs: dict, text: str) -> None:
    # The accepting siblings (same shapes, no fault) are in the parse test above.
    with pytest.raises(fc.SpecError, match=text):
        fc.parse_spec(_spec_text(**kwargs))


def test_pair_groups_duplicate_group_name_and_pair_cap() -> None:
    good = "pair_groups:\n    a: [[c, d]]\n    b: [[f, g]]\n"
    dup = "pair_groups:\n    a: [[c, d]]\n    a: [[f, g]]\n"
    body = yaml.safe_dump({"collision_capsules": {"capsules": _FOUR}}).rstrip("\n") + "\n"
    assert fc.parse_spec(body + "  " + good).groups.keys() == {"a", "b"}
    with pytest.raises(fc.SpecError, match="repeats"):
        fc.parse_spec(body + "  " + dup)
    # 129 distinct pairs over 17 capsules break the limit, 128 do not.
    caps = [_cap(f"n{i}", "tube", (0, 0, 0), (0.1, 0, 0), 0.01) for i in range(17)]
    allp = [[f"n{i}", f"n{j}"] for i in range(17) for j in range(i + 1, 17)]
    assert len(allp) == 136
    assert fc.parse_spec(_spec_text(capsules=caps, pairs=allp[:128]))
    with pytest.raises(fc.SpecError, match="limit"):
        fc.parse_spec(_spec_text(capsules=caps, groups={"a": allp[:129]}))


def test_check_ignores_group_only_capsules(scene: dict, capsys) -> None:
    thin = _cap("thin", "tube", (0.1, 0, 0), (0.1, 0.3, 0), 0.02)  # fails containment
    other = _cap("other", "bare", (0, 0, 0), (0, 0, 0.1), 0.01)
    third = _cap("third", "bare", (0, 0, 0.2), (0, 0, 0.3), 0.01)
    caps = scene["tmp"] / "caps.yaml"
    argv = ["check", "--urdf", str(scene["urdf"]), "--capsules", str(caps)]
    # Without groups every capsule is judged, as before.
    caps.write_text(_spec_text(capsules=[thin, other, third], pairs=[["other", "third"]]))
    assert fc.main(argv) == 1
    assert "thin: FAIL" in capsys.readouterr().out
    # With a group the thin capsule is group-only: listed, not judged.
    caps.write_text(
        _spec_text(
            capsules=[thin, other, third],
            pairs=[["other", "third"]],
            groups={"g": [["thin", "other"]]},
        )
    )
    assert fc.main(argv) == 0
    out = capsys.readouterr().out
    assert "thin: group-only (not a containment check)" in out
    assert "FAIL" not in out and "checked 0, skipped 1, failed 0" in out
    # A base pair or a ball brings the capsule back under judgement.
    caps.write_text(
        _spec_text(
            capsules=[thin, other, third],
            pairs=[["other", "third"]],
            balls=["thin"],
            groups={"g": [["thin", "other"]]},
        )
    )
    assert fc.main(argv) == 1
    assert "thin: FAIL" in capsys.readouterr().out


def test_segment_segment_matches_point_sampling() -> None:
    rng = np.random.default_rng(3)
    p1, q1, p2, q2 = (rng.normal(size=(40, 3)) for _ in range(4))
    q2[0] = p2[0]  # a point
    q1[1], q2[1] = p1[1] + 1.0, p2[1] + 2.0  # parallel
    q2[2] = p2[2] + (q1[2] - p1[2])  # parallel, other offset
    d, c1, c2 = fc.segment_segment(p1, q1, p2, q2)
    u = np.linspace(0.0, 1.0, 801)[:, None]
    for i in range(len(d)):
        a = p1[i] + u * (q1[i] - p1[i])
        b = p2[i] + u * (q2[i] - p2[i])
        brute = np.linalg.norm(a[:, None, :] - b[None, :, :], axis=-1).min()
        assert d[i] <= brute + 1e-12
        assert brute - d[i] < 4e-3
        assert abs(np.linalg.norm(c1[i] - c2[i]) - d[i]) < 1e-12


def _toy_urdf(extra: str = "", mesh_a: str = "", mesh_b: str = "") -> str:
    def vis(uri: str) -> str:
        return (
            f'<collision><geometry><mesh filename="{uri}"/></geometry></collision>' if uri else ""
        )

    return f"""<robot name="toy">
  <link name="post">{vis(mesh_a)}</link>
  <link name="arm">{vis(mesh_b)}</link>
  <joint name="turn" type="revolute"><parent link="post"/><child link="arm"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
  {extra}
</robot>"""


def _toy_files(tmp: pathlib.Path, groups: dict | None = None) -> tuple[pathlib.Path, pathlib.Path]:
    urdf = tmp / "toy.urdf"
    urdf.write_text(_toy_urdf())
    caps = [
        _cap("fixed", "post", (1, 0, 0), (1, 0, 1), 0.1),
        _cap("swing", "arm", (0.5, 0, 0), (0.5, 0, 1), 0.1),
    ]
    spec = tmp / "toy.yaml"
    spec.write_text(_spec_text(capsules=caps, pairs=[["fixed", "swing"]], groups=groups))
    return urdf, spec


def _rows(out: str) -> list[list[str]]:
    lines = out.strip().splitlines()
    head = next(i for i, ln in enumerate(lines) if ln.startswith("group  pair"))
    return [ln.split("  ") for ln in lines[head + 1 :]]


def test_reach_distance_and_threshold_fraction(tmp_path: pathlib.Path, capsys) -> None:
    pytest.importorskip("pinocchio")
    urdf, spec = _toy_files(tmp_path)
    # Axes sit at radius 1 and 0.5 about the joint: gap(theta) = sqrt(1.25 - cos) - 0.2.
    argv = ["reach", "--urdf", str(urdf), "--capsules", str(spec), "--samples", "20000"]
    assert fc.main([*argv, "--threshold", "0.35", "0.0"]) == 0
    (row,) = _rows(capsys.readouterr().out)
    theta = np.arccos(1.25 - 0.55**2)  # gap < 0.35 for |theta| < theta, limits ±1
    assert abs(float(row[3]) - theta / 1.0) < 0.02
    assert float(row[4]) == 0.0  # never touching in this range
    assert abs(float(row[2]) - (0.5 - 0.2)) < 1e-3
    # Pinned at a pose: the narrowed run is the closed form, not a fraction.
    assert fc.main([*argv, "--around", "turn=1.0", "--span", "turn=0", "--samples", "5"]) == 0
    (row,) = _rows(capsys.readouterr().out)
    assert abs(float(row[2]) - (np.sqrt(1.25 - np.cos(1.0)) - 0.2)) < 1e-4


def test_reach_matches_brute_force_points_and_picks_groups(tmp_path: pathlib.Path, capsys) -> None:
    pin = pytest.importorskip("pinocchio")
    urdf, spec = _toy_files(tmp_path, groups={"g": [["swing", "fixed"]]})
    # A group naming the same pair as the base pairs is a duplicate: use another pair.
    with pytest.raises(fc.SpecError, match="duplicate"):
        fc.load_spec(spec)
    caps = [
        _cap("fixed", "post", (1, 0, 0), (1, 0, 1), 0.1),
        _cap("swing", "arm", (0.5, 0, 0), (0.5, 0, 1), 0.1),
        _cap("tip", "arm", (0.3, 0.2, 0.1), (0.3, 0.2, 0.9), 0.05),
    ]
    spec.write_text(
        _spec_text(capsules=caps, pairs=[["fixed", "swing"]], groups={"g": [["fixed", "tip"]]})
    )
    kin = fc.Kinematics(urdf)
    q = kin.config({"turn": 0.7})
    world = fc.capsules_world(
        fc.load_spec(spec), kin.poses(q[None, :], ["post", "arm"]), {"fixed", "tip"}
    )
    got = float(fc.pair_distances(world, "fixed", "tip")[0])
    u = np.linspace(0.0, 1.0, 400)[:, None]
    pa = world["fixed"][0][0] + u * (world["fixed"][1][0] - world["fixed"][0][0])
    pb = world["tip"][0][0] + u * (world["tip"][1][0] - world["tip"][0][0])
    brute = np.linalg.norm(pa[:, None] - pb[None], axis=-1).min() - 0.1 - 0.05
    assert abs(got - brute) < 2e-3
    del pin
    assert fc.main(["reach", "--urdf", str(urdf), "--capsules", str(spec), "--groups", "g"]) == 0
    out = capsys.readouterr().out
    assert "fixed~tip" in out and "fixed~swing" not in out
    assert fc.main(["reach", "--urdf", str(urdf), "--capsules", str(spec), "--groups", "no"]) == 2


def _uv_sphere(radius: float, n_lat: int = 24, n_lon: int = 48) -> np.ndarray:
    th = np.linspace(0.0, np.pi, n_lat + 1)
    ph = np.linspace(0.0, 2 * np.pi, n_lon, endpoint=False)
    pts = np.array(
        [
            [radius * np.sin(t) * np.cos(p), radius * np.sin(t) * np.sin(p), radius * np.cos(t)]
            for t in th
            for p in ph
        ]
    )
    tris = []
    for i in range(n_lat):
        for j in range(n_lon):
            a, b = i * n_lon + j, i * n_lon + (j + 1) % n_lon
            c, d = a + n_lon, b + n_lon
            tris += [[pts[a], pts[b], pts[c]], [pts[b], pts[d], pts[c]]]
    return np.asarray(tris)


def _sphere_pair(tmp: pathlib.Path, cap_radius: float) -> tuple[pathlib.Path, pathlib.Path]:
    mesh = tmp / "ball.stl"
    _write_binary_stl(mesh, _uv_sphere(0.1))
    uri = mesh.as_uri()
    urdf = tmp / "balls.urdf"
    urdf.write_text(
        f"""<robot name="balls">
  <link name="la"><visual><geometry><mesh filename="{uri}"/></geometry></visual></link>
  <link name="lb"><collision><geometry><mesh filename="{uri}"/></geometry></collision></link>
  <joint name="slide" type="prismatic"><parent link="la"/><child link="lb"/>
    <axis xyz="1 0 0"/><limit lower="0.15" upper="0.25" effort="1" velocity="1"/></joint>
</robot>"""
    )
    spec = tmp / "balls.yaml"
    spec.write_text(
        _spec_text(
            capsules=[
                _cap("a", "la", (0, 0, 0), (0, 0, 0), cap_radius),
                _cap("b", "lb", (0, 0, 0), (0, 0, 0), cap_radius),
            ],
            pairs=[["a", "b"]],
        )
    )
    return urdf, spec


def test_error_is_zero_for_matching_shapes_and_flags_missed_overlap(
    tmp_path: pathlib.Path, capsys
) -> None:
    pytest.importorskip("pinocchio")
    pytest.importorskip("coal")
    pytest.importorskip("scipy")
    urdf, spec = _sphere_pair(tmp_path, 0.1)
    argv = ["error", "--urdf", str(urdf), "--capsules", str(spec), "--samples", "200"]
    assert fc.main([*argv, "--band", "-1", "1"]) == 0
    out = capsys.readouterr().out
    assert "la: no collision mesh, hull from the visual mesh" in out
    (row,) = _rows(out)
    n_band, p1, p50, p99, missed = int(row[2]), float(row[3]), float(row[5]), float(row[7]), row[8]
    assert n_band == 200
    assert abs(p50) < 2e-3 and abs(p1) < 2e-3 and abs(p99) < 2e-3
    assert float(missed) == 0.0  # the capsule overlaps whenever the hulls do
    # Shrunk capsules leave the penetrating samples unreported: the sign is negative-free.
    urdf, spec = _sphere_pair(tmp_path, 0.05)
    assert fc.main([*argv, "--band", "-1", "1"]) == 0
    out = capsys.readouterr().out
    (row,) = _rows(out)
    assert float(row[5]) > 0.09  # capsule distance too large by ~ 2 * 0.05
    assert float(row[8]) > 0.95
    # Band outside every sample: no statistics, no crash.
    assert fc.main([*argv, "--band", "0.5", "0.6"]) == 0
    assert "  0  -  -" in capsys.readouterr().out


def test_view_writes_a_png(tmp_path: pathlib.Path) -> None:
    pytest.importorskip("pinocchio")
    pytest.importorskip("matplotlib")
    pytest.importorskip("scipy")
    urdf, spec = _sphere_pair(tmp_path, 0.1)
    png = tmp_path / "v.png"
    argv = ["view", "--urdf", str(urdf), "--capsules", str(spec), "--out", str(png)]
    assert (
        fc.main([*argv, "--views", "front", "side", "top", "--annotate", "--q", "slide=0.2"]) == 0
    )
    assert png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    png.unlink()
    box = ["--box", "-1", "-1", "-1", "1", "1", "1", "--max-tris", "100"]
    assert fc.main([*argv, *box]) == 0
    assert png.stat().st_size > 1000
