#!/usr/bin/env python3
"""Fit collision capsules to a URDF's link meshes, and check a capsule file.

The capsule distance core (``rtc_urdf_bridge/collision``) reads a robot-level
``collision_capsules.yaml``; this tool drafts its ``capsules`` entries from the
links' collision meshes and checks a finished file against them.

``fit``   one capsule per link: the mesh vertices (collision geometry first,
          visual as the fallback) in the LINK frame — the geometry's origin and
          scale applied — their principal axis (PCA), the segment between the
          extreme projections on it, and the largest perpendicular distance as
          the radius, so every vertex is inside. ``--tighten`` then shrinks
          each end inward as far as every vertex still stays inside. The draft
          is a start: pairs and ball capsules are written empty for the
          profile's author, and a wide link may want two capsules by hand.

``check`` every link that has a mesh and a capsule: each vertex must be inside
          one of the link's capsules (distance to that capsule's axis segment at
          most radius + ``--tol``), so a trunk may be a spine and a shoulder bar.
          A link whose mesh cannot be found is SKIPPED and said so (the exit
          code stays 0 for a skip, 1 for a failure) — record the run/skip count
          with the gate.

``package://pkg/path`` mesh URIs resolve through ``--mesh-root pkg=DIR``
(repeatable), then ``ROS_PACKAGE_PATH`` / ament, else the mesh is missing.
A ``.xacro`` URDF is expanded with the ``xacro`` executable on PATH.

``reach`` sample joint configurations inside the URDF limits (optionally
          narrowed per joint) and report, per capsule pair, the fraction of
          samples closer than each threshold, and the minimum.
``error`` capsule distance minus the distance between the links' convex-hull
          meshes (needs ``coal``), per pair, over the samples whose hull
          distance is in a band; plus the overlaps the capsules miss.
``view``  an orthographic X-ray PNG: link meshes in gray, capsules coloured
          by pair group, optionally the closest-point segment of each pair.

The spec may carry ``pair_groups`` (group name -> list of pairs). A capsule used
only by a group is fitted to the facing surfaces, not to the mesh, so ``check``
does not judge it; ``reach`` / ``error`` / ``view`` take ``--groups`` to pick.

The tool is robot-agnostic: the links are arguments, nothing is named here.
"""

from __future__ import annotations

import argparse
import math
import os
import pathlib
import shutil
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np
import yaml

from rtc_tools.utils.rotations import rpy_matrix

_STL_BINARY_HEADER = 80
_STL_BINARY_RECORD = 50


# ── Meshes ───────────────────────────────────────────────────────────────────


def read_stl_triangles(path: pathlib.Path) -> np.ndarray:
    """The triangles of an STL (binary or ASCII), M × 3 × 3."""
    data = path.read_bytes()
    is_binary = len(data) >= _STL_BINARY_HEADER + 4
    if is_binary:
        (count,) = struct.unpack_from("<I", data, _STL_BINARY_HEADER)
        is_binary = len(data) == _STL_BINARY_HEADER + 4 + count * _STL_BINARY_RECORD
    if is_binary:
        (count,) = struct.unpack_from("<I", data, _STL_BINARY_HEADER)
        records = np.frombuffer(
            data,
            dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")], align=False),
            count=count,
            offset=_STL_BINARY_HEADER + 4,
        )
        verts = records["v"].reshape(-1, 3).astype(np.float64)
    else:
        text = data.decode("ascii", errors="ignore")
        rows = []
        for line in text.splitlines():
            parts = line.split()
            if len(parts) == 4 and parts[0] == "vertex":
                rows.append([float(parts[1]), float(parts[2]), float(parts[3])])
        verts = np.asarray(rows, dtype=np.float64).reshape(-1, 3)
    if verts.size == 0:
        raise ValueError(f"{path}: no vertex")
    return verts.reshape(-1, 3, 3)


def read_stl_vertices(path: pathlib.Path) -> np.ndarray:
    """The unique vertices of an STL (binary or ASCII), N × 3."""
    return np.unique(read_stl_triangles(path).reshape(-1, 3), axis=0)


@dataclass
class MeshRef:
    filename: str
    xyz: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    rpy: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    scale: list[float] = field(default_factory=lambda: [1.0, 1.0, 1.0])


def _floats(text: str | None, n: int, default: float) -> list[float]:
    if text is None:
        return [default] * n
    vals = [float(v) for v in text.split()]
    if len(vals) == 1 and n == 3:
        vals = vals * 3
    if len(vals) != n:
        raise ValueError(f"expected {n} numbers, got '{text}'")
    return vals


def urdf_text(path: pathlib.Path) -> str:
    """The URDF XML; a .xacro is expanded with the xacro executable."""
    if path.suffix == ".xacro":
        exe = shutil.which("xacro")
        if exe is None:
            raise RuntimeError("a .xacro URDF needs the `xacro` executable on PATH")
        return subprocess.run([exe, str(path)], check=True, capture_output=True, text=True).stdout
    return path.read_text()


def load_urdf(path: pathlib.Path) -> ET.Element:
    """The URDF root; a .xacro is expanded with the xacro executable."""
    return ET.fromstring(urdf_text(path))


def link_meshes_source(root: ET.Element, link: str) -> tuple[list[MeshRef], str]:
    """The link's collision meshes, else its visual meshes (the link frame), and
    which of the two it is ("collision" / "visual" / "none")."""
    node = next((e for e in root.iter("link") if e.get("name") == link), None)
    if node is None:
        raise KeyError(f"link '{link}' is not in the URDF")
    for tag in ("collision", "visual"):
        refs = []
        for geom in node.findall(tag):
            mesh = geom.find("geometry/mesh")
            if mesh is None or mesh.get("filename") is None:
                continue
            origin = geom.find("origin")
            refs.append(
                MeshRef(
                    filename=mesh.get("filename", ""),
                    xyz=_floats(origin.get("xyz") if origin is not None else None, 3, 0.0),
                    rpy=_floats(origin.get("rpy") if origin is not None else None, 3, 0.0),
                    scale=_floats(mesh.get("scale"), 3, 1.0),
                )
            )
        if refs:
            return refs, tag
    return [], "none"


def link_meshes(root: ET.Element, link: str) -> list[MeshRef]:
    """The link's collision meshes, else its visual meshes (the link frame)."""
    return link_meshes_source(root, link)[0]


def resolve_mesh(uri: str, roots: dict[str, pathlib.Path]) -> pathlib.Path | None:
    """`package://pkg/rel` or `file://` or a plain path → an existing file, else None."""
    if uri.startswith("package://"):
        pkg, _, rel = uri[len("package://") :].partition("/")
        candidates = []
        if pkg in roots:
            candidates.append(roots[pkg] / rel)
        for entry in os.environ.get("ROS_PACKAGE_PATH", "").split(os.pathsep):
            if entry:
                candidates.append(pathlib.Path(entry) / pkg / rel)
                candidates.append(pathlib.Path(entry) / rel)
        try:  # the installed share dir, when ament is importable
            from ament_index_python.packages import get_package_share_directory

            candidates.append(pathlib.Path(get_package_share_directory(pkg)) / rel)
        except Exception:  # noqa: BLE001 - absent ament, unknown package: not a mesh
            pass
        return next((c for c in candidates if c.is_file()), None)
    if uri.startswith("file://"):
        uri = uri[len("file://") :]
    p = pathlib.Path(uri)
    return p if p.is_file() else None


def link_vertices(
    root: ET.Element, link: str, roots: dict[str, pathlib.Path]
) -> tuple[np.ndarray | None, str]:
    """All mesh vertices of the link in the LINK frame, or (None, why)."""
    try:
        refs = link_meshes(root, link)
    except KeyError:
        return None, "link not in the URDF"
    if not refs:
        return None, "no mesh geometry"
    chunks = []
    for ref in refs:
        path = resolve_mesh(ref.filename, roots)
        if path is None:
            return None, f"mesh not found: {ref.filename}"
        if path.suffix.lower() != ".stl":
            return None, f"not an STL: {path.name}"
        v = read_stl_vertices(path) * np.asarray(ref.scale)
        v = v @ rpy_matrix(ref.rpy).T + np.asarray(ref.xyz)
        chunks.append(v)
    return np.vstack(chunks), "ok"


def link_triangles(
    root: ET.Element, link: str, roots: dict[str, pathlib.Path]
) -> tuple[np.ndarray | None, str]:
    """All mesh triangles of the link in the LINK frame (K × 3 × 3), or (None, why)."""
    try:
        refs = link_meshes(root, link)
    except KeyError:
        return None, "link not in the URDF"
    if not refs:
        return None, "no mesh geometry"
    chunks = []
    for ref in refs:
        path = resolve_mesh(ref.filename, roots)
        if path is None:
            return None, f"mesh not found: {ref.filename}"
        if path.suffix.lower() != ".stl":
            return None, f"not an STL: {path.name}"
        t = read_stl_triangles(path) * np.asarray(ref.scale)
        chunks.append(t @ rpy_matrix(ref.rpy).T + np.asarray(ref.xyz))
    return np.concatenate(chunks), "ok"


# ── Capsules ─────────────────────────────────────────────────────────────────


def segment_distances(v: np.ndarray, p0: np.ndarray, p1: np.ndarray) -> np.ndarray:
    """Distance of every vertex to the segment p0–p1."""
    d = p1 - p0
    len2 = float(d @ d)
    if len2 < 1e-24:
        return np.linalg.norm(v - p0, axis=1)
    t = np.clip(((v - p0) @ d) / len2, 0.0, 1.0)
    return np.linalg.norm(v - (p0 + t[:, None] * d), axis=1)


def fit_capsule(v: np.ndarray, tighten: bool) -> tuple[np.ndarray, np.ndarray, float]:
    """PCA axis, extreme projections, largest perpendicular distance; ends shrunk
    inward while every vertex stays inside (`tighten`)."""
    c = v.mean(axis=0)
    _, _, vt = np.linalg.svd(v - c, full_matrices=False)
    u = vt[0]
    t = (v - c) @ u
    p0 = c + t.min() * u
    p1 = c + t.max() * u
    r = float(np.max(np.linalg.norm((v - c) - t[:, None] * u, axis=1)))
    if not tighten:
        return p0, p1, r
    length = float(t.max() - t.min())
    for end in (0, 1):
        lo, hi = 0.0, min(r, 0.5 * length)  # a shrink that keeps the segment a segment
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            q0 = p0 + mid * u if end == 0 else p0
            q1 = p1 - mid * u if end == 1 else p1
            if float(segment_distances(v, q0, q1).max()) <= r + 1e-12:
                lo = mid
            else:
                hi = mid
        if end == 0:
            p0 = p0 + lo * u
        else:
            p1 = p1 - lo * u
    return p0, p1, r


def _roots(args: list[str] | None) -> dict[str, pathlib.Path]:
    out: dict[str, pathlib.Path] = {}
    for item in args or []:
        pkg, _, d = item.partition("=")
        if not pkg or not d:
            raise SystemExit(f"--mesh-root wants pkg=DIR, got '{item}'")
        out[pkg] = pathlib.Path(d)
    return out


def _fmt(x: float) -> float:
    return float(f"{x:.4f}")


def _fmt_up(x: float) -> float:
    """A radius rounded UP to 0.1 mm, so the rounded capsule still contains."""
    return math.ceil(x * 1e4 - 1e-9) / 1e4


def cmd_fit(args: argparse.Namespace) -> int:
    root = load_urdf(args.urdf)
    roots = _roots(args.mesh_root)
    capsules = []
    failures = 0
    for link in args.links:
        v, why = link_vertices(root, link, roots)
        if v is None:
            print(f"{link}: SKIP ({why})", file=sys.stderr)
            failures += 1
            continue
        p0, p1, r = fit_capsule(v, args.tighten)
        r += args.inflate
        capsules.append(
            {
                "name": link,
                "link": link,
                "p0": [_fmt(x) for x in p0],
                "p1": [_fmt(x) for x in p1],
                "radius": _fmt_up(r),
            }
        )
        print(
            f"{link}: {len(v)} vertices, axis length {np.linalg.norm(p1 - p0):.3f} m, "
            f"radius {r:.3f} m",
            file=sys.stderr,
        )
    doc = {"collision_capsules": {"capsules": capsules, "pairs": [], "ball_capsules": []}}
    text = yaml.safe_dump(doc, sort_keys=False, default_flow_style=None)
    if args.out is None:
        sys.stdout.write(text)
    else:
        args.out.write_text(text)
    return 1 if failures and args.strict else 0


# ── Spec ─────────────────────────────────────────────────────────────────────

_SPEC_KEYS = ("capsules", "pairs", "ball_capsules", "pair_groups")
_MAX_PAIRS = 128


class SpecError(ValueError):
    """The capsule file breaks a rule of the C++ loader this tool mirrors."""


@dataclass
class Spec:
    capsules: list[dict]
    pairs: list[tuple[str, str]]
    balls: list[str]
    groups: dict[str, list[tuple[str, str]]]

    def names(self) -> list[str]:
        return [c["name"] for c in self.capsules]

    def selected_pairs(self, groups: list[str] | None) -> list[tuple[str, str, str]]:
        """(label, a, b): the base pairs, or the pairs of the named groups."""
        if not groups:
            return [("base", a, b) for a, b in self.pairs]
        out = []
        for g in groups:
            if g not in self.groups:
                raise SpecError(f"pair group '{g}' is not in the spec")
            out += [(g, a, b) for a, b in self.groups[g]]
        return out


def _duplicate_group_keys(text: str) -> list[str]:
    """Group names repeated in the pair_groups map (safe_load keeps the last)."""
    tree = yaml.compose(text, Loader=yaml.SafeLoader)
    if not isinstance(tree, yaml.MappingNode):
        return []
    for top in tree.value:
        if top[0].value != "collision_capsules" or not isinstance(top[1], yaml.MappingNode):
            continue
        for k, v in top[1].value:
            if k.value == "pair_groups" and isinstance(v, yaml.MappingNode):
                keys = [kk.value for kk, _ in v.value]
                return sorted({x for x in keys if keys.count(x) > 1})
    return []


def _parse_pair(item: object, where: str, known: set[str]) -> tuple[str, str]:
    if not (
        isinstance(item, list) and len(item) == 2 and all(isinstance(x, str) and x for x in item)
    ):
        raise SpecError(f"{where} wants a list of two capsule names")
    a, b = item
    for n in (a, b):
        if n not in known:
            raise SpecError(f"{where} names the unregistered capsule '{n}'")
    if a == b:
        raise SpecError(f"{where} pairs capsule '{a}' with itself")
    return a, b


def parse_spec(text: str) -> Spec:
    """The capsule file, under the rules of the C++ loader (one parse for every command)."""
    doc = yaml.safe_load(text)
    if not isinstance(doc, dict) or not isinstance(doc.get("collision_capsules"), dict):
        raise SpecError("the file needs a collision_capsules map")
    top = doc["collision_capsules"]
    for k in top:
        if k not in _SPEC_KEYS:
            raise SpecError(f"collision_capsules has the unknown key '{k}'")
    caps = top.get("capsules")
    if not isinstance(caps, list) or not caps:
        raise SpecError("capsules must be a non-empty list")
    known: set[str] = set()
    for i, c in enumerate(caps):
        if not isinstance(c, dict):
            raise SpecError(f"capsules[{i}] must be a map")
        for key in ("name", "link", "p0", "p1", "radius"):
            if key not in c:
                raise SpecError(f"capsules[{i}] lacks '{key}'")
        if c["name"] in known:
            raise SpecError(f"capsule '{c['name']}' is duplicated")
        known.add(c["name"])
    seen: set[frozenset[str]] = set()

    def add_pairs(items: object, where: str) -> list[tuple[str, str]]:
        if not isinstance(items, list):
            raise SpecError(f"{where} must be a list")
        out = []
        for i, it in enumerate(items):
            a, b = _parse_pair(it, f"{where}[{i}]", known)
            if frozenset((a, b)) in seen:
                raise SpecError(f"{where}[{i}] ({a}, {b}) is a duplicate pair")
            seen.add(frozenset((a, b)))
            out.append((a, b))
        return out

    pairs = add_pairs(top.get("pairs") or [], "pairs")
    balls = top.get("ball_capsules") or []
    if not isinstance(balls, list) or any(n not in known for n in balls):
        raise SpecError("ball_capsules must list registered capsule names")
    groups: dict[str, list[tuple[str, str]]] = {}
    if "pair_groups" in top:
        raw = top["pair_groups"]
        if not isinstance(raw, dict):
            raise SpecError("pair_groups must be a map")
        dup = _duplicate_group_keys(text)
        if dup:
            raise SpecError(f"pair_groups repeats the group name '{dup[0]}'")
        for name, items in raw.items():
            if not isinstance(name, str) or not name:
                raise SpecError("a pair_groups name must be a non-empty string")
            if not isinstance(items, list) or not items:
                raise SpecError(f"pair_groups.{name} must be a non-empty list of pairs")
            groups[name] = add_pairs(items, f"pair_groups.{name}")
    if len(seen) > _MAX_PAIRS:
        raise SpecError(f"{len(seen)} pairs — the limit is {_MAX_PAIRS}")
    return Spec(capsules=caps, pairs=pairs, balls=list(balls), groups=groups)


def load_spec(path: pathlib.Path) -> Spec:
    return parse_spec(path.read_text())


# ── Check ────────────────────────────────────────────────────────────────────


def cmd_check(args: argparse.Namespace) -> int:
    root = load_urdf(args.urdf)
    roots = _roots(args.mesh_root)
    spec = load_spec(args.capsules)
    # Group-only shapes are fitted to the facing surfaces, not to the mesh: with
    # groups in the spec only the capsules of base pairs / balls are judged.
    judged = {n for p in spec.pairs for n in p} | set(spec.balls)
    grouped = {n for g in spec.groups.values() for p in g for n in p}
    # A link may be covered by several capsules (a trunk as a spine and a
    # shoulder bar): a vertex is inside when it is inside ANY of its link's.
    by_link: dict[str, list[dict]] = {}
    group_only: list[str] = []
    for cap in spec.capsules:
        if spec.groups and cap["name"] not in judged:
            group_only.append(cap["name"] if cap["name"] in grouped else cap["name"] + "*")
            continue
        by_link.setdefault(cap["link"], []).append(cap)
    run = skip = failed = 0
    for link, caps in by_link.items():
        names = ", ".join(c["name"] for c in caps)
        v, why = link_vertices(root, link, roots)
        if v is None:
            print(f"{names}: SKIP ({why})")
            skip += 1
            continue
        excess = np.full(len(v), np.inf)
        for cap in caps:
            p0 = np.asarray(cap["p0"], dtype=float)
            p1 = np.asarray(cap["p1"], dtype=float)
            excess = np.minimum(excess, segment_distances(v, p0, p1) - float(cap["radius"]))
        worst = float(excess.max())
        ok = worst <= args.tol
        run += 1
        failed += 0 if ok else 1
        print(
            f"{names}: {'ok' if ok else 'FAIL'} — largest vertex excess over the radius "
            f"{worst:+.4f} m (tol {args.tol}, {len(caps)} capsule{'s' if len(caps) > 1 else ''})"
        )
    for n in group_only:
        note = "not referenced by any pair" if n.endswith("*") else "group-only"
        print(f"{n.rstrip('*')}: {note} (not a containment check)")
    print(f"checked {run}, skipped {skip}, failed {failed}")
    return 1 if failed else 0


# ── Kinematics and sampling ──────────────────────────────────────────────────


def _kv(items: list[str] | None, what: str) -> dict[str, float]:
    out: dict[str, float] = {}
    for item in items or []:
        k, _, v = item.partition("=")
        try:
            out[k] = float(v)
        except ValueError:
            raise SystemExit(f"{what} wants JOINT=NUMBER, got '{item}'") from None
    return out


class Kinematics:
    """Pinocchio forward kinematics of the URDF's link frames."""

    def __init__(self, urdf: pathlib.Path):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromXML(urdf_text(urdf))
        self.data = self.model.createData()

    def frame(self, link: str) -> int:
        fid = self.model.getFrameId(link)
        if fid >= self.model.nframes:
            raise SpecError(f"link '{link}' is not a frame of the URDF")
        return fid

    def joint_names(self) -> list[str]:
        return list(self.model.names)[1:]

    def sample(
        self,
        n: int,
        rng: np.random.Generator,
        around: dict[str, float] | None = None,
        span: dict[str, float] | None = None,
    ) -> np.ndarray:
        """n × nq configurations, uniform in the joint limits (narrowed to
        around ± span, clipped to the limits); a free-flyer root stays at identity."""
        m = self.model
        around, span = around or {}, span or {}
        unknown = (set(around) | set(span)) - set(self.joint_names())
        if unknown:
            raise SystemExit(f"unknown joint in --around/--span: {sorted(unknown)[0]}")
        if set(span) - set(around):
            raise SystemExit("--span needs the joint's --around value")
        q = np.tile(np.asarray(self.pin.neutral(m)), (n, 1))
        for j in range(1, m.njoints):
            name, nq, iq = m.names[j], m.nqs[j], m.idx_qs[j]
            if nq not in (1, 2):
                continue  # free-flyer / spherical: identity
            if nq == 1:
                lo, hi = float(m.lowerPositionLimit[iq]), float(m.upperPositionLimit[iq])
                if not (np.isfinite(lo) and np.isfinite(hi)):
                    lo, hi = -math.pi, math.pi
            else:  # unbounded revolute: (cos, sin)
                lo, hi = -math.pi, math.pi
            if name in around:
                half = span.get(name, 0.0)
                lo, hi = max(lo, around[name] - half), min(hi, around[name] + half)
                if lo > hi:
                    raise SystemExit(f"--around {name} lies outside the joint limits")
            theta = rng.uniform(lo, hi, size=n)
            if nq == 1:
                q[:, iq] = theta
            else:
                q[:, iq], q[:, iq + 1] = np.cos(theta), np.sin(theta)
        return q

    def config(self, values: dict[str, float]) -> np.ndarray:
        """One configuration: neutral (clipped into the limits) with `values` set."""
        m = self.model
        unknown = set(values) - set(self.joint_names())
        if unknown:
            raise SystemExit(f"unknown joint in --q: {sorted(unknown)[0]}")
        q = np.array(self.pin.neutral(m))
        for j in range(1, m.njoints):
            if m.names[j] in values and m.nqs[j] in (1, 2):
                iq, v = m.idx_qs[j], values[m.names[j]]
                if m.nqs[j] == 1:
                    q[iq] = v
                else:
                    q[iq], q[iq + 1] = math.cos(v), math.sin(v)
        return q

    def poses(self, qs: np.ndarray, links: list[str]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
        """link → (R n×3×3, t n×3), the link frame in the world, per configuration."""
        pin, m, d = self.pin, self.model, self.data
        fids = {link: self.frame(link) for link in links}
        rot = {link: np.empty((len(qs), 3, 3)) for link in links}
        trn = {link: np.empty((len(qs), 3)) for link in links}
        for i, q in enumerate(qs):
            pin.framesForwardKinematics(m, d, q)
            for link, fid in fids.items():
                rot[link][i] = d.oMf[fid].rotation
                trn[link][i] = d.oMf[fid].translation
        return {link: (rot[link], trn[link]) for link in links}


def capsules_world(
    spec: Spec, poses: dict[str, tuple[np.ndarray, np.ndarray]], names: set[str]
) -> dict[str, tuple[np.ndarray, np.ndarray, float]]:
    """name → (p0 n×3, p1 n×3, radius) in the world."""
    out = {}
    for c in spec.capsules:
        if c["name"] not in names:
            continue
        r, t = poses[c["link"]]
        p0 = np.einsum("nij,j->ni", r, np.asarray(c["p0"], float)) + t
        p1 = np.einsum("nij,j->ni", r, np.asarray(c["p1"], float)) + t
        out[c["name"]] = (p0, p1, float(c["radius"]))
    return out


def segment_segment(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact distance between segments p1–q1 and p2–q2 (broadcast over leading
    axes), and the two closest points."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e = (d1 * d1).sum(-1), (d2 * d2).sum(-1)
    f, c, b = (d2 * r).sum(-1), (d1 * r).sum(-1), (d1 * d2).sum(-1)
    eps = 1e-18
    sa, se = a <= eps, e <= eps
    a_s, e_s = np.where(sa, 1.0, a), np.where(se, 1.0, e)
    denom = a * e - b * b
    ok = denom > 1e-12 * a * e
    s = np.where(ok, np.clip((b * f - c * e) / np.where(ok, denom, 1.0), 0.0, 1.0), 0.0)
    t = (b * s + f) / e_s
    lo, hi = t < 0.0, t > 1.0
    t = np.clip(t, 0.0, 1.0)
    s = np.where(lo, np.clip(-c / a_s, 0.0, 1.0), s)
    s = np.where(hi, np.clip((b - c) / a_s, 0.0, 1.0), s)
    s = np.where(se, np.clip(-c / a_s, 0.0, 1.0), s)
    s = np.where(sa, 0.0, s)
    t = np.where(sa, np.clip(f / e_s, 0.0, 1.0), t)
    t = np.where(se, 0.0, t)
    c1 = p1 + s[..., None] * d1
    c2 = p2 + t[..., None] * d2
    return np.linalg.norm(c1 - c2, axis=-1), c1, c2


def pair_distances(
    world: dict[str, tuple[np.ndarray, np.ndarray, float]], a: str, b: str
) -> np.ndarray:
    """Capsule–capsule distance per sample: axis distance minus both radii."""
    pa, qa, ra = world[a]
    pb, qb, rb = world[b]
    return segment_segment(pa, qa, pb, qb)[0] - ra - rb


def _setup(args: argparse.Namespace):
    """spec, selected pairs, kinematics, sampled q, world capsules, link poses."""
    spec = load_spec(args.capsules)
    pairs = spec.selected_pairs(args.groups)
    if not pairs:
        raise SpecError("no pair selected (the spec has no base pairs; pass --groups)")
    kin = Kinematics(args.urdf)
    qs = kin.sample(
        args.samples,
        np.random.default_rng(args.seed),
        _kv(args.around, "--around"),
        _kv(args.span, "--span"),
    )
    names = {n for _, a, b in pairs for n in (a, b)}
    link_of = {c["name"]: c["link"] for c in spec.capsules}
    poses = kin.poses(qs, sorted({link_of[n] for n in names}))
    return spec, pairs, kin, qs, capsules_world(spec, poses, names), poses


def _emit(lines: list[str], out: pathlib.Path | None) -> None:
    text = "\n".join(lines) + "\n"
    sys.stdout.write(text)
    if out is not None:
        out.write_text(text)


# ── reach ────────────────────────────────────────────────────────────────────


def cmd_reach(args: argparse.Namespace) -> int:
    spec, pairs, _, _, world, _ = _setup(args)
    thr = args.threshold or [0.0, 0.02]
    lines = [f"{args.samples} samples, seed {args.seed}; fraction of samples with distance < t"]
    lines.append("group  pair  min[m]  " + "  ".join(f"<{t:g}" for t in thr))
    for label, a, b in pairs:
        d = pair_distances(world, a, b)
        fr = "  ".join(f"{float((d < t).mean()):.4f}" for t in thr)
        lines.append(f"{label}  {a}~{b}  {float(d.min()):+.4f}  {fr}")
    _emit(lines, args.out)
    return 0


# ── error ────────────────────────────────────────────────────────────────────


def _coal_hull(coal, verts: np.ndarray):
    # The hull comes from scipy: the coal python binding is built without qhull, so its
    # own convex-hull builder is not available.
    from scipy.spatial import ConvexHull

    hull = ConvexHull(verts)
    index = {int(o): i for i, o in enumerate(hull.vertices)}
    vs = coal.StdVec_Vec3s()
    for p in verts[hull.vertices]:
        vs.append(p)
    tris = coal.StdVec_Triangle()
    for s in hull.simplices:
        tris.append(coal.Triangle(index[int(s[0])], index[int(s[1])], index[int(s[2])]))
    return coal.Convex(vs, tris)


def cmd_error(args: argparse.Namespace) -> int:
    try:
        import coal
    except ImportError:
        print("error: the `error` subcommand needs the `coal` python module", file=sys.stderr)
        return 2
    spec, pairs, _, _, world, poses = _setup(args)
    root = load_urdf(args.urdf)
    roots = _roots(args.mesh_root)
    link_of = {c["name"]: c["link"] for c in spec.capsules}
    hulls: dict[str, object] = {}
    notes: list[str] = []
    for link in sorted({link_of[n] for _, a, b in pairs for n in (a, b)}):
        v, why = link_vertices(root, link, roots)
        if v is None:
            notes.append(f"{link}: no hull ({why})")
            continue
        src = link_meshes_source(root, link)[1]
        if src == "visual":
            notes.append(f"{link}: no collision mesh, hull from the visual mesh")
        hulls[link] = _coal_hull(coal, v)
    lo, hi = args.band
    req = coal.DistanceRequest()
    req.enable_signed_distance = True
    lines = [*notes, f"oracle band [{lo:g}, {hi:g}] m; e = capsule distance - hull distance"]
    lines.append("group  pair  n_band  p1  p5  p50  p95  p99  missed_overlap")
    for label, a, b in pairs:
        la, lb = link_of[a], link_of[b]
        if la not in hulls or lb not in hulls:
            lines.append(f"{label}  {a}~{b}  SKIP (no hull)")
            continue
        cap = pair_distances(world, a, b)
        ora = np.empty(len(cap))
        for i in range(len(cap)):
            tfs = []
            for link in (la, lb):
                tf = coal.Transform3s()
                tf.setRotation(poses[link][0][i])
                tf.setTranslation(poses[link][1][i])
                tfs.append(tf)
            res = coal.DistanceResult()
            coal.distance(hulls[la], tfs[0], hulls[lb], tfs[1], req, res)
            ora[i] = res.min_distance
        band = (ora >= lo) & (ora <= hi)
        err = (cap - ora)[band]
        pct = (
            "  ".join(f"{x:+.4f}" for x in np.percentile(err, [1, 5, 50, 95, 99]))
            if err.size
            else "-  -  -  -  -"
        )
        pen = ora < 0.0
        missed = f"{float(((cap > 0.005) & pen).sum() / pen.sum()):.4f}" if pen.any() else "-"
        lines.append(f"{label}  {a}~{b}  {int(band.sum())}  {pct}  {missed}")
    _emit(lines, args.out)
    return 0


# ── view ─────────────────────────────────────────────────────────────────────

# view: (horizontal axis, vertical axis, depth axis, depth sign, mirrored horizontal)
_VIEWS = {
    "front": (1, 2, 0, +1, True),
    "side": (0, 2, 1, -1, False),
    "top": (0, 1, 2, +1, False),
}
_FAMILIES = ("Blues", "Oranges", "Greens", "Purples", "Reds", "Greys")


def _stadium(a2: np.ndarray, b2: np.ndarray, r: float, n: int = 48) -> np.ndarray:
    from scipy.spatial import ConvexHull

    ang = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    circ = np.c_[np.cos(ang), np.sin(ang)] * r
    if np.linalg.norm(a2 - b2) < 1e-9:
        return a2 + circ
    pts = np.vstack([a2 + circ, b2 + circ])
    return pts[ConvexHull(pts).vertices]


def _robot_triangles(
    root: ET.Element, kin: Kinematics, q: np.ndarray, roots: dict, max_tris: int
) -> tuple[np.ndarray, np.ndarray]:
    """World triangles (K × 3 × 3) of every link mesh, and their light shade."""
    light = np.array([0.4, -0.5, 0.75])
    light /= np.linalg.norm(light)
    tris, shade = [], []
    links = [e.get("name") for e in root.iter("link") if e.get("name")]
    kin.pin.framesForwardKinematics(kin.model, kin.data, q)
    for link in links:
        t, _ = link_triangles(root, link, roots)
        if t is None or kin.model.getFrameId(link) >= kin.model.nframes:
            continue
        if len(t) > max_tris:
            t = t[np.linspace(0, len(t) - 1, max_tris).astype(int)]
        pose = kin.data.oMf[kin.model.getFrameId(link)]
        w = t @ pose.rotation.T + pose.translation
        n = np.cross(w[:, 1] - w[:, 0], w[:, 2] - w[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        tris.append(w)
        shade.append(np.abs(n @ light))
    if not tris:
        return np.empty((0, 3, 3)), np.empty(0)
    return np.concatenate(tris), np.concatenate(shade)


def cmd_view(args: argparse.Namespace) -> int:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.collections import PolyCollection
    except ImportError:
        print("error: the `view` subcommand needs matplotlib", file=sys.stderr)
        return 2
    spec = load_spec(args.capsules)
    kin = Kinematics(args.urdf)
    root = load_urdf(args.urdf)
    q = kin.config(_kv(args.q, "--q"))
    q1 = q[None, :]
    # Which capsules to draw, in which colour family: base ones first.
    drawn: dict[str, tuple[str, int]] = {}
    families = {"base": 0}
    base_names = [n for p in spec.pairs for n in p] + spec.balls
    wanted = list(spec.groups) if not args.groups else args.groups
    for g in wanted:
        if g not in spec.groups:
            raise SpecError(f"pair group '{g}' is not in the spec")
        families[g] = len(families)
    members: list[tuple[str, str]] = [("base", n) for n in base_names]
    for g in wanted:
        members += [(g, n) for p in spec.groups[g] for n in p]
    if not args.groups and not spec.groups and not members:
        members = [("base", n) for n in spec.names()]
    for g, n in members:
        drawn.setdefault(n, (g, len(drawn)))
    by_name = {c["name"]: c for c in spec.capsules}
    poses = kin.poses(q1, sorted({by_name[n]["link"] for n in drawn}))
    world = capsules_world(spec, poses, set(drawn))
    colour: dict[str, tuple] = {}
    counts: dict[str, int] = {}
    for n, (g, _) in drawn.items():
        counts[g] = counts.get(g, 0) + 1
        cmap = plt.get_cmap(_FAMILIES[families[g] % len(_FAMILIES)])
        colour[n] = cmap(0.45 + 0.1 * (counts[g] % 5))
    tris, shade = _robot_triangles(root, kin, q, _roots(args.mesh_root), args.max_tris)
    box = None if args.box is None else (np.array(args.box[:3]), np.array(args.box[3:]))
    segs = []
    if args.annotate:
        every = [("base", a, b) for a, b in spec.pairs]
        every += [(g, a, b) for g in wanted for a, b in spec.groups[g]]
        for _label, a, b in every:
            if a in world and b in world:
                d, c1, c2 = segment_segment(world[a][0], world[a][1], world[b][0], world[b][1])
                gap = float(d[0]) - world[a][2] - world[b][2]
                segs.append((c1[0], c2[0], gap))
    fig, axs = plt.subplots(1, len(args.views), figsize=(7 * len(args.views), 9), squeeze=False)
    for ax, view in zip(axs[0], args.views, strict=True):
        h, v, dp, sg, mirror = _VIEWS[view]

        def proj(p: np.ndarray, mirror: bool = mirror, h: int = h, v: int = v) -> np.ndarray:
            out = np.asarray(p)[..., [h, v]].copy()
            if mirror:
                out[..., 0] *= -1.0
            return out

        sel = np.ones(len(tris), bool)
        if box is not None and len(tris):
            cen = tris.mean(1)
            sel = np.all((cen >= box[0]) & (cen <= box[1]), axis=1)
        if sel.any():
            order = np.argsort(sg * tris[sel][:, :, dp].mean(1))
            g = shade[sel][order]
            rgb = np.repeat((0.35 + 0.55 * g)[:, None], 3, 1)
            ax.add_collection(PolyCollection(proj(tris[sel][order]), facecolors=rgb, lw=0))
        for n, (p0, p1, r) in world.items():
            a, b = p0[0], p1[0]
            if box is not None and not np.all(
                ((a + b) / 2 >= box[0] - r) & ((a + b) / 2 <= box[1] + r)
            ):
                continue
            poly = _stadium(proj(a), proj(b), r)
            ax.fill(poly[:, 0], poly[:, 1], color=colour[n], alpha=0.3, lw=0)
            ax.plot(*np.vstack([poly, poly[:1]]).T, color=colour[n], lw=1.4)
            mid = proj((a + b) / 2)
            ax.text(
                *mid,
                n,
                fontsize=6,
                ha="center",
                va="center",
                bbox={"boxstyle": "round,pad=0.1", "fc": colour[n], "alpha": 0.6, "lw": 0},
            )
        for c1, c2, gap in segs:
            col = plt.get_cmap("RdYlGn")(min(max(gap / 0.1, 0.0), 1.0))
            p, qq = proj(c1), proj(c2)
            ax.plot([p[0], qq[0]], [p[1], qq[1]], color=col, lw=2)
            ax.text(*(p + qq) / 2, f"{gap * 1000:.0f} mm", fontsize=6)
        ax.set_aspect("equal")
        ax.autoscale_view()
        ax.set_title(view, fontsize=9)
        ax.grid(alpha=0.2)
        ax.tick_params(labelsize=6)
    fig.suptitle("gray: link meshes; coloured: capsules by group " + ", ".join(sorted(counts)))
    fig.tight_layout()
    fig.savefig(args.out, dpi=args.dpi)
    plt.close(fig)
    print(f"wrote {args.out}")
    return 0


# ── CLI ──────────────────────────────────────────────────────────────────────


def _add_sampling(p: argparse.ArgumentParser, samples: int) -> None:
    p.add_argument("--urdf", type=pathlib.Path, required=True)
    p.add_argument("--capsules", type=pathlib.Path, required=True)
    p.add_argument(
        "--groups", nargs="+", metavar="GROUP", help="pair groups (default: base pairs)"
    )
    p.add_argument("--samples", type=int, default=samples)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--around", nargs="+", metavar="JOINT=VAL", help="narrow to VAL ± --span")
    p.add_argument("--span", nargs="+", metavar="JOINT=HALFWIDTH", help="half width [rad | m]")
    p.add_argument("--out", type=pathlib.Path, help="also write the report here")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="command", required=True)

    fit = sub.add_parser("fit", help="draft capsules from the links' meshes")
    fit.add_argument("--urdf", type=pathlib.Path, required=True)
    fit.add_argument("--links", nargs="+", required=True, help="link names, one capsule each")
    fit.add_argument("--mesh-root", action="append", metavar="PKG=DIR")
    fit.add_argument("--tighten", action="store_true", help="shrink the ends while contained")
    fit.add_argument("--inflate", type=float, default=0.0, help="added to every radius [m]")
    fit.add_argument("--strict", action="store_true", help="exit 1 when a link has no mesh")
    fit.add_argument("--out", type=pathlib.Path, help="write the YAML here (default: stdout)")
    fit.set_defaults(func=cmd_fit)

    check = sub.add_parser("check", help="every capsule contains its link's mesh vertices")
    check.add_argument("--urdf", type=pathlib.Path, required=True)
    check.add_argument("--capsules", type=pathlib.Path, required=True)
    check.add_argument("--mesh-root", action="append", metavar="PKG=DIR")
    check.add_argument("--tol", type=float, default=1e-3, help="allowed excess [m]")
    check.set_defaults(func=cmd_check)

    reach = sub.add_parser("reach", help="how often sampled poses bring a pair close")
    _add_sampling(reach, 20000)
    reach.add_argument("--threshold", type=float, nargs="+", metavar="M", help="default 0 0.02")
    reach.set_defaults(func=cmd_reach)

    error = sub.add_parser("error", help="capsule distance error against hull meshes (coal)")
    _add_sampling(error, 500)
    error.add_argument("--mesh-root", action="append", metavar="PKG=DIR")
    error.add_argument("--band", type=float, nargs=2, default=[0.0, 0.03], metavar=("LO", "HI"))
    error.set_defaults(func=cmd_error)

    view = sub.add_parser("view", help="orthographic X-ray PNG of meshes and capsules")
    view.add_argument("--urdf", type=pathlib.Path, required=True)
    view.add_argument("--capsules", type=pathlib.Path, required=True)
    view.add_argument("--groups", nargs="+", metavar="GROUP", help="pair groups to draw")
    view.add_argument("--mesh-root", action="append", metavar="PKG=DIR")
    view.add_argument("--q", nargs="+", metavar="JOINT=VAL", help="pose (default: neutral)")
    view.add_argument("--views", nargs="+", choices=sorted(_VIEWS), default=["front", "side"])
    view.add_argument("--box", type=float, nargs=6, metavar=("X0", "Y0", "Z0", "X1", "Y1", "Z1"))
    view.add_argument("--annotate", action="store_true", help="closest-point segment per pair")
    view.add_argument("--max-tris", type=int, default=20000, help="per-mesh triangle cap")
    view.add_argument("--dpi", type=int, default=150)
    view.add_argument("--out", type=pathlib.Path, default=pathlib.Path("capsules_view.png"))
    view.set_defaults(func=cmd_view)

    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except SpecError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
