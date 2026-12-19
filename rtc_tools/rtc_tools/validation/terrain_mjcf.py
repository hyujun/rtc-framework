"""Write a copy of an MJCF whose floor is not flat: tilted, stepped, or a grid of
random heights.

An evaluation on unknown terrain wants a plant that differs from the shipped
one in its floor and in nothing else: the same robot, the same gravity, the
same contact parameters. This writes such a copy from a terrain SPEC and
answers, for the same spec, how high the terrain is at a point
(:func:`height_at`) — the evaluation's ground truth, so a metric never has to
ask the simulator where the floor was.

The floor is the plane geom named ``--floor`` (a direct child of the
worldbody, not rotated). Heights are relative to it. Gravity is never touched:
a slope is the floor tilted, not the world.

SPEC is ``KIND`` or ``KIND:key=value,key=value`` (lengths [m], angles [deg]):

``flat``
    The copy as it is (the baseline: it compiles to the source's model).
``tilt:pitch=P,roll=R[,pivot=X/Y]``
    The floor plane through the pivot (default 0/0) with the slopes
    ``dz/dx = tan P`` and ``dz/dy = tan R`` — ``pitch > 0`` rises along +x,
    ``roll > 0`` rises along +y.
``tilt:pitch=P,roll=R,from=X[,length=L][,width=W]``
    A level start zone, then the slope: the terrain is 0 before the line
    ``x = X`` and ``(x − X) tan P + y tan R`` from it on (not with ``pivot``).
    With a roll the line is a kerb of ``|y tan R|``. Built from two boxes, a
    level one before the line and a tilted one after it (each L long and W
    wide, default 40 m), with the floor plane lowered out of reach
    (``FLOOR_DROP_M``): :func:`height_at` describes the terrain on the boxes.
``step:x0=X,h=H[,yaw=A][,length=L][,width=W]``
    One step of height H (a plateau): the terrain is 0 before the line at
    distance X along the heading ``yaw`` (default 0 = +x) and H from it on.
    ``H > 0`` is a box put on the floor; ``H < 0`` lowers the floor and leaves a
    platform at the old height before the line. The box / platform is L long
    and W wide (default 40 m each, centred on the heading through the origin):
    :func:`height_at` describes the terrain inside it.
``grid:cell=C,amp=A,seed=S,x=LO/HI,y=LO/HI[,clear=R]``
    Square tiles of side C over the rectangle, each at its own height drawn
    uniformly from [0, A] (``random.Random(S)``, row by row, so a seed names
    one terrain). A tile that reaches within R (default 0) of the origin keeps
    height 0: the start zone.
``objects:n=N,h=H,size=SX/SY,x=LO/HI,y=LO/HI,seed=S[,yaw=A]``
    N small boxes, each SX long (along the heading ``yaw``, default 0 = +x),
    SY wide and H high, put on the floor with their centres drawn uniformly
    from the rectangle (``random.Random(S)``, x then y per box, so a seed
    names one terrain; ``LO == HI`` pins that coordinate). Boxes may overlap.
    Smaller than a sole, they are what a foot steps on in part: an object on
    the path, not a step.

Added geoms are children of the worldbody, named ``terrain_<i>``, and carry the
floor's contact attributes, so a contact sensor that counts contacts with the
world sees them as it sees the floor.

``joints`` (``--joints FILE``, YAML ``{joint: {frictionloss: F, damping: D}}``)
also sets those attributes on the named hinge / slide joints of the copy — a
plant whose joints carry more friction than the shipped one, for an evaluation
of what a joint-torque reading makes of it. The values are absolute (N·m,
N·m·s/rad; a joint's class default is overridden, not added to), finite and
≥ 0; a joint the source does not have exactly once, or one with more than one
degree of freedom, is refused. The copy still differs from the source in
nothing else: the floor and those joints.

The copy can be written anywhere: its asset directories are made absolute. A
source with ``<include>`` is refused (its relative paths would not survive).
Generated models are run artefacts — write them into the run's output
directory, never beside the source and never under version control.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import math
import random
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

KINDS = ("flat", "tilt", "step", "grid", "objects")
# The floor attributes an added geom copies: what a contact with it depends on
# and how it is drawn.
CONTACT_ATTRIBUTES = (
    "contype",
    "conaffinity",
    "condim",
    "friction",
    "solref",
    "solimp",
    "solmix",
    "priority",
    "margin",
    "gap",
    "group",
    "material",
    "rgba",
    "class",
)
ORIENTATION_ATTRIBUTES = ("quat", "euler", "axisangle", "xyaxes", "zaxis")
ASSET_DIRECTORIES = ("meshdir", "texturedir", "assetdir")
# How far an added box reaches below the floor [m]: no thin shell at the floor's height.
BOX_FOOT_M = 0.05
# How far a spec that builds the whole terrain from boxes lowers the floor plane [m].
FLOOR_DROP_M = 50.0
GEOM_PREFIX = "terrain_"
# The joint attributes ``joints`` may set, and the compiled fields they land in.
JOINT_ATTRIBUTES = ("frictionloss", "damping")
JOINT_FIELDS = {"frictionloss": "dof_frictionloss", "damping": "dof_damping"}

_KEYS: dict[str, tuple[tuple[str, ...], tuple[str, ...]]] = {
    # kind: (required, optional)
    "flat": ((), ()),
    "tilt": ((), ("pitch", "roll", "pivot", "from", "length", "width")),
    "step": (("x0", "h"), ("yaw", "length", "width")),
    "grid": (("cell", "amp", "seed", "x", "y"), ("clear",)),
    "objects": (("n", "h", "size", "x", "y", "seed"), ("yaw",)),
}


@dataclass(frozen=True)
class Terrain:
    """A parsed terrain spec (module docstring). Angles in radians here."""

    kind: str
    text: str = "flat"  # the spec as given
    pitch: float = 0.0
    roll: float = 0.0
    pivot: tuple[float, float] = (0.0, 0.0)
    start: float | None = None  # tilt's `from`: the line the slope starts at
    x0: float = 0.0
    h: float = 0.0
    yaw: float = 0.0
    length: float = 40.0
    width: float = 40.0
    cell: float = 0.0
    amp: float = 0.0
    seed: int = 0
    x: tuple[float, float] = (0.0, 0.0)
    y: tuple[float, float] = (0.0, 0.0)
    clear: float = 0.0
    # grid only: heights[i][j] of the tile at column i (x), row j (y)
    heights: tuple[tuple[float, ...], ...] = field(default=(), repr=False)
    # objects only: how many, their footprint (along, across the heading) and
    # the drawn centres
    n: int = 0
    size: tuple[float, float] = (0.0, 0.0)
    centres: tuple[tuple[float, float], ...] = field(default=(), repr=False)

    @property
    def is_flat(self) -> bool:
        """Whether the terrain is the source's own floor everywhere."""
        if self.kind == "tilt":
            return self.pitch == 0.0 and self.roll == 0.0
        if self.kind == "step":
            return self.h == 0.0
        if self.kind == "grid":
            return all(h == 0.0 for col in self.heights for h in col)
        # objects: never (parse_spec refuses h <= 0 and n < 1)
        return self.kind != "objects"


def _number(key: str, value: str) -> float:
    try:
        number = float(value)
    except ValueError:
        raise ValueError(f"{key}={value}: not a number") from None
    if not math.isfinite(number):
        raise ValueError(f"{key}={value}: not finite")
    return number


def _pair(key: str, value: str) -> tuple[float, float]:
    parts = value.split("/")
    if len(parts) != 2:
        raise ValueError(f"{key}={value}: expected A/B")
    return _number(key, parts[0]), _number(key, parts[1])


def _grid_heights(
    cell: float,
    amp: float,
    seed: int,
    x: tuple[float, float],
    y: tuple[float, float],
    clear: float,
) -> tuple[tuple[float, ...], ...]:
    nx = max(1, math.ceil((x[1] - x[0]) / cell - 1e-9))
    ny = max(1, math.ceil((y[1] - y[0]) / cell - 1e-9))
    rng = random.Random(seed)
    columns = []
    for i in range(nx):
        column = []
        for j in range(ny):
            height = rng.random() * amp  # drawn for every tile: `clear` moves no other tile
            lo_x, lo_y = x[0] + i * cell, y[0] + j * cell
            near_x = min(max(0.0, lo_x), lo_x + cell)
            near_y = min(max(0.0, lo_y), lo_y + cell)
            column.append(0.0 if math.hypot(near_x, near_y) < clear else height)
        columns.append(tuple(column))
    return tuple(columns)


def parse_spec(text: str) -> Terrain:
    """The terrain a spec names; ``ValueError`` for anything it does not understand."""
    kind, _, rest = text.strip().partition(":")
    if kind not in KINDS:
        raise ValueError(f"terrain {text!r}: the kind is one of {', '.join(KINDS)}")
    given: dict[str, str] = {}
    for item in filter(None, rest.split(",")):
        key, eq, value = item.partition("=")
        if not eq or not value:
            raise ValueError(f"terrain {text!r}: expected key=value, got {item!r}")
        if key in given:
            raise ValueError(f"terrain {text!r}: {key} given twice")
        given[key] = value
    required, optional = _KEYS[kind]
    unknown = sorted(set(given) - set(required) - set(optional))
    missing = [k for k in required if k not in given]
    if unknown or missing:
        raise ValueError(
            f"terrain {text!r}: "
            + "; ".join(
                part
                for part in (
                    f"unknown {', '.join(unknown)}" if unknown else "",
                    f"missing {', '.join(missing)}" if missing else "",
                )
                if part
            )
        )
    values: dict = {"kind": kind, "text": text.strip()}
    for key, value in given.items():
        if key in ("pivot", "x", "y", "size"):
            values[key] = _pair(key, value)
        elif key == "from":
            values["start"] = _number(key, value)
        elif key in ("pitch", "roll", "yaw"):
            values[key] = math.radians(_number(key, value))
        elif key in ("seed", "n"):
            if not value.lstrip("-").isdigit():
                raise ValueError(f"{key}={value}: not an integer")
            values[key] = int(value)
        else:
            values[key] = _number(key, value)
    if kind == "tilt":
        for key in ("pitch", "roll"):
            if abs(values.get(key, 0.0)) >= math.radians(45.0):
                raise ValueError(f"terrain {text!r}: |{key}| must be under 45 deg")
        if "start" in values and "pivot" in values:
            raise ValueError(f"terrain {text!r}: from and pivot do not go together")
        if "start" not in values and ("length" in values or "width" in values):
            raise ValueError(f"terrain {text!r}: length and width belong to from")
    if kind in ("step", "tilt") and not (
        values.get("length", 1.0) > 0.0 and values.get("width", 1.0) > 0.0
    ):
        raise ValueError(f"terrain {text!r}: length and width must be > 0")
    if kind == "grid":
        if not values["cell"] > 0.0:
            raise ValueError(f"terrain {text!r}: cell must be > 0")
        if values["amp"] < 0.0 or values.get("clear", 0.0) < 0.0:
            raise ValueError(f"terrain {text!r}: amp and clear must be >= 0")
        for key in ("x", "y"):
            if not values[key][0] < values[key][1]:
                raise ValueError(f"terrain {text!r}: {key} must be LO/HI with LO < HI")
        values["heights"] = _grid_heights(
            values["cell"],
            values["amp"],
            values["seed"],
            values["x"],
            values["y"],
            values.get("clear", 0.0),
        )
    if kind == "objects":
        if values["n"] < 1:
            raise ValueError(f"terrain {text!r}: n must be >= 1")
        if not values["h"] > 0.0:
            raise ValueError(f"terrain {text!r}: h must be > 0")
        if not (values["size"][0] > 0.0 and values["size"][1] > 0.0):
            raise ValueError(f"terrain {text!r}: size must be > 0")
        for key in ("x", "y"):
            if not values[key][0] <= values[key][1]:
                raise ValueError(f"terrain {text!r}: {key} must be LO/HI with LO <= HI")
        rng = random.Random(values["seed"])
        (x_lo, x_hi), (y_lo, y_hi) = values["x"], values["y"]
        values["centres"] = tuple(
            (x_lo + rng.random() * (x_hi - x_lo), y_lo + rng.random() * (y_hi - y_lo))
            for _ in range(values["n"])
        )
    return Terrain(**values)


def height_at(terrain: Terrain, x: float, y: float) -> float:
    """The terrain's height at (x, y) above the source's floor [m]."""
    if terrain.kind == "tilt" and terrain.start is not None:
        slope = (x - terrain.start) * math.tan(terrain.pitch) + y * math.tan(terrain.roll)
        if x == terrain.start:
            return max(0.0, slope)  # on the line: the higher of the two boxes
        return slope if x > terrain.start else 0.0
    if terrain.kind == "tilt":
        return (x - terrain.pivot[0]) * math.tan(terrain.pitch) + (
            y - terrain.pivot[1]
        ) * math.tan(terrain.roll)
    if terrain.kind == "step":
        along = x * math.cos(terrain.yaw) + y * math.sin(terrain.yaw)
        return terrain.h if along >= terrain.x0 else 0.0
    if terrain.kind == "grid":
        i = math.floor((x - terrain.x[0]) / terrain.cell)
        j = math.floor((y - terrain.y[0]) / terrain.cell)
        if 0 <= i < len(terrain.heights) and 0 <= j < len(terrain.heights[0]):
            return terrain.heights[i][j]
        return 0.0
    if terrain.kind == "objects":
        c, s = math.cos(terrain.yaw), math.sin(terrain.yaw)
        for cx, cy in terrain.centres:
            along = (x - cx) * c + (y - cy) * s
            across = -(x - cx) * s + (y - cy) * c
            if abs(along) <= 0.5 * terrain.size[0] and abs(across) <= 0.5 * terrain.size[1]:
                return terrain.h
        return 0.0
    return 0.0


def _floats(value: str | None, default: tuple[float, ...]) -> tuple[float, ...]:
    return default if value is None else tuple(float(v) for v in value.split())


def _fmt(values) -> str:
    return " ".join(repr(float(v)) for v in values)


def _find_floor(root: ET.Element, floor: str) -> tuple[ET.Element, ET.Element]:
    for world in root.findall("worldbody"):
        for geom in world.findall("geom"):
            if geom.get("name") == floor:
                if geom.get("type") != "plane":
                    raise ValueError(f"floor geom {floor!r} is not a plane")
                rotated = [a for a in ORIENTATION_ATTRIBUTES if geom.get(a) is not None]
                if rotated:
                    raise ValueError(f"floor geom {floor!r} is already rotated ({rotated[0]})")
                return world, geom
    raise ValueError(f"no plane geom {floor!r} directly under the worldbody")


def _absolute_assets(root: ET.Element, source_dir: Path) -> None:
    if next(root.iter("include"), None) is not None:
        raise ValueError("the source uses <include>: its relative paths would not survive a copy")
    compilers = root.findall("compiler")
    for compiler in compilers:
        for attribute in ASSET_DIRECTORIES:
            value = compiler.get(attribute)
            if value is not None and not Path(value).is_absolute():
                compiler.set(attribute, str((source_dir / value).resolve()))
    if any(c.get("assetdir") is not None for c in compilers):
        return
    for attribute in ("meshdir", "texturedir"):
        if not any(c.get(attribute) is not None for c in compilers):
            if not compilers:
                compilers = [ET.Element("compiler")]
                root.insert(0, compilers[0])
            compilers[0].set(attribute, str(source_dir.resolve()))


def load_joints(path: Path) -> dict[str, dict[str, float]]:
    """The ``joints`` mapping of a YAML (or JSON) file (module docstring), checked."""
    import yaml

    try:
        tree = yaml.safe_load(Path(path).read_text())
    except yaml.YAMLError as e:
        raise ValueError(f"{path}: {e}") from e
    if not isinstance(tree, dict) or not tree:
        raise ValueError(f"{path}: not a mapping of joint names")
    return check_joints(tree)


def check_joints(joints: dict) -> dict[str, dict[str, float]]:
    """`joints` as plain floats; ValueError on an unknown attribute or a bad value."""
    out: dict[str, dict[str, float]] = {}
    for name, attributes in joints.items():
        if not isinstance(attributes, dict) or not attributes:
            raise ValueError(f"joint {name!r}: not a mapping of {', '.join(JOINT_ATTRIBUTES)}")
        unknown = sorted(set(attributes) - set(JOINT_ATTRIBUTES))
        if unknown:
            raise ValueError(f"joint {name!r}: unknown attribute {unknown[0]!r}")
        values = {}
        for key, value in attributes.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"joint {name!r}: {key} is not a number")
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f"joint {name!r}: {key} must be finite and >= 0, got {value}")
            values[key] = float(value)
        out[str(name)] = values
    return out


def set_joints(root: ET.Element, joints: dict[str, dict[str, float]]) -> None:
    """Set `joints`' attributes on the model's joints of those names (absolute)."""
    found: dict[str, list[ET.Element]] = {}
    for joint in root.iter("joint"):
        name = joint.get("name")
        if name in joints:
            found.setdefault(name, []).append(joint)
    for name, attributes in joints.items():
        matches = found.get(name, [])
        if len(matches) != 1:
            raise ValueError(f"joint {name!r}: the source has it {len(matches)} times, not once")
        if matches[0].get("type", "hinge") not in ("hinge", "slide"):
            raise ValueError(f"joint {name!r}: not a hinge or slide joint")
        for key, value in attributes.items():
            matches[0].set(key, repr(value))


def _box(
    index: int, floor: ET.Element, centre: tuple[float, float], top: float, bottom: float,
    half: tuple[float, float], yaw: float = 0.0,
) -> ET.Element:  # fmt: skip
    geom = ET.Element("geom", {"name": f"{GEOM_PREFIX}{index}", "type": "box"})
    geom.set("size", _fmt((half[0], half[1], 0.5 * (top - bottom))))
    geom.set("pos", _fmt((centre[0], centre[1], 0.5 * (top + bottom))))
    if yaw != 0.0:
        geom.set("quat", _fmt((math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw))))
    for attribute in CONTACT_ATTRIBUTES:
        value = floor.get(attribute)
        if value is not None:
            geom.set(attribute, value)
    return geom


def apply(root: ET.Element, terrain: Terrain, floor: str = "floor") -> int:
    """Change the tree's floor into `terrain`; returns the number of geoms added."""
    world, plane = _find_floor(root, floor)
    if any((g.get("name") or "").startswith(GEOM_PREFIX) for g in root.iter("geom")):
        raise ValueError(f"the source already has {GEOM_PREFIX}* geoms: not a terrain's source")
    fx, fy, fz = _floats(plane.get("pos"), (0.0, 0.0, 0.0))
    boxes: list[ET.Element] = []
    if terrain.kind == "tilt" and terrain.start is not None and not terrain.is_flat:
        half = (0.5 * terrain.length, 0.5 * terrain.width)
        plane.set("pos", _fmt((fx, fy, fz - FLOOR_DROP_M)))
        boxes.append(_box(0, plane, (terrain.start - half[0], 0.0), fz, fz - BOX_FOOT_M, half))
        # The tilted box's frame: y' along the line x = start on the slope
        # (so its edge is that line), z' the slope's normal, x' = y' × z'.
        gx, gy = math.tan(terrain.pitch), math.tan(terrain.roll)
        ny = math.sqrt(1.0 + gy * gy)
        nn = math.sqrt(gx * gx + gy * gy + 1.0)
        ey = (0.0, 1.0 / ny, gy / ny)
        ez = (-gx / nn, -gy / nn, 1.0 / nn)
        ex = (
            ey[1] * ez[2] - ey[2] * ez[1],
            ey[2] * ez[0] - ey[0] * ez[2],
            ey[0] * ez[1] - ey[1] * ez[0],
        )
        slab = ET.Element("geom", {"name": f"{GEOM_PREFIX}1", "type": "box"})
        slab.set("size", _fmt((half[0], half[1], 0.5 * BOX_FOOT_M)))
        # The middle of the box's edge on the line is (start, 0, fz).
        slab.set(
            "pos",
            _fmt(
                (
                    terrain.start + half[0] * ex[0] - 0.5 * BOX_FOOT_M * ez[0],
                    half[0] * ex[1] - 0.5 * BOX_FOOT_M * ez[1],
                    fz + half[0] * ex[2] - 0.5 * BOX_FOOT_M * ez[2],
                )
            ),
        )
        slab.set("xyaxes", _fmt((*ex, *ey)))
        for attribute in CONTACT_ATTRIBUTES:
            value = plane.get(attribute)
            if value is not None:
                slab.set(attribute, value)
        boxes.append(slab)
    elif terrain.kind == "tilt" and not terrain.is_flat:
        # The plane's normal is its z axis: the shortest rotation taking +z to
        # the normal of z = tan(pitch) x + tan(roll) y.
        gx, gy = math.tan(terrain.pitch), math.tan(terrain.roll)
        norm = math.sqrt(gx * gx + gy * gy + 1.0)
        nx, ny, nz = -gx / norm, -gy / norm, 1.0 / norm
        w = math.sqrt(0.5 * (1.0 + nz))
        plane.set("quat", _fmt((w, -ny / (2.0 * w), nx / (2.0 * w), 0.0)))
        plane.set("pos", _fmt((terrain.pivot[0], terrain.pivot[1], fz)))
    elif terrain.kind == "step" and not terrain.is_flat:
        c, s = math.cos(terrain.yaw), math.sin(terrain.yaw)
        half = (0.5 * terrain.length, 0.5 * terrain.width)
        if terrain.h > 0.0:
            mid = terrain.x0 + half[0]
            boxes.append(
                _box(
                    0,
                    plane,
                    (mid * c, mid * s),
                    fz + terrain.h,
                    fz - BOX_FOOT_M,
                    half,
                    terrain.yaw,
                )
            )
        else:
            plane.set("pos", _fmt((fx, fy, fz + terrain.h)))
            mid = terrain.x0 - half[0]
            boxes.append(
                _box(
                    0,
                    plane,
                    (mid * c, mid * s),
                    fz,
                    fz + terrain.h - BOX_FOOT_M,
                    half,
                    terrain.yaw,
                )
            )
    elif terrain.kind == "grid":
        half = (0.5 * terrain.cell, 0.5 * terrain.cell)
        for i, column in enumerate(terrain.heights):
            for j, height in enumerate(column):
                if height > 0.0:
                    centre = (
                        terrain.x[0] + (i + 0.5) * terrain.cell,
                        terrain.y[0] + (j + 0.5) * terrain.cell,
                    )
                    boxes.append(
                        _box(len(boxes), plane, centre, fz + height, fz - BOX_FOOT_M, half)
                    )
    elif terrain.kind == "objects":
        half = (0.5 * terrain.size[0], 0.5 * terrain.size[1])
        for centre in terrain.centres:
            boxes.append(
                _box(len(boxes), plane, centre, fz + terrain.h, fz - BOX_FOOT_M, half, terrain.yaw)
            )
    at = list(world).index(plane) + 1
    for offset, box in enumerate(boxes):
        world.insert(at + offset, box)
    return len(boxes)


def generate(
    source: Path,
    out: Path,
    terrain: Terrain,
    floor: str = "floor",
    joints: dict[str, dict[str, float]] | None = None,
) -> dict:
    """Write `source` with `terrain` as its floor (and `joints` set, when given) to
    `out`; returns the copy's record (``spec``, ``floor``, ``geoms_added``,
    ``sha256``, and ``joints`` when given)."""
    if out.resolve() == source.resolve():
        raise ValueError("the copy would overwrite its source")
    joints = check_joints(joints) if joints else None
    tree = ET.parse(source)
    root = copy.deepcopy(tree.getroot())
    _absolute_assets(root, source.parent)
    added = apply(root, terrain, floor)
    if joints:
        set_joints(root, joints)
    what = f"the terrain {terrain.text}" + (f", {len(joints)} joints set" if joints else "")
    text = (
        f"<!-- {out.name}: {source.name} on {what} "
        "(rtc_tools terrain_mjcf); a run artefact, do not edit or commit -->\n"
        + ET.tostring(root, "unicode")
        + "\n"
    )
    out.write_text(text)
    record = {
        "spec": terrain.text,
        "floor": floor,
        "geoms_added": added,
        "sha256": hashlib.sha256(text.encode()).hexdigest(),
    }
    if joints:
        record["joints"] = {k: dict(v) for k, v in sorted(joints.items())}
    return record


# ── checks on the compiled model (need mujoco) ────────────────────────────


def compiled_differences(a: Path, b: Path) -> list[str]:
    """The numeric fields in which the two files' compiled models differ (names of
    ``MjModel`` arrays and ``opt`` fields); empty when they are the same model."""
    import mujoco
    import numpy as np

    ma, mb = mujoco.MjModel.from_xml_path(str(a)), mujoco.MjModel.from_xml_path(str(b))
    out = []
    for owner_a, owner_b, prefix in ((ma, mb, ""), (ma.opt, mb.opt, "opt.")):
        for name in dir(owner_a):
            if name.startswith("_"):
                continue
            va = getattr(owner_a, name)
            if isinstance(va, np.ndarray):
                vb = getattr(owner_b, name)
                if va.shape != vb.shape or not np.array_equal(va, vb, equal_nan=True):
                    out.append(prefix + name)
            elif isinstance(va, (int, float)) and not isinstance(va, bool):
                if va != getattr(owner_b, name):
                    out.append(prefix + name)
    return out


def compiled_joint_error(out: Path, joints: dict[str, dict[str, float]]) -> float:
    """The largest |compiled − asked| over `joints`' attributes in the copy `out`."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(out))
    worst = 0.0
    for name, attributes in joints.items():
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise ValueError(f"joint {name!r}: not in the compiled copy")
        dof = int(model.jnt_dofadr[jid])
        for key, value in attributes.items():
            got = float(getattr(model, JOINT_FIELDS[key])[dof])
            worst = max(worst, abs(got - value))
    return worst


def surface_height(model, x: float, y: float, floor: str = "floor") -> float:
    """The top of the compiled terrain at (x, y) [m, world]: the highest of the
    floor plane and the ``terrain_*`` boxes there, read off the compiled model
    (an independent reading of what :func:`generate` wrote)."""
    import mujoco
    import numpy as np

    best = -math.inf
    for g in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if name != floor and not name.startswith(GEOM_PREFIX):
            continue
        pos = model.geom_pos[g]
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, model.geom_quat[g])
        rot = rot.reshape(3, 3)
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            n = rot[:, 2]
            best = max(best, pos[2] - (n[0] * (x - pos[0]) + n[1] * (y - pos[1])) / n[2])
        elif model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            # The box's top face (its +z face, tilted or not) above (x, y).
            size, n = model.geom_size[g], rot[:, 2]
            top = pos + size[2] * n
            z = top[2] - (n[0] * (x - top[0]) + n[1] * (y - top[1])) / n[2]
            local = rot.T @ (np.array([x, y, z]) - pos)
            if abs(local[0]) <= size[0] + 1e-9 and abs(local[1]) <= size[1] + 1e-9:
                best = max(best, z)
    return best


def compiled_height_error(
    out: Path, source: Path, terrain: Terrain, points, floor: str = "floor"
) -> float:
    """The largest |compiled surface − (source floor + height_at)| over `points`
    ((x, y) pairs) [m]."""
    import mujoco

    made = mujoco.MjModel.from_xml_path(str(out))
    base = mujoco.MjModel.from_xml_path(str(source))
    worst = 0.0
    for x, y in points:
        want = surface_height(base, x, y, floor) + height_at(terrain, x, y)
        worst = max(worst, abs(surface_height(made, x, y, floor) - want))
    return worst


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        epilog="SPEC: flat | tilt:pitch=P,roll=R[,pivot=X/Y|,from=X] | step:x0=X,h=H[,yaw=A] | "
        "grid:cell=C,amp=A,seed=S,x=LO/HI,y=LO/HI[,clear=R]  (m, deg)",
    )
    p.add_argument("source", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--terrain", required=True, metavar="SPEC")
    p.add_argument("--floor", default="floor", help="the floor plane geom's name")
    p.add_argument(
        "--joints",
        type=Path,
        metavar="FILE",
        help="YAML {joint: {frictionloss: F, damping: D}} set on the copy's joints (absolute)",
    )
    args = p.parse_args(argv)
    try:
        joints = load_joints(args.joints) if args.joints is not None else None
        record = generate(args.source, args.out, parse_spec(args.terrain), args.floor, joints)
    except (ValueError, ET.ParseError, OSError) as exc:
        print(f"terrain_mjcf: {exc}", file=sys.stderr)
        return 2
    print(f"{args.out}: {record['spec']}, {record['geoms_added']} geoms added, {record['sha256']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
