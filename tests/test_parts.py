"""Every printed part builds, is one closed solid and has the expected size."""

import csv
from collections import Counter
from pathlib import Path

import castiron
import numpy as np
import pytest
import trimesh
from cadbuildr.stdlib.fasteners import Fastener, HexStandoff
from cadbuildr.vendors.robotis import IdlerCap, ServoHorn, ServoScrew
from cadbuildr.vendors.robotis.dims import SCREWS
from cadbuildr.vendors.waveshare import BusServoAdapter

import koch
from koch import dims
from koch._geom import Printed

ROOT = Path(__file__).parents[1]

SIZES = [
    (koch.ElbowToWrist, (42.0, 22.0, 28.0)),
    (koch.ElbowToWristExtension, (35.0, 90.09, 23.0)),
    (koch.FollowerShoulderToElbow, (44.0, 132.0, 26.0)),
    (koch.LeaderShoulderToElbow, (35.0, 120.0, 15.53)),
    (koch.FollowerBase, (158.5, 80.0, 9.0)),
    (koch.FollowerShoulderRotation, (40.0, 52.5, 10.9)),
    (koch.LeaderBase, (93.0, 36.0, 11.0)),
    (koch.LeaderPlatform, (93.0, 42.0, 50.0)),
    (koch.FollowerGripperStatic, (37.75, 29.5, 68.87)),
    (koch.FollowerGripperMoving, (21.0, 35.5, 63.95)),
    (koch.LeaderGripperHandle, (27.0, 44.5, 75.0)),
    (koch.LeaderGripperTrigger, (23.0, 28.0, 50.0)),
]


def mesh(part):
    bodies = [
        trimesh.Trimesh(np.reshape(d["vertices"], (-1, 3)), np.reshape(d["triangles"], (-1, 3)))
        for d in castiron.compile_meshes(part)
    ]
    assert len(bodies) == 1
    return bodies[0]


def solid(part):
    m = mesh(part)
    assert m.is_watertight and m.body_count == 1
    return m


@pytest.mark.parametrize("make,size", SIZES, ids=lambda v: getattr(v, "__name__", ""))
def test_builds_closed_and_sized(make, size):
    assert tuple(solid(make()).extents) == pytest.approx(size, abs=0.15)


@pytest.mark.parametrize(
    "make,length",
    [(koch.ElbowToWristExtension, 77.976), (koch.FollowerShoulderToElbow, 100.3), (koch.LeaderShoulderToElbow, 92.5)],
    ids=lambda v: getattr(v, "__name__", ""),
)
@pytest.mark.parametrize("more", (-5.0, 40.0))
def test_longer_links(make, length, more):
    standard = next(size for part, size in SIZES if part is make)
    got = solid(make(length=length + more)).extents
    want = [s + more * (i == 1) for i, s in enumerate(standard)]
    assert tuple(got) == pytest.approx(tuple(want), abs=0.15)


@pytest.mark.parametrize(
    "make,args,axis,more",
    [
        (koch.LeaderPlatform, {"height": 70.0}, 2, 20.0),
        (koch.LeaderGripperHandle, {"grip": 60.0}, 2, 10.0),
        (koch.LeaderGripperTrigger, {"length": 50.0}, 2, 10.0),
        (koch.FollowerGripperStatic, {"reach": 46.87}, 2, 10.0),
        (koch.FollowerGripperMoving, {"reach": 65.67}, 2, 10.0),
    ],
    ids=lambda v: getattr(v, "__name__", ""),
)
def test_other_lengths(make, args, axis, more):
    standard = next(size for part, size in SIZES if part is make)
    assert solid(make(**args)).extents[axis] == pytest.approx(standard[axis] + more, abs=0.15)


def test_mating_holes_share_positions():
    """The platform's holes are the base's: the same rectangle about the same centre."""
    for servo in (dims.XL330, dims.XL430):
        radii = {round(float(np.hypot(*h)), 6) for h in servo.horn_holes}
        assert radii == {servo.horn_circle / 2}
    base, platform = koch.LeaderBase, koch.LeaderPlatform
    assert (base.PLATE[0] + base.PLATE[1]) / 2 == base.PLATFORM_X
    assert base.PLATE[1] - base.PLATE[0] == platform.LENGTH


def test_bom_names_every_class():
    rows = list(csv.DictReader(open(ROOT / "bom/bom.csv")))
    made = {r["notes"].split(";")[0]: int(r["quantity"]) for r in rows if r["make"] == "make"}
    assert set(made) == {make.__name__ for make, _ in SIZES}
    assert sum(made.values()) == 14


def test_bom_counts_the_bought_parts_of_the_arms():
    placed = Counter()
    for arm in (koch.FollowerArm(cables=False), koch.LeaderArm(cables=False)):
        for c in arm.components:
            part = c._source_component
            if isinstance(part, (Printed, ServoHorn, IdlerCap)):
                continue  # a horn comes on its servo, a cap in its idler wheel
            if isinstance(part, Fastener) and not isinstance(part, ServoScrew):
                placed[f"{type(part).__name__} {part.size}x{part.length:g}"] += 1
            else:
                placed[getattr(part, "designation", None) or getattr(part, "sku", None) or type(part).__name__] += 1
    rows = list(csv.DictReader(open(ROOT / "bom/bom.csv")))
    numbers = {r["part_number"]: int(r["quantity"]) for r in rows if r["part_number"]}
    listed = {r["description"]: int(r["quantity"]) for r in rows}
    for number in ("XL430-W250-T", "XL330-M288-T", "XL330-M077-T", "FPX330-S101", "HN11-I101", *SCREWS):
        assert placed.pop(number, 0) == numbers.get(number, 0), number
    assert placed.pop("X330-IDLER") == 6 <= 4 * numbers["FPX330-H101"]
    assert placed.pop("StepDownModule") == numbers["EP-JY-DC5"]
    assert placed.pop("BusServoAdapter") == numbers["BUS-SERVO-ADAPTER-A"]
    assert placed.pop("HexNut") == listed["Hex nut M2"]
    assert placed.pop("HexStandoff") == listed["Hex spacer M2.5x8, female to female"]
    for kind, name in (("PanHeadScrew", "Pan head screw"), ("CountersunkSlottedScrew", "Countersunk slotted screw")):
        for key in [k for k in placed if k.startswith(kind)]:
            assert placed.pop(key) == listed[key.replace(kind, name)], key
    assert not placed


def test_the_screws_that_come_with_servos_and_sets_are_enough():
    """Packing lists of ROBOTIS: screws in each servo box and frame set."""
    rows = {r["part_number"]: int(r["quantity"]) for r in csv.DictReader(open(ROOT / "bom/bom.csv")) if r["part_number"]}
    small, large, hinge, idler = rows["XL330-M288-T"] + rows["XL330-M077-T"], rows["XL430-W250-T"], rows["FPX330-H101"], rows["HN11-I101"]
    assert rows["PHS M2x6 TAP"] <= 6 * small
    assert rows["PHS M2x8 TAP"] <= 10 * small
    assert rows["PHS M2x4 TAP"] <= 36 * hinge
    assert rows["PHS M2x4"] <= 20 * hinge
    assert rows["PHS M2x5"] <= 5 * large + 5 * idler
    assert rows["BHS M2.6x6 TAP"] <= 8 * hinge
    assert rows["BHS M2.6x8 TAP"] == small and rows["FHS M2.6x8 TAP"] == large


def test_board_pockets_take_the_board_and_its_spacers():
    board = BusServoAdapter()
    at = [tuple(board.board.anchor(f"mount_{k}").frame.position)[:2] for k in range(1, 5)]
    assert at == [pytest.approx(p) for p in dims.grid(dims.BOARD_HOLES)]
    assert HexStandoff("M2.5", 8).waf == dims.BOARD_NUT
