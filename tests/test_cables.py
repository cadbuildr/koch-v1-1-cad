"""The cables of both arms: plugged in at both ends, as long as they are sold, clear of every part."""

import csv
from collections import Counter
from functools import lru_cache
from pathlib import Path

import castiron
import numpy as np
import pytest
from cadbuildr.electronics.cables.catalog import plug, section
from cadbuildr.foundation.interference import solid_overlap
from cadbuildr.foundation.interfaces.connect import spec_of

import koch
from koch import Pose
from koch import cables as wiring

ROOT = Path(__file__).parents[1]
ARMS = {"follower": koch.FollowerArm, "leader": koch.LeaderArm}
POSES = {
    "home": Pose(),
    "reach": Pose(lift=45, elbow=-35, wrist=-65, gripper=30),
    "pick": Pose(pan=-35, lift=30, elbow=-15, wrist=-15, gripper=12),
    "up": Pose(pan=25, lift=-10, elbow=-35, wrist=-50, gripper=40),
    "sideways": Pose(pan=-80, lift=20, elbow=-20, wrist=-40, roll=-45, gripper=15),
}
TOUCH = 0.6  # mm3
#: The plug stands with its back 3 to 4 mm from the table or from the next part, so the three
#: wires turn as they leave it. Every other bend keeps the radius of its cable.
SHORT_TURN = {"follower": {"BUS-PAN", "BUS-LIFT", "BUS-ROLL"}, "leader": {"BUS-ELBOW", "BUS-ROLL"}}

made = lru_cache(maxsize=4)(lambda arm, pose: ARMS[arm](pose))


@pytest.mark.parametrize("arm", ARMS)
def test_every_plug_fits_its_socket(arm):
    parts = {c.name.value: c._source_component for c in made(arm, Pose()).components}
    pins = {}
    for cable in ARMS[arm].CABLES:
        for tip in (cable.a, cable.b):
            if not isinstance(tip.port, str):
                continue
            port = spec_of(next(i for i in parts[tip.on].interfaces if i.anchor.name.value == tip.port))
            if tip.plug is None:
                assert port.kind == "screw-terminal" and tip.finish == "ferrule"
            elif tip.plug.startswith("dupont-m-"):
                n = plug(tip.plug).pins
                first = round(1 + tip.shift / 2.54 - (n - 1) / 2)
                taken = pins.setdefault((tip.on, tip.port), [])
                assert port.kind == "feetech-3p"
                taken += range(first, first + n)
            else:
                assert tip.plug == port.kind
                assert (tip.on, tip.port) not in pins, "two plugs in one socket"
                pins[tip.on, tip.port] = []
    for socket, taken in pins.items():
        assert taken == [] or sorted(taken) == [0, 1, 2], socket


@pytest.mark.parametrize("arm", ARMS)
def test_every_servo_is_on_the_bus(arm):
    parts = {c.name.value for c in made(arm, Pose()).components}
    wired = {tip.on for cable in ARMS[arm].CABLES for tip in (cable.a, cable.b) if tip.port in ("bus_a", "bus_b")}
    assert wired == {n for n in parts if n.endswith("_servo")} and len(wired) == 6


@pytest.mark.parametrize("arm,name", [(a, n) for a in ARMS for n in POSES])
def test_a_cable_keeps_its_length(arm, name):
    model = made(arm, POSES[name])
    assert model.short_cables == []
    for cable, run in zip(ARMS[arm].CABLES, model.harness.runs):
        if cable.length:
            plugs = sum(plug(t.plug).depth for t in (cable.a, cable.b) if t.plug)
            assert run.length + plugs == pytest.approx(cable.length, abs=1.5), run.name
            assert run.cut_length <= cable.length


@pytest.mark.parametrize("arm", ARMS)
def test_bends(arm):
    assert {f.code for f in made(arm, Pose()).harness.findings()} <= {"CBL-001"}  # bend radius
    assert {f.run for f in made(arm, Pose()).harness.findings()} <= SHORT_TURN[arm]


@pytest.mark.parametrize("arm", ARMS)
def test_no_cable_goes_through_a_part(arm):
    parts, cables = {}, {}
    for i, d in enumerate(castiron.compile_meshes(made(arm, Pose()))):
        mesh = np.reshape(d["vertices"], (-1, 3)), np.reshape(d["triangles"], (-1, 3))
        name = d["name"]
        ends = ("CABLE, {}", "CONNECTOR, {} ", "FERRULE, {} ")
        cable = next((c.name for c in ARMS[arm].CABLES if any(e.format(c.name) in name for e in ends)), None)
        (parts if cable is None else cables)[f"{name} {i}", cable] = mesh
    assert {cable for _, cable in cables} == {c.name for c in ARMS[arm].CABLES}
    found = {}
    for (a, run), (va, ta) in cables.items():
        for (b, other), (vb, tb) in [*parts.items(), *cables.items()]:
            if run == other or (other and a > b):
                continue
            if (np.minimum(va.max(0), vb.max(0)) - np.maximum(va.min(0), vb.min(0)) > 1e-3).all():
                volume = solid_overlap((va, ta), (vb, tb))[0]
                if volume > TOUCH:
                    found[a, b] = round(volume, 2)
    # the three wires leave the plug flat over the low edge of the tray; the cable is drawn round
    edge = {pair for pair, volume in found.items() if "BUS-LIFT" in pair[0] and pair[1].startswith("shoulder ") and volume < 4}
    assert {pair: volume for pair, volume in found.items() if pair not in edge} == {}


@pytest.mark.parametrize("arm", ARMS)
def test_how_far_the_base_turns_with_its_cables(arm):
    low, high = wiring.PAN_WITH_CABLES[arm]
    for pan in (low, high):
        assert not any(not reaches for _, reaches, _ in ARMS[arm](Pose(pan=pan)).cable_routes.values())
    if low > -180:
        for pan in (low - 5, high + 5):
            with pytest.warns(UserWarning, match="too short"):
                ARMS[arm](Pose(pan=pan))


@pytest.mark.parametrize("arm", ARMS)
def test_no_wire_ends_bare(arm):
    assert not [f for f in made(arm, Pose()).harness.findings() if f.code == "CBL-006"]


def test_arms_without_cables():
    for make in ARMS.values():
        with_cables, without = make(), make(cables=False)
        assert len(with_cables.components) == len(without.components) + 1


def test_bom_counts_the_cables():
    rows = {r["part_number"]: int(r["quantity"]) for r in csv.DictReader(open(ROOT / "bom/bom.csv")) if r["part_number"]}
    tails, bought = Counter(), Counter()
    for arm in ARMS:
        for cable, run in zip(ARMS[arm].CABLES, made(arm, Pose()).harness.runs):
            if cable.length is None:
                tails[section(cable.kind).name] += 1
            else:
                bought[run.section.pn_for(run.cut_length)] += 1
    assert bought and all(rows[number] == n for number, n in bought.items())
    listed = {r["description"]: int(r["quantity"]) for r in csv.DictReader(open(ROOT / "bom/bom.csv"))}
    assert tails == {"usb-c-cable": listed["USB-C cable"], "dc-power-cable": listed["5 V power supply"] + listed["12 V power supply"]}
