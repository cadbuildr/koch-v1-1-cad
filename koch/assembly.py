"""The two arms, joint by joint.

Parts and screws are fastened by the interfaces on their anchors, and the six servo horns
are the only joints, so ``FollowerArm(Pose(lift=30))`` moves the arm the way the real one
moves. The cables hang between their plugs in every pose; ``cables=False`` leaves them out.
A horn and an idler wheel turn with the part that is screwed to them. The leader and
the follower turn about the same axes in the same order: one pose fits both.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace

from cadbuildr.electronics import StepDownModule
from cadbuildr.foundation import Assembly, BoolParameter, RigidJoint
from cadbuildr.stdlib.fasteners import HexNut, HexStandoff, PanHeadScrew
from cadbuildr.vendors.robotis import DynamixelXServo, IdlerCap, IdlerWheel, ServoHorn, ServoScrew, SideFrame
from cadbuildr.vendors.waveshare import BusServoAdapter

from . import cables as wiring
from .bases import FollowerBase, FollowerShoulderRotation, LeaderBase, LeaderPlatform
from .dims import CASE_SCREW, SUNK_HORN_SCREW
from .grippers import FollowerGripperMoving, FollowerGripperStatic, LeaderGripperHandle, LeaderGripperTrigger
from .links import ElbowToWrist, ElbowToWristExtension, FollowerShoulderToElbow, LeaderShoulderToElbow


@dataclass(frozen=True)
class Pose:
    """Joint angles in degrees. All zero: upper arm upright, forearm level, gripper down."""

    pan: float = 0.0  # the whole arm, counter-clockwise from above
    lift: float = 0.0  # the upper arm, forwards
    elbow: float = 0.0  # the forearm, downwards
    wrist: float = 0.0  # the gripper, back towards the base
    roll: float = 0.0  # the gripper about its own axis
    gripper: float = 0.0  # opens the finger, or the trigger

    def turned(self, **joints):
        return replace(self, **joints)


JOINTS = tuple(f.name for f in fields(Pose))

#: Range of each joint in degrees, with the other joints at zero: how far it turns before two
#: parts touch, rounded inwards. ``scripts/ranges.py`` measures it. A full turn is where the
#: count stops, not a stop on the arm. It is measured without the cables, which
#: can stop an arm earlier.
FOLLOWER_LIMITS = {
    "pan": (-180, 180),
    "lift": (-38, 99),
    "elbow": (-105, 42),
    "wrist": (-180, 24),
    "roll": (-180, 180),
    "gripper": (-3, 106),
}
LEADER_LIMITS = {
    "pan": (-180, 180),
    "lift": (-44, 113),
    "elbow": (-101, 55),
    "wrist": (-180, 24),
    "roll": (-180, 180),
    "gripper": (-8, 55),
}


class _Arm(Assembly):
    LIMITS: dict = {}
    CABLES: tuple = ()
    SPACER = 8  # length of the board's spacers

    def _wire(self, name):
        """Every cable, hanging as it does in this pose."""
        self.cable_routes = wiring.routes(self, self.CABLES)
        self.harness = wiring.harness(self, self.CABLES, name)

    def _fasten(self, name, part, by, on, **joint):
        """Connect the interface ``by`` of the new ``part`` to the placed interface ``on``."""
        part.name.value = name
        self.connect(on, part.interface(by), **joint)
        return part

    def _screws(self, part, group, screw, name=None):
        """A screw in every hole of a group."""
        name = name or f"{part.name.value}_{group}"
        for k, hole in enumerate(part.group(group), 1):
            made = ServoScrew(screw) if isinstance(screw, str) else screw[0](*screw[1:], with_thread=False)
            self._fasten(f"{name}_screw_{k}", made, "head_seat", hole)

    def _board(self, base):
        """The servo board on its four spacers, screwed down from above."""
        spacers = [
            self._fasten(f"board_spacer_{k}", HexStandoff("M2.5", self.SPACER), "bottom", base.interface(f"spacer_{k}")) for k in range(1, 5)
        ]
        # by anchors: the library calls the board's 2.5 mm holes M2, and M2.5 fits the spacers
        board, screws = BusServoAdapter(), [PanHeadScrew("M2.5", 5, with_thread=False) for _ in range(4)]
        board.name.value = "servo_board"
        self.add_joint(RigidJoint(spacers[0].anchor("top"), board.anchor("mount_1_under"), flip=BoolParameter(value=True)))
        for k, screw in enumerate(screws, 1):
            screw.name.value = f"board_screw_{k}"
            self.add_joint(RigidJoint(board.anchor(f"mount_{k}"), screw.anchor("head_seat"), flip=BoolParameter(value=True)))

    def _turn(self, joint, name, part, servo, by="horn", screw=None, idler=None):
        """Screw ``part`` onto the horn of ``servo``, and onto its idler wheel: this is where
        the arm moves."""
        angle, (low, high) = getattr(self.pose, joint), self.LIMITS[joint]
        self._fasten(name, part, by, servo.interface("output"), angle=math.radians(angle), limits=(math.radians(low), math.radians(high)))
        motor = servo.name.value
        horn = self._fasten(f"{motor}_horn", ServoHorn(servo.size_class), "output", part.interface(by))
        self._fasten(f"{motor}_horn_centre_screw", ServoScrew(horn.screw), "head_seat", horn.interface("screw"))
        self._screws(part, by, screw or part.SCREWS[by])
        if idler:
            self._fasten(f"{motor}_idler", IdlerWheel(idler, cap=False), "output", part.interface("idler"))
            self._screws(part, "idler", part.SCREWS["idler"])
        return part

    def _servo(self, name, holder, by, number, seat="servo", screw=None, idler=None):
        """Screw a servo into its holder by the side ``by`` of its case, and the fixed middle
        of its idler wheel onto its back."""
        servo = self._fasten(name, DynamixelXServo(number, horn=False), by, holder.interface(seat))
        self._screws(holder, seat, screw or holder.SCREWS[seat])
        if f"{seat}_front" in getattr(holder, "SCREWS", {}):
            self._screws(holder, f"{seat}_front", holder.SCREWS[f"{seat}_front"])
        if servo.size_class == "XL430":  # the screws of its own case that stay in
            taken = {"case_rear": ("case_rear",), "case_left": ("1", "2")}[by]
            free = [h for face in ("case_front", "case_rear") for h in servo.group(face)]
            free = [h for h in free if not (h.group.value in taken or h.anchor.name.value[-1] in taken)]
            for k, hole in enumerate(free, 1):
                self._fasten(f"{name}_case_screw_{k}", ServoScrew("FHS M2.5x10"), "head_seat", hole)
        if idler:
            cap = IdlerCap(idler)
            cap.name.value = f"{name}_idler_cap"
            self.add_joint(RigidJoint(servo.anchor("idler"), cap.anchor("seat"), flip=BoolParameter(value=True)))
            self._fasten(f"{name}_idler_centre_screw", ServoScrew(cap.screw), "head_seat", cap.interface("screw"))
        return servo

    def _forearm(self, elbow_servo, number, forearm):
        """From the elbow to the servo that rolls the gripper: the same on both arms."""
        link = self._turn("elbow", "forearm", ElbowToWristExtension(forearm), elbow_servo, idler="X330-IDLER")
        servo = self._servo("wrist_servo", link, "case_end", number, idler="X330-IDLER")
        bracket = self._turn("wrist", "wrist_bracket", ElbowToWrist(), servo, idler="X330-IDLER")
        return self._servo("roll_servo", bracket, "case_rear", number)


class FollowerArm(_Arm):
    """The arm that does the work. ``upper`` and ``forearm`` are the lengths of its links."""

    LIMITS = FOLLOWER_LIMITS
    CABLES = wiring.FOLLOWER_CABLES

    def __init__(self, pose: Pose = Pose(), upper: float = 100.3, forearm: float = 77.976, cables: bool = True):
        self.pose = pose
        small, large = "XL330-M288-T", "XL430-W250-T"
        base = self.base = FollowerBase()
        base.name.value = "base"
        self.ground(base)
        self._board(base)
        reducer = StepDownModule("EP-JY-DC5")
        reducer.name.value = "voltage_reducer"
        self.add_joint(RigidJoint(base.anchor("converter"), reducer.anchor("bottom"), flip=BoolParameter(value=True)))
        pan = self._servo("pan_servo", base, "case_rear", large)
        shoulder = self._turn("pan", "shoulder", FollowerShoulderRotation(), pan)
        lift = self._servo("lift_servo", shoulder, "case_left", large, idler="HN11-I101")
        arm = self._turn("lift", "upper_arm", FollowerShoulderToElbow(upper), lift, idler="HN11-I101")
        elbow = self._servo("elbow_servo", arm, "case_end", small, idler="X330-IDLER")
        roll = self._forearm(elbow, small, forearm)
        finger = self._turn("roll", "fixed_finger", FollowerGripperStatic(), roll)
        grip = self._servo("gripper_servo", finger, "case_end", small, idler="X330-IDLER")
        self._turn("gripper", "moving_finger", FollowerGripperMoving(), grip, idler="X330-IDLER")
        if cables:
            self._wire("FOLLOWER CABLES")


class LeaderArm(_Arm):
    """The arm that is moved by hand. It stands on a platform of the given ``height``."""

    LIMITS = LEADER_LIMITS
    CABLES = wiring.LEADER_CABLES

    def __init__(
        self, pose: Pose = Pose(), upper: float = 92.5, forearm: float = 77.976, height: float = 50.0, cables: bool = True
    ):
        self.pose = pose
        small = "XL330-M077-T"
        platform = self.platform = LeaderPlatform(height)
        platform.name.value = "platform"
        self.ground(platform)
        base = self._fasten("base", LeaderBase(), "platform", platform.interface("base"))
        self._screws(base, "platform", base.SCREWS["platform"], name="platform")
        for k in range(1, 5):
            self._fasten(f"platform_nut_{k}", HexNut("M2", with_thread=False), "bottom", platform.interface(f"nut_{k}"))
        self._board(base)
        pan = self._servo("pan_servo", base, "case_rear", small)
        shoulder = self._turn("pan", "side_frame", SideFrame(), pan, by="horn_1", screw=SUNK_HORN_SCREW)
        lift = self._servo("lift_servo", shoulder, "case_left", small, seat="case", screw=CASE_SCREW, idler="X330-IDLER")
        arm = self._turn("lift", "upper_arm", LeaderShoulderToElbow(upper), lift, idler="X330-IDLER")
        elbow = self._servo("elbow_servo", arm, "case_end", small, idler="X330-IDLER")
        roll = self._forearm(elbow, small, forearm)
        handle = self._turn("roll", "handle", LeaderGripperHandle(), roll)
        grip = self._servo("gripper_servo", handle, "case_end", small)
        self._turn("gripper", "trigger", LeaderGripperTrigger(), grip)
        if cables:
            self._wire("LEADER CABLES")


__all__ = ["FOLLOWER_LIMITS", "JOINTS", "LEADER_LIMITS", "FollowerArm", "LeaderArm", "Pose"]
