"""The two arms, joint by joint.

Every part is fastened by a named anchor and the six servo horns are the only joints, so
``FollowerArm(Pose(lift=30))`` moves the arm the way the real one moves. The leader and
the follower turn about the same axes in the same order: one pose fits both.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace

from cadbuildr.foundation import Assembly, BoolParameter, FloatParameter, JointLimits, RevoluteJoint, RigidJoint
from cadbuildr.stdlib.fasteners import HexNut, HexStandoff, PanHeadScrew
from cadbuildr.vendors.robotis import DynamixelXServo, IdlerWheel, SideFrame
from cadbuildr.vendors.waveshare import BusServoAdapter

from .bases import FollowerBase, FollowerShoulderRotation, LeaderBase, LeaderPlatform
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
#: count stops, not a stop on the arm. Cables are not modelled, and they stop an arm earlier.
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
    SPACER = 8  # length of the board's spacers

    def _place(self, name, part, on, by, flip=True):
        """Fasten ``part`` by its anchor ``by`` onto the placed anchor ``on``."""
        part.name.value = name
        self.add_joint(RigidJoint(on, part.anchor(by), flip=BoolParameter(value=flip)))
        return part

    def _board(self, base):
        """The servo board on its four spacers, screwed down from above."""
        spacers = [
            self._place(f"board_spacer_{k}", HexStandoff("M2.5", self.SPACER), base.anchor(f"spacer_{k}"), "bottom") for k in range(1, 5)
        ]
        board = self._place("servo_board", BusServoAdapter(), spacers[0].anchor("top"), "mount_1_under")
        for k in range(1, 5):
            self._place(f"board_screw_{k}", PanHeadScrew("M2.5", 5, with_thread=False), board.anchor(f"mount_{k}"), "head_seat")

    def _turn(self, joint, name, part, servo, by="horn"):
        """Screw ``part`` onto the horn of ``servo``: this is where the arm moves."""
        part.name.value = name
        low, high = self.LIMITS[joint]
        self.add_joint(
            RevoluteJoint(
                parent_anchor=servo.anchor("output"),
                child_anchor=part.anchor(by),
                angle=FloatParameter(value=math.radians(getattr(self.pose, joint))),
                flip=BoolParameter(value=True),
                limits=JointLimits(min=FloatParameter(value=math.radians(low)), max=FloatParameter(value=math.radians(high))),
            )
        )
        return part

    def _servo(self, name, holder, by, number, idler=None):
        """Fasten a servo by the middle ``by`` of its case screws, with its idler wheel."""
        servo = self._place(name, DynamixelXServo(number), holder.anchor("servo"), by, flip=by != "case_core")
        if idler:
            self._place(f"{name}_idler", IdlerWheel(idler), servo.anchor("idler"), "seat")
        return servo

    def _forearm(self, elbow_servo, number, forearm):
        """From the elbow to the servo that rolls the gripper: the same on both arms."""
        link = self._turn("elbow", "forearm", ElbowToWristExtension(forearm), elbow_servo)
        servo = self._servo("wrist_servo", link, "case_end", number, idler="X330-IDLER")
        bracket = self._turn("wrist", "wrist_bracket", ElbowToWrist(), servo)
        return self._servo("roll_servo", bracket, "case_rear", number)


class FollowerArm(_Arm):
    """The arm that does the work. ``upper`` and ``forearm`` are the lengths of its links."""

    LIMITS = FOLLOWER_LIMITS

    def __init__(self, pose: Pose = Pose(), upper: float = 100.3, forearm: float = 77.976):
        self.pose = pose
        small, large = "XL330-M288-T", "XL430-W250-T"
        base = self.base = FollowerBase()
        base.name.value = "base"
        self.add_component(base)
        self._board(base)
        pan = self._servo("pan_servo", base, "case_rear", large)
        shoulder = self._turn("pan", "shoulder", FollowerShoulderRotation(), pan)
        lift = self._servo("lift_servo", shoulder, "case_core", large, idler="HN11-I101")
        arm = self._turn("lift", "upper_arm", FollowerShoulderToElbow(upper), lift)
        elbow = self._servo("elbow_servo", arm, "case_end", small, idler="X330-IDLER")
        roll = self._forearm(elbow, small, forearm)
        finger = self._turn("roll", "fixed_finger", FollowerGripperStatic(), roll)
        grip = self._servo("gripper_servo", finger, "case_end", small, idler="X330-IDLER")
        self._turn("gripper", "moving_finger", FollowerGripperMoving(), grip)


class LeaderArm(_Arm):
    """The arm that is moved by hand. It stands on a platform of the given ``height``."""

    LIMITS = LEADER_LIMITS

    def __init__(self, pose: Pose = Pose(), upper: float = 92.5, forearm: float = 77.976, height: float = 50.0):
        self.pose = pose
        small = "XL330-M077-T"
        platform = self.platform = LeaderPlatform(height)
        platform.name.value = "platform"
        self.add_component(platform)
        base = self._place("base", LeaderBase(), platform.anchor("base"), "platform")
        for k in range(1, 5):
            self._place(f"platform_screw_{k}", PanHeadScrew("M2", 5, with_thread=False), base.anchor(f"screw_{k}"), "head_seat")
            self._place(f"platform_nut_{k}", HexNut("M2", with_thread=False), platform.anchor(f"nut_{k}"), "bottom")
        self._board(base)
        pan = self._servo("pan_servo", base, "case_rear", small)
        shoulder = self._turn("pan", "side_frame", SideFrame(), pan, by="horn_1")
        lift = self._place("lift_servo", DynamixelXServo(small), shoulder.anchor("case"), "case_left")
        self._place("lift_servo_idler", IdlerWheel("X330-IDLER"), lift.anchor("idler"), "seat")
        arm = self._turn("lift", "upper_arm", LeaderShoulderToElbow(upper), lift)
        elbow = self._servo("elbow_servo", arm, "case_end", small, idler="X330-IDLER")
        roll = self._forearm(elbow, small, forearm)
        handle = self._turn("roll", "handle", LeaderGripperHandle(), roll)
        grip = self._servo("gripper_servo", handle, "case_end", small)
        self._turn("gripper", "trigger", LeaderGripperTrigger(), grip)


__all__ = ["FOLLOWER_LIMITS", "JOINTS", "LEADER_LIMITS", "FollowerArm", "LeaderArm", "Pose"]
