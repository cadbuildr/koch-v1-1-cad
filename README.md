# Koch v1.1 robot arms

Parametric Python CAD of **Koch v1.1**, the low-cost leader and follower robot arms
used with LeRobot. Koch v1.1 is by [Jess Moss](https://github.com/jess-moss/koch-v1-1),
based on [Alexander Koch's Low-Cost Robot](https://github.com/AlexanderKoch-Koch/low_cost_robot).
One pose sets the six joints of an arm, and the length of each link is one argument.

This is an independent remake, not made or endorsed by the authors of the original.

![The leader and the follower](preview.png)

[Project page](https://cadbuildr--koch-v1-1.cadbuildr.io/) ·
[Turn it around in 3D](https://hub.cadbuildr.com/projects/cadbuildr/koch-v1-1) ·
[Original project](https://github.com/jess-moss/koch-v1-1)

## Install

You need [uv](https://docs.astral.sh/uv/).

```bash
git clone https://github.com/cadbuildr/koch-v1-1-cad && cd koch-v1-1-cad
uv sync
uv run pytest
```

## Usage

```python
from cadbuildr.foundation import show
from koch import FollowerArm, FollowerShoulderToElbow, LeaderArm, Pose

reach = Pose(lift=45, elbow=-35, wrist=-65, gripper=30)   # degrees
show(FollowerArm(reach))
show(LeaderArm(reach))                      # the same pose fits both arms

show(FollowerArm(reach, upper=140.3))       # an upper arm 40 mm longer
show(LeaderArm(height=70))                  # a higher platform
show(FollowerShoulderToElbow(length=140.3)) # one part, to print
show(FollowerArm(reach, cables=False))      # without the cables
```

The forks, trays and screw holes keep their size, so the same servos fit. A longer
arm loads the servos more: this is not checked here.

## Joints

With all joints at zero the upper arm is upright, the forearm level and the gripper
points down.

| Joint | Moves | Follower, degrees | Leader, degrees |
|---|---|---|---|
| `pan` | Base | -180 to 180 | -180 to 180 |
| `lift` | Shoulder, + forwards | -38 to 99 | -44 to 113 |
| `elbow` | Elbow, + down | -105 to 42 | -101 to 55 |
| `wrist` | Wrist, + back towards the base | -180 to 24 | -180 to 24 |
| `roll` | Twist of the hand | -180 to 180 | -180 to 180 |
| `gripper` | Gripper or trigger, + opens | -3 to 106 | -8 to 55 |

The ranges are measured on this model, not published by the authors: each joint is
turned with the others at zero until two parts touch (`scripts/ranges.py`). A full turn
is where the count stops, not a stop on the arm. The ranges are measured without the cables,
see [Cables](#cables). Several joints near their ends at once can still collide.

Every screw is in the model. The parts carry a typed interface at each horn, servo and
screw hole, and the arms are put together by connecting those. The horns and idler wheels
turn with the part that is screwed to them. The zero position of each joint is a choice of
this model, not the one the LeRobot software uses.

The tests look for clashes with every joint at both ends of its range and in six
poses, on both arms. They also check that each screw reaches its thread and stops before
the end of it.

## Cables

The cables are part of each arm. Each one has the length it is sold in, is plugged in at both
ends and hangs in a loop that takes up what a joint gives or needs, in every pose. The wiring
is the one in the original's diagram; the routes are chosen here (`koch/cables.py`).

| Cable | Follower | Leader |
|---|---|---|
| ROBOTIS Robot Cable-X3P, 180 mm, from servo to servo | 6 | 6 |
| Jumper wires, 200 mm, from the servo board to the first robot cable | 3 wires | 3 wires |
| Jumper wires, 200 mm, to and from the voltage reducer | 2 + 2 wires, 1 for data | – |
| Wire ferrules, where those wires go into the screw terminals of the reducer | 4 | – |
| Power supply, plug and end of its lead | 12 V | 5 V |
| USB-C, plug and end of the cable | 1 | 1 |

On the follower the two large servos run on 12 V. The reducer on the base makes 5 V for the
four small ones.

- The follower's base turns from -95 to 135 degrees before the wires of the reducer are too
  short, with the other joints at zero. On the leader every cable reaches over the whole range
  of each joint. A pose that a cable does not reach gives a warning.
- In poses far from zero a loop can lie against a part or on the table.
- Behind some plugs there are only 3 to 4 mm. The wires turn sharply there: under the follower's
  base, at both wrists and at the leader's shoulder.
- At the plug of the follower's shoulder servo the wires rest on the edge of its tray. The cable
  is drawn round there and cuts into the edge by about a millimetre.
- The place of the connectors on the voltage reducer is estimated.

## Parts

One class per printed part. Both arms share the two elbow parts.

| Printed part | Class | Change it with |
|---|---|---|
| Elbow to wrist bracket (both arms) | `ElbowToWrist` | `height` |
| Elbow to wrist extension (both arms) | `ElbowToWristExtension` | `length` |
| Follower base | `FollowerBase` | – |
| Follower shoulder rotation | `FollowerShoulderRotation` | – |
| Follower shoulder to elbow | `FollowerShoulderToElbow` | `length` |
| Follower gripper, static part | `FollowerGripperStatic` | `reach` |
| Follower gripper, moving part | `FollowerGripperMoving` | `reach` |
| Leader base | `LeaderBase` | – |
| Leader platform | `LeaderPlatform` | `height` |
| Leader shoulder to elbow | `LeaderShoulderToElbow` | `length` |
| Leader gripper handle | `LeaderGripperHandle` | `grip` |
| Leader gripper trigger | `LeaderGripperTrigger` | `length` |

The parts follow commit `1a553e1fa7d5404b51bbd83b99b0f7eba54888e0` of the original.
Nothing has been printed from this model yet.

Where the model is simpler than the original:

- The free-form curves of the links and fingers are drawn as arcs that meet smoothly.
- The leader's handle runs from the shell to the round end in straight lines.

Two optional blocks of the original, `HuggingFace_Block` and `LeRobot_Block`, carry
logos and are not remade.

## Bought parts

| Part | Comes from |
|---|---|
| DYNAMIXEL servos, idler wheels, FPX330-S101 side frame, the screws ROBOTIS packs with them | `cadbuildr-vendor-robotis` |
| Waveshare servo board, one on each base | `cadbuildr-vendor-waveshare` |
| Robot cables | `cadbuildr-vendor-robotis` |
| Voltage reducer, jumper wires, power and USB leads | `cadbuildr-electronics` |
| Screws and nuts of the leader's platform, screws and spacers of the boards, the longer screws of the follower's two large servos | `cadbuildr-stdlib` |

`koch/dims.py` reads the horn circles, case sizes and case screws of the servos from the
ROBOTIS library, so the printed parts and the servos share one set of numbers. The places
of the connectors on the servo board are read from pictures, to about 0.5 mm. The
length of its spacers, 8 mm, is chosen here.

Most screws come in the boxes of the servos and frames. The original names only the M2x5
screws and nuts of the leader's platform, so these sizes are chosen here:

| Screw | Where |
|---|---|
| Countersunk M2.5x12 | Follower base to its servo |
| Pan head M2.5x10 | Follower shoulder rotation to its servo, the two behind |
| ROBOTIS M2.5x10, from the servo's own case | Follower shoulder rotation to its servo, the two in front: the upper arm swings past with 0.5 mm to spare |
| ROBOTIS M2x4, heads sunk 0.7 mm into the floor | Follower shoulder rotation to the horn below it |

The two M2.5 kinds replace the short screws of the XL430's own case. The spacers of the
servo boards are pressed into their pockets.

The power supplies themselves and the clamps are not in the 3D model. The voltage reducer
stands on its soldered pins in the four corners on the follower's base that are made for it. [bom/bom.csv](bom/bom.csv) lists what to buy.

## Credits and licence

Koch v1.1 is designed by Jess Moss
([jess-moss/koch-v1-1](https://github.com/jess-moss/koch-v1-1), Apache-2.0, copyright
The Hugging Face team), from the Low-Cost Robot by Alexander Koch
([low_cost_robot](https://github.com/AlexanderKoch-Koch/low_cost_robot), MIT). No
original file is bundled. This remake is Apache-2.0; see [LICENSE](LICENSE) and
[NOTICE](NOTICE).
