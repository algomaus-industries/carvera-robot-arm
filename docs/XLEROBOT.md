# XLeRobot: our mobile two-arm build

A mobile robot with two SO-101 arms on an IKEA RÅSKOG cart, based on
[XLeRobot](https://github.com/Vector-Wangel/XLeRobot) 0.4.0. This page records
what we changed from the upstream design, what was bought, and how it is wired.
Nothing here is built or tested yet: the parts were ordered in December 2026.

## How it relates to the Carvera cell

The Carvera cell in this repository stays an Intrinsic Core solution with a
fixed arm. The cart is a separate robot that runs LeRobot. Both use Feetech
STS3215 bus servos and the same Seeed servo driver board, so the servo bus
driver (`FeetechMotorsBus` in LeRobot, or `scservo_sdk`) can be shared. This
repository has no SO-101 hardware driver yet.

## What differs from upstream XLeRobot

| Topic | Upstream | Ours | Why |
| --- | --- | --- | --- |
| Base | 3 omni wheels (0.3.0), or mecanum | Dual-wheel differential drive (0.4.0): 2 driven walker wheels, the cart's own casters at the other end | Quiet on hard floors |
| Head camera | Intel RealSense D435i | Orbbec Gemini 336 | Infrared-pass filter gives fewer false depth readings on glossy floors |
| Computer | Raspberry Pi 5 or Jetson | Raspberry Pi 5, 8 GB; heavy inference on a desktop PC over Wi-Fi | Already owned |
| Control | Teleoperation, learned policies | The same, plus Claude Code calling robot skills through an MCP server | See "Control" below |
| Grippers | Rigid printed jaws | Flexible grippers | Forgive the arm's few millimetres of slop |

## Parts

| Part | Count | Use |
| --- | --- | --- |
| IKEA RÅSKOG cart | 1 | Chassis |
| SO-101 Pro kit (12 V follower, 7.4 V leader, USB-C wrist camera) | 2 | Arms and teleoperation leaders |
| Seeed LeRobot servo driver board | 2 extra | See "Servo buses" |
| Feetech STS3215-C018, 12 V, 1/345 | 6 | 2 wheels, 2 head, 1 Carvera carousel, 1 spare |
| Walker replacement wheel, 5 spokes, 11.7 cm | 2 | Driven wheels |
| Bearing 6706-2RS, 30x37x4 mm | 2 (4 bought) | Wheel connectors |
| Orbbec Gemini 336 | 1 | Head depth camera |
| Flexible gripper | 2 | Arm fingers |
| Raspberry Pi 5, 8 GB, case with fan | 1 | On-board computer |
| Powered USB 3 hub, USB-A plug | 1 | Cameras; see "Power" |
| Anker SOLIX C300X DC, 288 Wh | 1 | Battery |
| Anker PS100 solar panel | 1 | Charging |
| Waveshare 5264 3-pin servo cable, 900 mm | 6 | Head and wheel servo runs |
| USB-C to DC 12 V trigger adapter, 5.5x2.1 mm | 2 | Board power from the battery |
| DC pigtail, female, 18 AWG | 2 used | Into the board screw terminals |

## Wheels

The wheel connector is in `hardware/XLeRobot_0_4_0_extra.stl` upstream: two
60 mm discs that clamp the wheel hub, with 5 slots 72° apart and about 4 mm
wide, and a 30 mm boss for the 6706-2RS bearing. The wheel must therefore have
5 spokes; 8-spoke wheels do not fit.

The wheels we bought are sold as "5 inch" but measure 11.7 cm. Set the wheel
radius in the base configuration to about 58.5 mm and correct it after
measuring. The wheels come on an aluminium tube; remove them from it.

Open: the screw sizes for the clamp. The upstream dual-wheel page is unfinished.

## Servo buses

Servo cables are Molex 5264, 3 pins. JR/Futaba and JST-XH cables do not fit.

| Board | Servos |
| --- | --- |
| A | Arm 1 (6), head pan and tilt (2) |
| B | Arm 2 (6), left and right wheel (2) |

The leader arms keep their own boards and stay off the cart.

## Power

The servo driver board takes data over USB-C and power through its green
screw terminal. USB-C does not power the servos.

- Follower arms, head and wheels: 12 V.
- Leader arms: 5 V, from their own supplies. Putting 12 V on the 7.4 V leader
  servos destroys them. Label every supply.

Planned route: battery USB-C port, trigger adapter, DC pigtail, board screw
terminal, one per board.

**Check before connecting a board.** The Anker manual lists 5, 9, 15 and 20 V
on its USB-C ports (28 V on two of them) and no 12 V. Measure the adapter's
output with a multimeter first. If it reads about 9 V, use the battery's car
socket instead (12 V, 10 A): a fused 10 A car plug, Wago 221 connectors and
18 AWG wire to both boards, with a 12.0 V step-down converter if the socket
reads above 12.6 V.

The Pi gets 5 V 3 A from the battery, which limits its USB ports to 0.6 A in
total. The depth camera therefore goes on the powered hub, which is fed from
the battery's USB-A port.

## Cameras

- Head: Orbbec Gemini 336 on the hub's USB 3 side. Depth works from 0.10 m;
  the field of view is about 90° x 65°. Upstream ships a head mount for the
  D435 only (`Gimbal_mesh_all_d435.stl`); the camera plate needs adapting.
- Wrists: the kits' RGB modules. Their cables end in USB-A plugs (to be
  confirmed on the second kit), so both go straight into the hub.

LeRobot has a RealSense camera class and none for Orbbec. The skill server
reads the Gemini through the Orbbec SDK (`pyorbbecsdk`). Support for the Pi 5
is not confirmed yet.

## Control

Claude Code plans and calls skills on the robot through a small MCP server:

| Skill | Does |
| --- | --- |
| `look()` | Returns the head camera image |
| `point_to_3d(u, v)` | Pixel to a 3D point, from depth |
| `drive_to(x, y)` | Moves the base |
| `move_arm(x, y, z)` | Inverse kinematics move |
| `grip()` | Closes or opens the gripper |
| `run_policy(name)` | Runs a learned policy |

Mapping and localisation run on the desktop PC; they are too heavy for the Pi.
The depth camera sees only ahead. A 2D lidar (for example RPLIDAR C1) is the
planned addition if navigating by camera alone proves too blind to the sides.

## Open points

- USB-C 12 V output of the battery (see "Power").
- Wheel clamp screw sizes.
- Camera plate for the Gemini 336.
- Orbbec SDK on the Raspberry Pi 5.
- Whether the flexible grippers fit the SO-101 gripper servo mount.
- Whether the PS100 box includes an MC4 to XT60 cable.
