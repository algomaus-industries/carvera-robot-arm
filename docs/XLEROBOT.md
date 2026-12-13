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
| Grippers | Printed TPU fin-ray fingers (`hardware/SO101_soft_fin.stl`), or the rigid SO-101 jaws | Bought flexible grippers | Forgive the arm's few millimetres of slop |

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

Upstream holds each driven wheel between two printed 60 mm discs
(`hardware/step/XLeRobot_040/XLeRobot040_dualwheelbase.step`, also in
`hardware/XLeRobot_0_4_0_extra.stl`). Measured on the STEP file:

| Feature | Size |
| --- | --- |
| Slots for the spokes | 5, every 72°, 4.0 mm wide, open to the rim |
| Centre pocket for the hub | 30.0 mm across |
| Depth of slots and pocket | 10 mm in each disc |
| Clamp screws | 5x M3 on a 50.8 mm circle, between the slots |
| Outer disc | Counterbore 7 mm, 6 mm of plastic under the screw head |
| Servo-side disc | M3 nut pockets starting 4 mm below the wheel face |
| Servo horn | 4 screws on a 14 mm circle |

So the wheel needs 5 spokes no thicker than 4 mm near the hub and a hub no
wider than 30 mm. 8-spoke wheels do not fit.

The wheels we bought are sold as "5 inch" but measure 11.7 cm. They look like
the wheel upstream used, but that is not confirmed until they arrive.

1. Print `fab/xlerobot/out/wheel_fit_gauge.stl` (floor down, a few minutes)
   and press it onto the wheel's hub.
2. If it fits, print upstream's discs unchanged.
3. If not, measure the spoke thickness and the hub, then run
   `SLOT_W=<mm> HUB_D=<mm> FreeCADCmd fab/xlerobot/wheel_clamp.py`. It cuts
   upstream's two discs wider and writes them to `fab/xlerobot/out/`.

Clamp screw length is the gap between the two discs once they sit on the
wheel, plus 13 to 17 mm. Measure the gap before buying screws; with a 31 mm
wide wheel it can call for M3x25 to M3x40.

The wheels come on an aluminium tube; remove them from it. Each connector
also takes one 6706-2RS bearing.

In `config_xlerobot_2wheels.py` upstream defaults to `wheel_radius = 0.05` and
`wheelbase = 0.25`. Set the radius to about 0.0585 and measure both on the
finished base.

## Servo buses

Servo cables are Molex 5264, 3 pins. JR/Futaba and JST-XH cables do not fit.

| Board | Servos |
| --- | --- |
| A (`port1`) | Arm 1 (6), head pan and tilt (2) |
| B (`port2`) | Arm 2 (6), left wheel (ID 9), right wheel (ID 10) |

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
  the field of view is about 90° x 65°.
- Head mount: print upstream's D435 gimbal unchanged
  (`hardware/camera_connector/Gimbal_mesh_all_d435.stl`). Its camera plate
  has two M3 holes 45 mm apart, which is also the Gemini 336's rear hole
  pattern (Orbbec's drawing: 45.00 ± 0.30 mm). The plate is flat with nothing
  in front of it, so the Gemini's 5 mm deeper body is no problem.
- Camera screws: **M3x6**. The plate is 4 mm thick under the screw head and
  the camera's threads are only 3.0 mm deep, so M3x8 bottoms out in the
  housing. Tighten to 0.4 N·m at most.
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
- Whether the bought wheels fit upstream's clamp (print the gauge).
- Wheel clamp screw length (depends on the wheel's width).
- Orbbec SDK on the Raspberry Pi 5.
- Whether the flexible grippers fit the SO-101 gripper servo mount.
- Whether the PS100 box includes an MC4 to XT60 cable.
