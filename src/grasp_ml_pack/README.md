# grasp_ml_pack

Main package of the **biomedical manufacturing cell**. It integrates computer-vision object detection, CR10 arm kinematics, COVVI hand control and orchestration of the pick-and-place cycle in Gazebo — with an optional channel to the physical COVVI hand over ECI.

<p align="center">
  <img src="../../images/simulacao/conveyor_cell_gazebo_full_scene.png" width="48%" alt="Manufacturing cell in Gazebo — conveyor, CR10 with COVVI hand and destination bins"/>
  <img src="../../images/gui/conveyor_cell_gui_arm_picking.png" width="48%" alt="Cell GUI during a grasp — camera, detection and pick-and-place cycle control"/>
</p>
<p align="center"><em>Left: the full cell in Gazebo (conveyor → pick station → bins). Right: the operation GUI during a grasp cycle.</em></p>

---

## Objects and grasps

| Object | Size | Gazebo color | Grasp | Destination |
|---|---|---|---|---|
| **Vial** (`frasco`) | Ø50 × 90 mm, 80 g | Amber/orange | `palm_grip` | Box 1 — red |
| **Tube** (`tubo`) | Ø24 × 120 mm, 25 g | Rich blue | `claw_grip` | Box 2 — green |
| **Ampoule** (`ampola`) | Ø10 × 75 mm, 8 g | Bright green | `fingertip_grip` | Box 3 — blue |

There is a single command to pick. The camera tells which object is at the
station and where it is, and the robot uses the grasp of that object:

- **Palm grip:** palm down. The hand comes from above, with the vial under the
  palm, and the five fingers close around it.
- **Claw grip:** palm vertical, thumb up. The hand goes down beside the tube,
  moves sideways until the palm touches it, closes the fist, and puts the thumb
  over it.
- **Fingertip grip:** palm down, fingers tilted. Thumb tip and index finger
  pinch the ampoule; the other three fingers stay open.

<p align="center">
  <img src="../../images/simulacao/pega_frasco_tubo_ampola.jpg" width="92%" alt="Gazebo: palm grip on the vial, claw grip on the tube and fingertip grip on the ampoule, in three moments — inside the open hand, with the hand closed, and lifted"/>
</p>
<p align="center"><em>Palm grip on the vial, claw grip on the tube and fingertip grip on the ampoule, in Gazebo: inside the open hand, hand closed, and lifted. The objects are held by contact and friction alone.</em></p>

<p align="center">
  <img src="../../images/simulacao/conveyor_cell_gazebo_closeup_bins.png" width="72%" alt="Gazebo close-up of the cell: conveyor with the pick station and the three destination bins in red, green and blue"/>
</p>
<p align="center"><em>The three destination bins in Gazebo — <strong>red</strong> (vial) · <strong>green</strong> (tube) · <strong>blue</strong> (ampoule) — beside the conveyor and its pick station.</em></p>

> The object identifiers used in topics, services and code are the Portuguese ones: `frasco` (vial), `tubo` (tube), `ampola` (ampoule).

---

## Architecture

```
RGB camera (Gazebo)
  │ /camera/color/image_raw
  ▼
[object_detector]  — HSV (sim) or YOLOv8 (real) → bounding box + 3D position
  │ /detected_objects (Detection2DArray)
  ▼
[grasp_executor]   — picks the grasp for that class, moves arm and hand, checks every step
  │ /conveyor/retreat
  ▼
[conveyor_controller] — spawns/deletes objects through Gazebo services
  ▲
  │ /conveyor/advance · /cell/execute_grasp · /cell/go_home
  │
[gui_control] / [manual_control] / [pipeline]
```

<p align="center">
  <img src="../../images/gui/manual_control_celula.png" width="80%" alt="manual_control Cell tab during a grasp: phase lights, the object the camera sees, the single pick button, delivery button and cell monitor"/>
</p>
<p align="center"><em>The <strong>Cell</strong> tab of <code>manual_control</code> while the hand goes down to the ampoule: finished phases in green, the current one in amber, and the object the camera sees above the <code>Pegar</code> button.</em></p>

---

## Kinematics

Implemented in `grasp_ml_pack/kinematics.py` — **native URDF** convention (not DH).

### Arm forward kinematics — `forward_kinematics(q)`

Composes 6 URDF origin transforms and applies `T_HAND_ATTACH` to reach the
TCP (the convergence point of the fingertips). A **170.46 mm** translation in Z
from Link6 = prosthesis coupler **55.46 mm** + **115 mm** palm→TCP; the hand
attaches with `Rx(+90°)` (URDF), so that the finger direction coincides with
`+Link6_z` (the top-down approach axis).

| Joint | xyz (m) | rpy (rad) |
|---|---|---|
| joint1 | `(0, 0, 0.1765)` | `(0, 0, 0)` |
| joint2 | `(0, 0, 0)` | `(π/2, π/2, 0)` |
| joint3 | `(-0.607, 0, 0)` | `(0, 0, 0)` |
| joint4 | `(-0.568, 0, 0.191)` | `(0, 0, -π/2)` |
| joint5 | `(0, -0.125, 0)` | `(π/2, 0, 0)` |
| joint6 | `(0, 0.1084, 0)` | `(-π/2, 0, 0)` |

### Arm inverse kinematics — `inverse_kinematics(p_tcp, approach_vec, ...)`

1. Geometric multi-start: 14 seeds per call (q1 sweep of ±0.7 rad, two elbow branches).
2. Analytic wrist: extracts q4–q6 with both signs of q5.
3. Decoupled DLS refinement: 4 cycles (3-DOF arm DLS + analytic wrist recomputation) plus 100 iterations of 6-DOF DLS with adaptive λ.
4. Branch locking: rejects solutions with `|Δj1| > 60°` or `|Δj2| > 60°` relative to the seed.

The cell uses `ik_flange(R, p, seed)` instead: it takes the full flange pose and
returns every branch, or only the one continuous with `seed`.

Joint limits (URDF):
```
JOINT_MIN = [-180°, -260°, -135°, -260°, -135°, -360°]
JOINT_MAX = [+180°,   80°, +135°,   80°, +135°, +360°]
```

### Hand kinematics — `hand_fk(hand_state)`

Returns the 3D position of the fingertips, MCPs and `palm_center` in `hand_base_link`.
`grasp_center_in_hand` uses those points to align the grasp center with the
object center before running the arm IK.

**Per-finger real FK (from the URDF).** Each finger uses **its own** real
kinematic chain (origins, axes and mimic ratios) extracted from
`linear_covvi_hand_gazebo.urdf`; the tip comes from the most distal vertex of
the distal phalanx STL. This replaces the old approximate planar 2-link model,
which used a **single phalanx length (45 mm)** for every finger and placed the
`grasp_center` ~60 mm off — the cause of the grotesquely missed picks. The
chains are precomputed in `_FINGER_CHAINS` (generated offline; do not edit by
hand).

Real geometry extracted from the URDF (`hand_base_link` frame):

| Measurement | Value |
|---|---|
| Proximal phalanx (MCP→DIP) | Thumb 60.8 · Index 30.0 · Middle 34.0 · Ring 32.0 · Little 24.0 mm |
| Hand center → finger base (‖MCP‖) | ~95 mm (long fingers) · 51.9 mm (thumb) |
| Finger-to-finger (adjacent MCPs) | ~20 mm · Thumb–Index 77.5 mm |
| Link6→hand coupler | 55.46 mm + `Rx(90°)` |

Numerical validation (arm + hand FK, closed loop): the `grasp_center` lands on
the object center within **~2 mm** (was ~60 mm) for the vial and the ampoule.

### Checking the IK

```bash
# Quick FK→IK round trip (Python):
python3 -c "from grasp_ml_pack.kinematics import forward_kinematics, inverse_kinematics; \
import numpy as np; q=np.array([.3,-.3,-1.3,-1.4,.4,.1]); T=forward_kinematics(q); \
qs,ok=inverse_kinematics(T[:3,3],T[:3,2],q_seed=q); print('ok',ok)"
```

---

## Grasp cycle

| Phase | Action |
|---|---|
| `APPROACH` | Open the hand and go 17 cm above the grasp, along a path checked against the cell |
| `DESCEND` | Go straight down, with the object entering the open hand |
| `ENGAGE` | Only the tube: move sideways until it is against the palm |
| `GRASPING` | Close the fingers of that grasp; each phalanx stops on the object, with limited force |
| `LIFTING` | Go up 17 cm and check that the object came along |
| `TRANSIT` | Carry it to above its bin |
| `PLACING` | Release, check that it fell inside the bin, call `/conveyor/retreat` |
| `HOMING` | Return HOME |

Before `APPROACH` the executor waits for an image taken after the request. If the
camera sees no object at the station, the request fails and says so. When the
hand is already over the station and hides it, what the camera saw before is used.

A grasp that fails is tried once more: the arm goes HOME, out of the camera's
way, and the camera looks again. After that the cycle ends with the reason in
`/cell/status`, the hand open and the arm at HOME. `/cell/stop` stops in place
and keeps the object in the hand.

The plan is in `grasp_strategy.py` and the hand's collision boxes in
`hand_colliders.py`. The reasons behind them, the test results and what still
has to be checked on the real hand are in
[`doc/estrategia_de_pega.md`](doc/estrategia_de_pega.md) (Portuguese).

---

## How to run

```bash
source install/setup.bash
ros2 launch grasp_ml_pack conveyor_cell.launch.py
```

It is ready when the terminal shows:
```
[conveyor_controller] ConveyorController pronto | sequência: ['frasco', 'tubo', 'ampola']
[grasp_executor]      GraspExecutor pronto.
[object_detector]     ObjectDetector pronto — modo: HSV-simulação
```

### Launch arguments

| Argument | Default | Effect |
|---|---|---|
| `use_yolo` | `false` | Enables the YOLOv8 detector (requires `pip install ultralytics`) |
| `no_gui` | `false` | `true`: does not open the `manual_control` panel |
| `autonomous` | `false` | `true`: `pipeline` brings, picks and delivers the three objects by itself |
| `sim_only` | `true` | `false`: the conveyor does not spawn or delete objects in Gazebo |

```bash
ros2 launch grasp_ml_pack conveyor_cell.launch.py no_gui:=true autonomous:=true
ros2 launch grasp_ml_pack conveyor_cell.launch.py use_yolo:=true
```

---

## Executables

```bash
# Cell nodes (started by the launch, but they run standalone if Gazebo + controllers are already up)
ros2 run grasp_ml_pack object_detector      # object detector only
ros2 run grasp_ml_pack grasp_executor       # pick-place cycle executor only
ros2 run grasp_ml_pack conveyor_controller  # conveyor controller only
ros2 run grasp_ml_pack pipeline             # status orchestrator/aggregator only
ros2 run grasp_ml_pack grasp_sense          # contact signals of the real hand (not in the launch)

# GUIs
ros2 run grasp_ml_pack manual_control   # the panel the launch opens: arm, hand and cell tabs
ros2 run grasp_ml_pack gui_control      # smaller panel: conveyor and grasp buttons
```

### Tests

```bash
cd src/grasp_ml_pack && python3 -m pytest test        # no Gazebo needed, ~1 min
```

With the cell running (`no_gui:=true`), from the workspace root:

```bash
python3 src/grasp_ml_pack/scripts/test_9cycles.py     # 9 cycles, 3 per object
```

### `manual_control` GUI

- **Arm** (`Jog (Braço)`): one slider per joint, in degrees. A slider moves only
  its own joint, from where the arm is. *Home* and *Above the object* (`Acima do
  objeto`) go through the executor, along a free path.
- **Hand** (`Mão COVVI`): one slider per digit (0 = open, 200 = closed), the
  project grasps, extra poses and the 14 native ECI grips.
- **Cell** (`Célula`): place an object, pick, deliver, step by step, abort. There
  is one pick button (`Pegar`); the line above it shows the object the camera
  sees and the grasp the robot will use.
- **E-STOP** and **Abortar** stop the executor, the arm and the real hand where
  they are. They do not open the hand or go HOME.
- While the executor is moving, manual arm and hand commands are refused.

<p align="center">
  <img src="../../images/gui/manual_control_braco.png" width="47%" alt="manual_control arm tab: six joint sliders in degrees, base poses and a button to go above the object"/>
  <img src="../../images/gui/manual_control_mao.png" width="47%" alt="manual_control hand tab: six digit sliders, project grasps, extra poses and native ECI grips"/>
</p>

Custom ECI prefix:
```bash
ros2 run grasp_ml_pack manual_control --ros-args -p eci_prefix:=/my/hand
```

---

## Topics and services

| Topic / Service | Type | Description |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | Raw camera RGB |
| `/detector/debug_image` | `sensor_msgs/Image` | Image annotated with bounding boxes |
| `/detected_objects` | `vision_msgs/Detection2DArray` | Class + 3D position |
| `/conveyor/advance` | `std_srvs/Trigger` | Spawns the next object |
| `/conveyor/retreat` | `std_srvs/Trigger` | Removes the current object |
| `/conveyor/reset` | `std_srvs/Trigger` | Restarts the sequence |
| `/conveyor/spawn_{frasco,tubo,ampola}` | `std_srvs/Trigger` | Specific spawn |
| `/cell/execute_grasp` | `std_srvs/Trigger` | Picks the object the camera sees at the station and delivers it |
| `/cell/{approach,hover,pick}` | `std_srvs/Trigger` | Go above that object / down to it with the hand open / pick and hold it |
| `/cell/deliver` | `std_srvs/Trigger` | Delivers what is in the hand |
| `/cell/{go_home,open_hand,close_hand}` | `std_srvs/Trigger` | Arm home; hand only |
| `/cell/stop` | `std_srvs/Trigger` | Stops in place |
| `/cell/step_by_step`, `/cell/next_phase` | `std_srvs/SetBool`, `std_srvs/Trigger` | Wait for the operator before each phase |
| `/cell/status` | `std_msgs/String` JSON | Executor state (fields in `grasp_executor.py`) |
| `/cr10_group_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Arm commands |
| `/hand_position_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Simulated hand commands |
| `/covvi/hand/SetCurrentGrip` | `covvi_interfaces/srv/SetCurrentGrip` | (Real) Native grip |
| `/covvi/hand/SetDigitPosn` | `covvi_interfaces/srv/SetDigitPosn` | (Real) Absolute positions of the 6 digits |

---

## Connecting the real COVVI hand

<p align="center">
  <img src="../../images/fotos/covvi_hand_power_grasp_bottle.jpg" width="42%" alt="The real COVVI hand on the CR10 flange, closed around a bottle in a power grasp"/>
  <img src="../../images/fotos/covvi_hand_pinch_grasp_cube.jpg" width="42%" alt="The real COVVI hand pinching a small 3D-printed cube between thumb and index finger"/>
</p>
<p align="center"><em>The physical hand executing a <strong>power grasp</strong> on a bottle and a <strong>pinch</strong> on a printed cube, driven over ECI from the same GUI that drives the simulation.</em></p>

### Prerequisites

- `eci_ros-main` built in the workspace (installation step 2)
- Hand connected to the network with a reachable IP (factory default: `192.168.1.123`)
- PC on the same subnet:

```bash
sudo ip addr add 192.168.1.10/24 dev <interface>
ping 192.168.1.123   # must reply
```

### ECI server

```bash
# Terminal A — keep it running the whole time
ros2 run covvi_hand_driver server 192.168.1.123 \
    --ros-args --remap __ns:=/covvi --remap __name:=hand
```

### Power on and verify

```bash
ros2 service call /covvi/hand/SetHandPowerOn covvi_interfaces/srv/SetHandPowerOn
ros2 service call /covvi/hand/GetHello covvi_interfaces/srv/GetHello
ros2 service call /covvi/hand/GetDeviceIdentity covvi_interfaces/srv/GetDeviceIdentity
```

### Telemetry

```bash
ros2 service call /covvi/hand/EnableAllRealtimeCfg covvi_interfaces/srv/EnableAllRealtimeCfg
ros2 topic echo /covvi/hand/DigitPosnAllMsg    # real positions 0–255
ros2 topic echo /covvi/hand/CurrentGripMsg     # active grip
ros2 topic echo /covvi/hand/MotorCurrentAllMsg # motor currents
ros2 topic echo /covvi/hand/DigitErrorMsg      # per-digit errors
```

### Motion commands

```bash
# Open (position 40 ≈ ECI minimum)
ros2 service call /covvi/hand/SetDigitPosn covvi_interfaces/srv/SetDigitPosn \
"{speed: {value: 100}, thumb: 40, index: 40, middle: 40, ring: 40, little: 40, rotate: 40}"

# Close (position 200 ≈ ECI maximum)
ros2 service call /covvi/hand/SetDigitPosn covvi_interfaces/srv/SetDigitPosn \
"{speed: {value: 50}, thumb: 200, index: 200, middle: 200, ring: 200, little: 200, rotate: 200}"

# Native grips: 1=Tripod 2=Power 3=Trigger 4=Prec.Open 5=Prec.Closed
#               6=Key 7=Finger 8=Cylinder 9=Column 10=Relaxed 11=Glove 12=Tap 13=Grab 14=Tripod Open
ros2 service call /covvi/hand/SetCurrentGrip covvi_interfaces/srv/SetCurrentGrip "{grip_id: {value: 2}}"
```

### Shutting down safely

```bash
ros2 service call /covvi/hand/SetCurrentGrip covvi_interfaces/srv/SetCurrentGrip "{grip_id: {value: 10}}"
ros2 service call /covvi/hand/ResetRealtimeCfg covvi_interfaces/srv/ResetRealtimeCfg
ros2 service call /covvi/hand/SetHandPowerOff covvi_interfaces/srv/SetHandPowerOff
```

> **Warning:** always go through `SetHandPowerOff` before cutting the power supply — this avoids a firmware protection state.

### Using the real hand from the GUI

1. Start the cell: `ros2 launch grasp_ml_pack conveyor_cell.launch.py no_gui:=true`
2. Open: `ros2 run grasp_ml_pack manual_control`
3. Type the hand's IP and click **Conectar**, then **ECI OFF** and **PWR OFF** to turn both on
4. Sliders send `SetDigitPosn`; ECI grips send `SetCurrentGrip`; during a cycle the real hand repeats what the executor sends to the simulated one

---

## Common problems

| Symptom | Cause | Action |
|---|---|---|
| `ping 192.168.1.123` does not reply | The PC's IP is outside the subnet | `sudo ip addr add 192.168.1.10/24 dev <iface>` |
| ECI server stuck at `Connecting...` | Hand powered off or another process is connected | `pkill -f covvi_hand_driver` and power-cycle the hand |
| `ECI ON` but grips do not arrive | The server is not on `/covvi/hand` | `ros2 service list \| grep covvi`; check `eci_prefix` |
| `ModuleNotFoundError: covvi_interfaces` | `eci_ros-main` not built | `colcon build --packages-select covvi_interfaces && source install/setup.bash` |
| Gazebo freezes when a trajectory is sent | Controller not active | `ros2 control list_controllers` — check for `active` |
| Hand shakes when it receives a grip | Motor unpowered | `SetHandPowerOn` before the first command |

---

## Useful commands

```bash
# Rebuild only this package
colcon build --packages-select grasp_ml_pack --symlink-install && source install/setup.bash

# View the camera with bounding boxes
ros2 run rqt_image_view rqt_image_view /detector/debug_image

# Controls from the terminal
ros2 service call /conveyor/advance std_srvs/srv/Trigger {}
ros2 service call /cell/execute_grasp std_srvs/srv/Trigger {}
ros2 service call /cell/go_home std_srvs/srv/Trigger {}

# Controller states
ros2 control list_controllers

# Kill a frozen Gazebo
pkill -f gzserver; pkill -f gzclient
```
