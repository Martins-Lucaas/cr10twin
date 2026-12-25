# cra_description

Package holding the **URDF/Xacro and meshes of the Dobot CR10 arm** (CR10A model, 6-DOF). Extracted from the official Dobot repository [`DOBOT_6Axis_ROS2_V4`](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4) — only this package is used; the others (cr3, cr5, cr7, MoveIt, nova2, etc.) can be discarded.

<p align="center">
  <img src="../../images/simulacao/gazebo_arm_above_pick_station.png" width="60%" alt="Dobot CR10 arm (cra_description URDF) positioned above the pick station in Gazebo"/>
</p>
<p align="center"><em>URDF of the <strong>Dobot CR10</strong> (6-DOF) loaded into Gazebo Classic from this package's <code>cr10_robot.xacro</code>.</em></p>

<p align="center">
  <img src="../../images/fotos/physical_cr10_end_effector_joints.jpg" width="72%" alt="Close-up of the real CR10 wrist joints and tool flange, with an end effector bolted on and the emergency stop in the background"/>
</p>
<p align="center"><em>The real arm this URDF models: the CR10 wrist (joint4–joint6) and the tool flange the project's end effectors bolt onto.</em></p>

---

## Contents

```
cra_description/
├── urdf/
│   └── cr10_robot.xacro          Main CR10 URDF (6 joints + ros2_control)
├── meshes/
│   └── *.stl / *.dae             Visual and collision meshes for each link
└── package.xml
```

---

## Use in the project

`cr10_robot.xacro` is processed at launch time by the `grasp_ml_pack` and `touch_pack` packages:

```python
import xacro
doc = xacro.parse(open(cr10_xacro_path))
xacro.process_doc(doc)
cr10_urdf = doc.toxml()
```

The resulting URDF gets the end effector (COVVI hand or touch_tool) injected into it and is published to `robot_state_publisher`. The launch files do not write to this package.

### Differences from the official file

Do not replace `cr10_robot.xacro` with the one from the Dobot repository. With the
official `joint1` axis, the simulation and the real arm turn the base in opposite
directions.

| | Here | Official file |
|---|---|---|
| `joint1` axis | `0 0 -1` | `0 0 1` |
| `joint3` limit | ±2.7925 rad (±160°, the CR10 limit) | ±2.861 rad |
| Start pose in `ros2_control` | `[-45, 30, -120, 0, 90, 0]`° | all zeros |
| `min`/`max` in `ros2_control` | removed | ±1 rad placeholders |
| `selfCollide` | off | on |
| Blue rings and joint caps | added, visual only | none |

---

## Kinematic parameters (joints in URDF convention)

| Joint | xyz (m) | rpy (rad) |
|---|---|---|
| joint1 | `(0, 0, 0.1765)` | `(0, 0, 0)` |
| joint2 | `(0, 0, 0)` | `(π/2, π/2, 0)` |
| joint3 | `(-0.607, 0, 0)` | `(0, 0, 0)` |
| joint4 | `(-0.568, 0, 0.191)` | `(0, 0, -π/2)` |
| joint5 | `(0, -0.125, 0)` | `(π/2, 0, 0)` |
| joint6 | `(0, 0.1084, 0)` | `(-π/2, 0, 0)` |

**Joint 1 has the opposite sign to the Dobot TCP/IP V4 firmware.** Joints 2–6 match, and no joint has an offset. Convert with `urdf_to_dobot()` and `dobot_to_urdf()` from `touch_pack/kinematics.py`.
