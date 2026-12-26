# hand_pack

Support package for the **COVVI Hand** — it holds the combined CR10 + COVVI URDF, launch helpers, URDF post-processing functions and auxiliary GUIs for controlling the hand in isolation.

<p align="center">
  <img src="../../images/simulacao/covvi_hand_rviz_joints_open.png" width="32%" alt="COVVI hand in RViz — fingers open"/>
  <img src="../../images/simulacao/covvi_hand_rviz_joints_closed.png" width="32%" alt="COVVI hand in RViz — fingers closed"/>
  <img src="../../images/gui/gui_hand_tab_with_rviz.png" width="32%" alt="COVVI hand control GUI next to RViz"/>
</p>
<p align="center"><em>Combined CR10 + COVVI URDF (32 hand joints: 6 primary + 26 <em>mimic</em>) in RViz — fingers open and closed — and the hand control GUI.</em></p>

<p align="center">
  <img src="../../images/fotos/covvi_hand_product_photo.jpg" width="38%" alt="Product photo of the COVVI Hand prosthetic hand"/>
  <img src="../../images/simulacao/covvi_hand_3d_design_internal.png" width="55%" alt="RViz view of the hand mesh with the internal finger linkages and actuators visible"/>
</p>
<p align="center"><em>The real <strong>COVVI Hand</strong> (left) and the URDF visual mesh in RViz (right), which carries the internal finger linkage geometry the mimic joints reproduce.</em></p>

---

## Contents

```
hand_pack/
├── urdf/
│   ├── linear_meshes/                  COVVI hand STLs
│   └── linear_covvi_hand_gazebo.urdf   Full COVVI hand URDF (32 joints: 6 primary + 26 mimic)
├── config/
│   └── cr10_covvi_controllers.yaml     ros2_control for hand mode: arm JTC + hand JTC
├── launch/
│   ├── cr10_covvi_gazebo.launch.py     Full CR10 + COVVI in Gazebo
│   ├── cr10_covvi_rviz.launch.py       CR10 + COVVI in RViz (visualization only)
│   ├── hand_gazebo.launch.py           COVVI hand alone in Gazebo
│   ├── display.launch.py               URDF display with joint_state_publisher_gui
│   └── spawn_hand.launch.xml           hand_gazebo.launch.py + the hand_gui sliders
├── hand_pack/
│   ├── urdf_helpers.py                 URDF post-processing functions (limits, skin, collision)
│   ├── hand_shell.py                   Dressed body of the hand (cover, folds, guards)
│   └── ...
└── worlds/                             base_hand.world, factory.world
```

---

## Role

`hand_pack` is not a runtime node — it is a **resource library** used by the other packages:

- `grasp_ml_pack` and `touch_pack` import `urdf_helpers.py` at launch time to post-process the combined URDF.
- The `hand_pack` launches are used for development and standalone visualization.
- `cr10_covvi_controllers.yaml` defines the two JTCs (arm + hand) and is referenced by the `grasp_ml_pack` launch.

---

## How to run

### Launches

```bash
# Full CR10 + COVVI in Gazebo (same stack as grasp_ml_pack, without conveyor/camera)
ros2 launch hand_pack cr10_covvi_gazebo.launch.py

# CR10 + COVVI in RViz — visualization only, no physics simulation
ros2 launch hand_pack cr10_covvi_rviz.launch.py

# COVVI hand alone in Gazebo (no arm)
ros2 launch hand_pack hand_gazebo.launch.py

# URDF viewer with joint sliders (development)
ros2 launch hand_pack display.launch.py

# COVVI hand alone in Gazebo + the hand_gui sliders
ros2 launch hand_pack spawn_hand.launch.xml
```

<p align="center">
  <img src="../../images/simulacao/covvi_hand_rviz_collision_mesh.png" width="47%" alt="RViz showing the combined CR10 + COVVI model driven by the joint_state_publisher_gui sliders"/>
  <img src="../../images/simulacao/covvi_hand_blender_collision_scene.png" width="47%" alt="Gazebo factory.world with the CR10 and the COVVI hand above crates and a cylinder"/>
</p>
<p align="center"><em>Left: <code>cr10_covvi_rviz.launch.py</code> — the combined model driven straight from <code>joint_state_publisher_gui</code>. Right: the CR10 + COVVI cell in <code>worlds/factory.world</code>.</em></p>

### Executables

```bash
# Standalone hand GUI — 6 sliders (Thumb/Index/Middle/Ring/Little/Rotate)
ros2 run hand_pack hand_gui

# Combined GUI — 6 CR10 joints + 6 COVVI digits
ros2 run hand_pack combined_gui
```

<p align="center">
  <img src="../../images/simulacao/covvi_hand_cad_fingers_extended.png" width="47%" alt="RViz showing the COVVI hand URDF on its own with every joint slider at zero"/>
  <img src="../../images/simulacao/covvi_hand_blender_constraints.png" width="47%" alt="Gazebo running the hand alone with the hand_gui panel exposing both driver joints and the mimic distal joints"/>
</p>
<p align="center"><em>Left: the hand URDF alone with every joint at 0 (rest pose). Right: <code>hand_gui</code> over Gazebo — the panel exposes the 6 driver joints <em>and</em> the derived <code>*_distal_j01</code> mimic joints, which is what <code>clamp_hand_joint_limits</code> re-limits.</em></p>

---

## URDF post-processing (`urdf_helpers.py`)

Three functions applied at launch time by `grasp_ml_pack` and `touch_pack`:

### `clamp_hand_joint_limits(urdf_body)`

Propagates the real COVVI firmware limits into the URDF. The raw CAD URDF uses `[0, 1.6 rad]` — the firmware clamps those values via `DigitConfigMsg.open_limit / close_limit`:

```python
HAND_DRIVER_LIMITS = {  # firmware close_limit — slider at 100%
    'Thumb': 1.00, 'Index': 1.00, 'Middle': 1.00,
    'Ring':  1.00, 'Little': 1.00, 'Rotate': 1.00,
}
HAND_DRIVER_LOWER = {   # firmware open_limit — slider at 0% (rest pose)
    'Thumb': 0.08, 'Index': 0.12, 'Middle': 0.12,
    'Ring':  0.12, 'Little': 0.12, 'Rotate': 0.00,
}
```

The limits are propagated to the mimic joints as `[mult · driver_lower, mult · driver_upper]`.

### `dress_hand(urdf)` (`hand_shell.py`)

Replaces the bare mechanism's visuals with the dressed prosthesis — rubber cover, nylon guards, display and wrist, plus 46 cover folds that open as the fingers bend. Used by every launch that shows the hand. The meshes (`meshes/mao_covvi/`) come from `cad/mao_covvi_tatil`, without its tactile electronics. Visual only: joints, collision and mass are unchanged. In Gazebo the folds follow the phalanges through the `mimic` parameter of `gazebo_ros2_control`, so no controller lists them. `moving_folds=False` fixes each fold to its nearest link instead, adding no joints — `grasp_ml_pack` uses it because its hand is effort-controlled and grasps by contact.

### `INTER_FINGER_COLLISION_LINKS`

List of links where `self_collide=true` and `mu=2.5` are applied — this lets the fingers physically interact with each other and with objects instead of passing through the geometry.

---

## Controllers (`cr10_covvi_controllers.yaml`)

Two JTCs are active in `hand` mode:

| Controller | Type | Joints |
|---|---|---|
| `cr10_group_controller` | `JointTrajectoryController` | joint1–joint6 |
| `hand_position_controller` | `JointTrajectoryController` | 6 primary + 26 mimic (32 total) |

Update rate: 250 Hz. The hand controller moves each of the 32 joints on its own: a goal with only the 6 drivers leaves the phalanges where they are. Send all 32 (the two GUIs do it with the `MIMIC_JOINTS` table).

---

## Dependencies

```xml
<depend>robot_state_publisher</depend>
<depend>rviz2</depend>
<exec_depend>gazebo_ros</exec_depend>
<exec_depend>gazebo_ros2_control</exec_depend>
<exec_depend>ros2_control</exec_depend>
<exec_depend>ros2_controllers</exec_depend>
<exec_depend>grasp_ml_pack</exec_depend>  <!-- cage_check (soft-import) -->
```
