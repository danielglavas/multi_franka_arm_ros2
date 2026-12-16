# Architecture

This is the source of truth for names and interfaces. If code and this file disagree, one of them
is wrong: fix it in the same commit. Items marked **(proposed)** are the starting design and may
be changed by a decision in `DECISIONS.md`. Items marked **(verify)** were not tested when written.

## 1. Principles

- **Stable interfaces, replaceable sources.** Each stage talks to the next through one fixed
  interface. A synthetic source and the real source publish the same thing on the same name.
- **Own code in own packages.** Everything we write lives under `ultrasound/` in the repo. The
  `franka_*` packages are changed only when there is no other way, and each such change is listed
  in section 9. This keeps moving to a newer base repo cheap.
- **Logic separate from ROS.** Algorithms (surface processing, path generation, metrics) are plain
  Python modules with no ROS imports, tested with pytest. Nodes are thin wrappers around them.
- **Nothing moves the robot by itself.** Planning and execution are separate steps; execution
  always needs an explicit service call from a person.

## 2. Packages (proposed)

All under `ultrasound/` in the repo.

| Package | Build type | Contents |
|---|---|---|
| `ultrasound_probe_description` | ament_cmake | xacro, STL meshes, MuJoCo model of mount, probe and camera; calibration results |
| `ultrasound_scan_bringup` | ament_cmake | launch files, YAML configuration, RViz configuration |
| `ultrasound_scan_planning` | ament_python | surface processing, path generation, synthetic surface publisher, probe pose publisher |
| `ultrasound_scan_execution` | ament_cmake (C++) | MoveIt2 scan path executor; later the contact scan executor and safety layer |
| `ultrasound_scan_analysis` | ament_python | offline analysis of recorded runs (rosbag): tracking error and line deviation (P2-T5); no nodes |
| `ultrasound_scan_interfaces` | ament_cmake | custom messages or services, created only when a standard type does not fit |
| `slicer_modules/UltrasoundScan` | not a ROS package | Slicer scripted module, Python 3.9; folder carries a `COLCON_IGNORE` file |

## 3. Data flow

```
[surface source]  --/scan/surface_cloud-->  [scan_path_generator]  --/scan/path_poses-->  [scan executor]
 synthetic_surface_publisher                      ^                                         |  MoveIt2 or
 or surface_capture (real camera)                 | /clicked_point (RViz)                   v  contact controller
                                                                                          robot / MuJoCo
                                                                                            |
                                                                             robot_state_publisher --> /tf
                                                                                            |
[image source] ---------------------------------------------------------------> Slicer: UltrasoundScan module
 synthetic generator inside Slicer                                              tf lookup, image placement,
 or real Telemed probe via Windows VM (D6)                                      recording, reconstruction, segmentation
```

## 4. Nodes (proposed)

| Node | Package | Language | Phase | Role |
|---|---|---|---|---|
| `probe_pose_publisher` | planning | Python | 1 | tf lookup base to `probe_tip`, publishes `PoseStamped` |
| `planning_scene_publisher` | execution | C++ | 2 | adds table and phantom collision objects from YAML |
| `scan_path_executor` | execution | C++ | 2 | plans and executes a pose list with MoveIt2 |
| `synthetic_surface_publisher` | planning | Python | 3 | stand-in for the camera |
| `scan_path_generator` | planning | Python | 3 | waypoints plus surface to probe poses |
| `surface_capture` | planning | Python | 6 | real camera cloud to base-frame surface |
| `scan_contact_executor` | execution | C++ | 8 | follows the path under impedance control, with safety checks |

## 5. Topics and services (proposed)

| Name | Type | Publisher | Notes |
|---|---|---|---|
| `/scan/surface_cloud` | `sensor_msgs/PointCloud2` | surface source | frame `panda_link0`, metres; QoS reliable, transient local (late joiners get the last cloud) |
| `/clicked_point` | `geometry_msgs/PointStamped` | RViz "Publish Point" tool | waypoint input |
| `/scan/waypoints` | `geometry_msgs/PoseArray` | generator | accepted waypoints, for display |
| `/scan/path_poses` | `geometry_msgs/PoseArray` | generator | `probe_tip` poses in `panda_link0` |
| `/scan/path` | `nav_msgs/Path` | generator | same path, for RViz |
| `/scan/probe_pose` | `geometry_msgs/PoseStamped` | `probe_pose_publisher` | for logging and learning; Slicer uses tf directly |
| `/scan/generate_path` | `std_srvs/Trigger` | generator (service) | build the path from current waypoints |
| `/scan/clear_waypoints` | `std_srvs/Trigger` | generator (service) | |
| `/scan/remove_last_waypoint` | `std_srvs/Trigger` | generator (service) | undo the last click; the RViz waypoint markers offer the same and more (P3-T4) |
| `/scan/plan` | `std_srvs/Trigger` | executor (service) | plan only, show in RViz |
| `/scan/execute` | `std_srvs/Trigger` | executor (service) | execute the last successful plan |
| `/scan/abort` | `std_srvs/Trigger` | executor (service) | stop motion |
| `/display_planned_path` | `moveit_msgs/DisplayTrajectory` | executor | MoveIt's standard topic; RViz shows the plan of `/scan/plan` |
| `/panda_arm_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | `panda_arm_controller` | `reference` (commanded) and `feedback` (measured) joint positions in one message, 100 Hz in sim; recorded for the tracking error (P2-T5) |

Parameters are declared with defaults in each node and overridden from YAML in
`ultrasound_scan_bringup/config`. No numbers hard-coded in node logic.

## 6. Frames

```
panda_link0                      robot base, the common reference for everything
  └─ ... panda_link8             flange
       └─ probe_mount            fixed, from the existing mount (lab matrix, rechecked in P5-T1)
            ├─ probe_tip         centre of the transducer face
            └─ camera_link       camera body; the driver adds its optical frames below this
```

`probe_tip` axes **(proposed)**: z points out of the transducer face into the scanned object,
x runs along the transducer array (the lateral direction of the image), y completes the
right-handed frame (elevation, across the image plane).

`camera_link` axes (decided 2026-11-30, P1-T2): REP 103 body frame as the RealSense driver uses
it. x is the viewing direction, y left, z up in the image. The driver's z-forward optical frames
go below it in Phase 6.

Model of these frames (P1-T2, `ultrasound_probe_description`):

- All dimensions, masses and angles are in `config/probe_geometry.yaml`; the frames follow from it,
  not from the meshes. Real STL files later replace the visuals without moving a frame.
- No extra frames for visuals: SlicerROS2 shows one mesh per link, so the mount mesh (block and
  wedge) sits on `probe_mount`, the probe mesh on `probe_tip` (shifted back by half the probe
  length) and the camera mesh on `camera_link`.
- `probe_mount` is turned -135 degrees about the `panda_link8` z axis (placeholder until P5-T1),
  so in the sim start pose (joint 7 = π/4) its +y points away from the robot base, toward the
  camera side. Reason for -135: the link 7 housing is turned 45 degrees against the flange x axis,
  and -135 lines the mount up with it, as Franka mounts its gripper at -45 degrees. -90 was tried
  in P1-T3 and undone. The real angle comes from the lab's TCP-to-flange matrix (P5-T1).

Conventions:

- ROS: metres, radians, right-handed frames (REP 103). Quaternions in messages are x, y, z, w.
- Slicer: millimetres, RAS coordinates. SlicerROS2 converts tf lookups as follows, verified with
  `e7bf7fe` in P1-T6 (2026-12-06) at three poses within 0.0006 mm and 0.0001 degrees. In v1.2
  (installed since 2026-12-13) the code does the same; the measurement was not repeated:
  - translation: ROS metres x 1000 = Slicer millimetres (`MRML/vtkROS2ToSlicer.cxx`, helper
    `FromSI` in v1.2). Slicer to ROS divides by 1000.
  - rotation: the quaternion becomes the 3x3 matrix unchanged.
  - axes: no flip. ROS x, y, z of the lookup's parent frame = Slicer R, A, S. With the robot
    added without a parent transform, `panda_link0` is the Slicer origin.
  - timing: the lookup takes the latest transform (`tf2::TimePointZero`) and updates the node
    only when the stamp changes; Slicer has no access to the stamp through the node.
  - The lookup `panda_link0 -> probe_tip` is a `vtkMRMLLinearTransformNode` named
    `ros2:tf2lookup:panda_link0Toprobe_tip`; its matrix is `ProbeToBase` of section 7.
- STL files carry no unit. Export them in metres and leave out the `scale` attribute in the xacro.
  The old SlicerROS2 (`e7bf7fe`) kept one scale for the whole robot, so a single mesh with
  `scale="0.001 0.001 0.001"` shrank the whole robot in Slicer while RViz looked right. v1.2 applies
  each mesh's own scale (`MRML/vtkMRMLROS2RobotNode.cxx` lines 579 to 589, read, not tested). Keep
  the rule anyway: it also suits MuJoCo and the fallback version. Check that Slicer shows each new
  part at the right size.

## 7. Slicer side

Transform hierarchy in the Slicer scene:

```
BaseToReference            identity unless the scene needs another reference
  └─ ProbeToBase           live, from the SlicerROS2 tf lookup (panda_link0 -> probe_tip)
       └─ ImageToProbe     constant, from spatial calibration (includes pixel-to-mm scaling)
            └─ Image       the 2D ultrasound image
PhantomToBase              pose of the ground-truth phantom volume (synthetic experiments)
```

- Slicer runs its own Python 3.9. `rclpy` cannot be imported there; ROS access goes through the
  SlicerROS2 MRML classes (`vtkMRMLROS2NodeNode` and the nodes it creates).
- SlicerROS2 has publishers and subscribers for a fixed list of message types (poses, transforms,
  wrenches, joint states, pose arrays). Since v1.2 (D14, 2026-12-13) also images and point clouds:
  - **Point clouds** (subscriber type `PolyData`, target a model node) are **not** converted: the
    points stay in metres, and the message's `frame_id` is ignored. Put the model under a linear
    transform with scale 1000, and for a cloud not in `panda_link0` also under that frame's
    transform. Seen with a 200-point demo cloud on 2026-12-12.
  - **Images** (subscriber type `Image`, target a scalar volume node): from reading the code, not
    tested. The timestamp is not passed on, rows are copied top-down although VTK stores them
    bottom-up (may appear upside down), and pixel spacing must be set by us.
  - The ROS node accepts **one subscriber per topic**; creating a second returns `None`. Reuse the
    existing subscriber node.
  - One "empty input" warning when the target node is set before the first message is harmless.
- Robot visuals: STL or OBJ; v1.2 also reads other formats such as DAE through Assimp (not tested
  here, the Panda still uses the STL files from P0-T4).
- v1.2's `ROS2MotionControl` module can plan and **execute** MoveIt motions. Simulation only until
  the safety rules cover it.
- Recording uses Sequences; reconstruction uses SlicerIGSIO Volume Reconstruction **(verify module names and API in Slicer 5.6.2)**.

## 8. Simulation and real robot

- **Two robot models exist and must agree.** ROS, MoveIt2 and Slicer use the URDF (from xacro).
  MuJoCo uses its own MJCF file. The probe, mount and camera must be added to both, and a test
  compares them (P1-T3).
- **MuJoCo model with probe (P1-T3):** `share/ultrasound_probe_description/mujoco/scene_probe.xml`
  (includes `panda_probe.xml`). It is generated at build time by
  `scripts/generate_mujoco_model.py` from Franka's `panda_ng.xml` and `scene_ng.xml`,
  `config/probe_geometry.yaml` and Franka's `panda_arm_sim.urdf.xacro` (joint limits), so the
  numbers live in one place. Not committed: it holds the absolute path of Franka's mesh folder.
  `test/test_mujoco_model.py` loads it with MuJoCo and compares it with the URDF.
  - MuJoCo reads only binary STL; the probe parts are MuJoCo boxes plus the wedge as a mesh given
    by its corner points. MuJoCo box sizes are half lengths. Since P1-T4 the visual STL files are
    binary too (RViz also refuses ASCII STL), so real meshes can be shared with MuJoCo in P5-T2.
- **Probe simulation launch (P1-T4):** `ros2 launch ultrasound_scan_bringup probe_sim.launch.py`
  (`start_probe_sim` in `~/start_env.sh`), arguments `use_rviz` and `unpause` (both default
  `false`). It includes `franka_bringup`'s `launch_mujoco_ros_server.launch` and
  `config/sim/single_sim_controllers.yaml` unchanged, with `modelfile` = `scene_probe.xml`;
  starts `robot_state_publisher` (probe URDF, `use_sim_time: true`) and spawns
  `joint_state_broadcaster` and `franka_robot_state_broadcaster` only. Without a motion
  controller the sim hardware sets all actuator gains to 0, so the arm moves freely under
  gravity compensation.
  - `panda_link0` has `quat="0 0 0 1"` (180 degrees about z against the MuJoCo world). Compare
    poses relative to `panda_link0`, never to the world.
  - Bodies without a joint are welded to their parent for contact filtering, so the probe bodies
    count as `panda_link7` and never collide with `panda_link6`. MoveIt's URDF self-collision check
    still covers planned motions.
- **Deviations of the generated model from Franka's `panda_ng.xml`** (Franka's file is unchanged):

  | Item | Franka's file | Generated model | Why |
  |---|---|---|---|
  | End effector | none | `probe_mount`, `probe_tip`, `camera_link`, `gravcomp="1"` | the probe; the real robot compensates the load entered in Desk |
  | `panda_ee_site` | in `panda_link8` | in `probe_tip` | end effector = probe tip, see below |
  | Joint ranges | FR3 values (e.g. joint 6 0.5445 to 4.5169) | Panda URDF limits | the lab robot is a Panda; MoveIt plans with the URDF |
  | `panda_joint6` `damping` | -0.0132 | 1.6128e-4 | negative damping is not physical |
  | `panda_joint7` `frictionloss` | 1.2109 | 0.2109 | copying error |

  Source of the Panda dynamics: masses and inertias are Table VIII, `damping` and `frictionloss`
  are f_v and f_c of Table III (column π̂ CLS) of Gaz et al. 2019, "Dynamic Identification of the
  Franka Emika Panda Robot With Retrieval of Feasible Parameters Using Penalty-Based
  Optimization", IEEE RA-L, DOI 10.1109/LRA.2019.2931248 (supplementary material, revised
  2019-10-15). Added upstream in tenfoldpaper's commit `25d936c`.
- **End effector (EE) and `O_T_EE`.** `O_T_EE` is the EE pose in the base frame. On the real robot
  libfranka computes O_T_EE = O_T_F · F_T_NE · NE_T_EE: the flange pose, times the end effector set
  in Desk (F_T_NE), times an optional extra offset set with `Robot::setEE` (NE_T_EE; in this stack
  the `~/set_tcp_frame` service). libfranka uses the same EE for the pose, the Jacobian and the
  external wrench estimate.
  - In simulation the EE is `panda_ee_site`. In the probe model it is at `probe_tip`, so the sim
    pose, Jacobian (`kEndEffector`) and external wrench all refer to the probe tip.
  - `O_T_EE` in sim used `panda_flange_site` upstream. That broke the
    `franka_multi_mode_controller` Cartesian impedance controllers, which take the pose from
    `O_T_EE` and the Jacobian from `kEndEffector`. Fixed in `robot_sim.cpp` (section 9).
    `franka_example_controllers`' `cartesian_impedance_controller` reads both from the model and
    was not affected.
  - Checked 2026-12-04 in `franka_sim.launch.py` (gripper model): `o_t_ee` from
    `franka_robot_state_broadcaster` equals tf `panda_hand_tcp` within 0.10 mm and 0.000 degrees
    (Franka's MJCF has the TCP at 0.1035 m, the URDF at 0.1034 m).
  - **Real robot:** set the EE in Desk (or with `~/set_tcp_frame`) to the same probe tip offset as
    `probe_tip` in the URDF, and the load (mass, centre of mass) of mount, probe and camera.
    Otherwise sim and real robot control different points (P5-T1).
  - In sim, `F_T_EE`, `F_T_NE`, `NE_T_EE`, `EE_T_K`, `O_T_EE_d` and `O_T_EE_c` in the robot state
    stay zero; only `q`, `dq`, `tau_J`, `tau_ext_hat_filtered`, `O_F_ext_hat_K` and `O_T_EE` are filled.
- **Test requirement: MuJoCo Python package 3.2.x** (only for `test_mujoco_model.py` and
  `test_phantom_scenes.py`): `sudo apt install python3-pip`, then `python3 -m pip install --user mujoco==3.2.0`. It bundles
  its own copy of the MuJoCo library and does not clash with the C library in
  `~/Libraries/mujoco-3.2.0` that the simulation uses. Not in `package.xml`: rosdep's key
  `python3-mujoco-pip` cannot pin the version (and installs with `sudo pip -U`, not verified).
  The test fails with the install command if the version is wrong. `python3 -I` hides the user install.
- **MoveIt2 with the probe (P2-T2):** `ros2 launch ultrasound_scan_bringup
  probe_sim_moveit.launch.py` (`start_probe_moveit_sim` in `~/start_env.sh`). Self-contained: it
  does not include `probe_sim.launch.py`, which stays as it is. All files in `ultrasound_scan_bringup`.
  - Planning group **`panda_probe`**: chain `panda_link0` → `probe_tip`, group states `ready`
    and `extended` (`srdf/panda_probe.srdf.xacro`, reusing Franka's `group_definition.xacro`). No
    `<end_effector>`: RViz puts the drag marker on the group's tip (checked 2026-12-07).
  - Disabled collision pairs (`<disable_collisions>`, MoveIt skips the check between the two
    links): Franka's 22 arm pairs plus 9 probe pairs, so all 10 pairs among `panda_link7`,
    `panda_link8`, `probe_mount`, `probe_tip`, `camera_link` are disabled (fixed to each other).
    Every pair between a probe link and `panda_link0` to `panda_link6` stays checked.
  - IK: KDL (`config/probe_kinematics.yaml`). MoveIt 2.5 reads it from
    `robot_description_kinematics.<group>`, so the launch wraps the YAML under that key.
    Franka's `sim_moveit.launch.py` passes it without the prefix.
  - OMPL: Franka's `ompl_planning.yaml` plus a `panda_probe` entry with `panda_arm`'s planner
    list, built in the launch file.
  - ros2_control (`config/probe_moveit_sim_controllers.yaml`): `joint_state_broadcaster`,
    `franka_robot_state_broadcaster` and `panda_arm_controller` (joint trajectory controller,
    effort) active; `multi_mode_controller` loaded inactive with
    `load_multi_mode_controller:=true`. MoveIt executes through
    `/panda_arm_controller/follow_joint_trajectory` (`config/probe_moveit_controllers.yaml`).
  - Both `panda_arm_controller` and `multi_mode_controller` command the joint efforts, so only one
    may be active. One `switch_controller` request swaps them (checked 2026-12-07); while the MMC
    is active, MoveIt's Execute is refused ("Controller is not running").
  - Planning scene (P2-T3): `config/planning_scene.yaml` lists the collision objects (`table`,
    `phantom`; table values are placeholders until measured). Since P3-T1.1 it is the template of
    the generated files that the launch loads (see "Synthetic surface and phantom" below). The
    one-shot C++ node `planning_scene_publisher` (package `ultrasound_scan_execution`) reads the
    scene file, gets move_group's
    allowed collision matrix (`/get_planning_scene`), adds the allowed contact pairs, sends one
    scene diff (`/apply_planning_scene`) and exits; the objects stay in move_group. The launch
    argument `load_planning_scene` (default `true`) switches it off. The table lists
    `panda_link0` and `panda_link1` under `allowed_contact_links`: their collision geometry
    reaches below the surface the robot stands on (z = 0), down to z = -0.03 m and z = -0.09 m
    (a sphere of `panda_link1` centred on the base), so a table with its top at z = 0 would
    collide with them in every state. No real collision is hidden: `panda_link0` never moves and
    `panda_link1`'s shapes lie on the vertical joint 1 axis. Found in Daniel's run 2026-12-08.
  - Scan path executor (P2-T4): C++ node `scan_path_executor` (package
    `ultrasound_scan_execution`, parameters in `ultrasound_scan_bringup/config/scan_path_executor.yaml`).
    It gets the same robot description, SRDF and kinematics parameters as move_group, because
    `MoveGroupInterface` reads them from its own node.
    - Interface (section 5): subscribes `/scan/path_poses` (`probe_tip` poses in `panda_link0`,
      at least 2; an invalid list is ignored with a warning); services `/scan/plan`,
      `/scan/execute`, `/scan/abort` (`std_srvs/Trigger`, the reply message says what happened);
      publishes the plan on `/display_planned_path` for RViz.
    - A plan has three parts: (1) joint target `ready` (skipped if every joint is within
      `ready_tolerance_rad` = 0.01 rad), (2) joint target = IK of pose 0 seeded from `ready`, so
      every scan reaches pose 0 in the same arm configuration (checked 2026-12-10), (3) Cartesian
      path through poses 1..N-1 (`cartesian_step_m` 0.005 m, `jump_threshold` 5.0). Parts 1 and
      2 are planned with OMPL (RRTConnect). The Pilz planner was considered and dropped (P2-T5.5).
    - Refused: Cartesian fraction below `minimum_path_fraction` (1.0; the message names the
      first unreached pose), any trajectory faster than `max_velocity_scaling` (0.1) times the
      URDF joint velocity limit plus `velocity_guard_margin` (5 %), plan or execute while a
      plan is made or a motion runs, execute without a valid plan for the current poses. A plan
      is used up by one execute. Speed: `MoveGroupInterface` scaling 0.1 for velocity and
      acceleration, which MoveIt 2.5.10 also applies to Cartesian paths (PR #1968).
      **Until P2-T5.1 the acceleration scaling had no effect** (measured in P2-T5, 2026-12-10).
      No joint had acceleration limits, and MoveIt 2.5.10's TOTG then uses 1 rad/s² unscaled.
  - Joint acceleration limits (P2-T5.1): `config/probe_joint_limits.yaml`, passed by the launch
    as `robot_description_planning` to move_group, scan_path_executor and RViz. The robot model
    loader of each node reads `robot_description_planning.joint_limits.<joint>.*` from that
    node's own parameters.
    - Values: 3.75, 1.875, 2.5, 3.125, 3.75, 5.0, 5.0 rad/s², 25 % of libfranka 0.9.2's
      `kMaxJointAcceleration` and equal to `moveit_resources`' Panda config (MoveIt 2.5 has no
      jerk limits). `max_acceleration_scaling` is a fraction of these.
    - The file has acceleration keys only. Velocity and position limits stay from the URDF; an
      explicit `has_velocity_limits: false` would switch the URDF limit off. A test enforces this.
    - Measured 2026-12-10: TOTG keeps the scaled limit exactly at its waypoints (`resample_dt`
      0.1 s). Between them the JTC's spline interpolation reaches up to 1.36× (3.4 % of the
      hardware limit). Accepted. In 2.5.10 only the OMPL pipeline reads `move_group.resample_dt`;
      the Cartesian path service always uses 0.1 s.
    - The real-robot MoveIt launch (P2-R0) must load this file as well.
    - Threads: a multi-threaded executor (4 threads) with callback groups poses + plan
      (mutually exclusive), execute (reentrant, so a second call is refused at once), abort
      (own group). `MoveGroupInterface` is not thread-safe; the gate (`ScanPlanGate`) keeps
      planning and execution apart.
    - Abort: the flag is checked before and after each part, and `stop()` cancels the running
      trajectory. Known gap: a stop in the milliseconds before move_group has accepted a part's
      goal is missed, and the reply then says "abort came too late". P8 replaces
      `MoveGroupInterface::execute()` by its own `ExecuteTrajectory` action client.
  - Tracking error (P2-T5, package `ultrasound_scan_analysis`, offline tools, not nodes):
    - `ros2 run ultrasound_scan_analysis record_tracking_run <dir>` wraps `ros2 bag record`
      for the topics in `bag_reading.RECORDED_TOPICS`: `controller_state` above,
      `/robot_description`, `/scan/path_poses`, `/joint_states`, `/tf`, `/tf_static`. Start
      it before sending the poses. Bags go to `~/ros2_ws_3/recordings/`, never into git.
    - While recording, send poses with `ros2 topic pub --once -w 2 /scan/path_poses ...`.
      `/scan/path_poses` then has two subscribers (recorder and executor), and `--once` without
      `-w 2` waits for only one. If it finds the recorder first, the executor misses the
      volatile message (seen 2026-12-10).
    - `ros2 run ultrasound_scan_analysis tracking_error_report <dir> [--urdf FILE] [--csv FILE]`
      computes `probe_tip` with its own numpy FK (`forward_kinematics.py`, URDF from the bag;
      equal to `/tf` within 0.001 mm, checked 2026-12-10). It splits the run into motions where
      the commanded joint speed exceeds 0.001 rad/s, and prints per motion the position and
      orientation error, actual against commanded. For the motion that runs from the first to
      the last pose, it also prints the distance of the tip to the polyline through the poses
      (line deviation), commanded and actual.
    - `panda_arm_controller` publishes `controller_state` at `state_publish_rate` 100 Hz
      (`probe_moveit_sim_controllers.yaml`; default 50). Its stamps are sim time; intervals
      jitter between 10 and about 40 ms.
  - Launch arguments: `use_rviz` (default `true`), `unpause` (`false`),
    `load_multi_mode_controller` (`false`), `load_planning_scene` (`true`),
    `start_scan_executor` (`true`; the node moves nothing until `/scan/execute`),
    `phantom_shape` (`arched_block`; also `plane`, `cylinder`, `ellipsoid_cap`). Every node
    uses sim time.
  - Synthetic surface and phantom (P3-T1): `config/synthetic_surface.yaml` (in
    `ultrasound_scan_bringup`) is the one source for both. The node `synthetic_surface_publisher`
    reads it and publishes `/scan/surface_cloud` once (transient local). At build time
    `scripts/generate_phantom_scenes.py` reads it and writes
    `mujoco/scene_phantom_<shape>.xml`: the probe scene plus a phantom of that shape, display
    only (no contact until Phase 8). `phantom_shape` picks the scene, the cloud and MoveIt's
    phantom together.
    - The MuJoCo body `phantom` has the pose of `panda_link0`, so its geom is placed in
      `panda_link0` coordinates (the world is turned by 180 degrees, see above).
    - `test_phantom_scenes.py` casts MuJoCo rays at the phantom from above every noise-free cloud
      point: cloud and phantom agree within 0.05 mm.
    - MoveIt's phantom (P3-T1.1) is a mesh of the same shape, scaled to 0.95 about the middle of
      the bottom face (`moveit_phantom_scale`, section `generate_phantom_scenes` of the YAML, read
      only by the build script). The cloud then lies 3 to 7 mm above it, so RViz's Publish Point
      hits the cloud, and hovering over the cylinder or ellipsoid is not blocked by a box.
    - The script writes `planning_scenes/phantom_<shape>.stl` (convex hull, binary STL, metres) and
      `planning_scenes/planning_scene_<shape>.yaml`: the template `config/planning_scene.yaml` with
      its `phantom` box replaced by the mesh. `phantom_shape` picks that file too. Edit the table
      in the template.
    - Scene file format: `shape: box` needs `size_m`; `shape: mesh` needs `mesh_file` (STL in
      metres, relative to the folder of the YAML; `position_m` places the mesh's own origin). The
      loader refuses a mesh larger than 10 m, which is probably in millimetres.
    - MoveIt treats a mesh as a hollow shell: a link wholly inside is not reported. Goals inside
      the phantom are still refused, because the mount or an arm link crosses the surface.
    - MoveIt sees the phantom too small, so it may accept a tip 3 to 7 mm inside the real surface.
      Accepted for simulation; decide the scale before any real-robot scan (P8-T5).
    - RViz draws the cloud as 4 mm squares. With 2 mm squares, about 32 % of the clicks seen from
      above would pass between the noisy points (calculated) and hit MoveIt's body below.
- **Surface processing (P3-T2):** `surface_processing.py` in `ultrasound_scan_planning`, a library
  without ROS. `process_surface_cloud(cloud_points, settings)` takes an (N, 3) array in
  `panda_link0` (metres) and returns thinned points and unit normals pointing **out of** the object
  (`probe_tip` z is the opposite, the inward normal).
  - Uses Open3D 0.14.1 (`python3-open3d`, apt; decided by Daniel 2026-12-13). Only numpy arrays
    cross its functions, so no other file depends on Open3D.
  - Normals are turned towards `viewpoint_m`, the camera position. All points of one call must have
    been seen from that one position.
  - Do not use Open3D's `remove_radius_outlier` or `remove_statistical_outlier` in a node: in
    0.14.1 they always print a progress bar.
- **Path generation (P3-T3):** `path_generation.py` in `ultrasound_scan_planning`, a library
  without ROS (numpy and scipy). `generate_scan_poses(surface_points, surface_normals, waypoints,
  settings)` takes the output of `process_surface_cloud` and the clicked waypoints (metres,
  `panda_link0`) and returns a `ScanPath`: approach pose, scan poses, retreat pose, each with a
  rotation (columns = `probe_tip` x, y, z in `panda_link0`) and a status `ok`, `warning` or
  `refused` with a reason. Details and measurements: `docs/project/briefs/P3-T3.md`.
  - Across mode only: `probe_tip` y along the line of travel, x (transducer array) across it, so a
    sweep fills a volume. The sign is kept continuous and chosen so that +y (the camera side)
    points away from the base.
  - Status by a contact rule: the flat face (`probe_face_size_m`, stand-in 76 x 30 mm until the
    face is measured) is put down on the surface; refused if it tips over or a gap under the
    centre is too long; warning if it bridges a gap or lies within 12 mm of the edge of the seen
    surface. The library never moves waypoints and never raises for such a pose.
  - The status is worked out at contact depth also when `surface_offset_m` lifts the path.
- Launch files take the mode as an argument where possible, so the same nodes run on both.
- Free-space motion uses MoveIt2 with a joint trajectory controller. Contact scanning uses an
  impedance controller (D7). Switching between them is a controller switch, done by the executor.
- If the simulation publishes `/clock`, every node in that launch needs `use_sim_time:=true`
  **(verify for the MuJoCo server in the maintained repo)**. Mixed time sources break tf lookups.
- Real-robot launches are never started by the assistant without asking (see `CLAUDE.md`).

## 9. Changes made to upstream packages

Keep this list complete; it is what must be redone after moving to a new base.

| File | Change | Why |
|---|---|---|
| `franka_description/robots/.../panda_arm.xacro`, `hand.xacro` | visual meshes `.dae` to `.stl`; STL files added | Slicer only shows STL/OBJ |
| `franka_hardware/src/sim/robot_sim.cpp` (`populateFrankaState`) | `O_T_EE` read from `<arm>_ee_site` (`joint_site_indices_[8]`) instead of `<arm>_flange_site` (`[7]`); original lines kept as comments with an explanation (2026-12-04, P1-T3) | sim pose, Jacobian and wrench then refer to the same EE, as on the real robot; needed by the `franka_multi_mode_controller` Cartesian controllers (section 8) |

## 10. Testing

| Level | Tool | Used for |
|---|---|---|
| Algorithm | pytest | surface processing, path generation, metrics (forward kinematics, tracking error) |
| Bag reading | pytest with bags written by `rosbag2_py.SequentialWriter` in `tmp_path` | `ultrasound_scan_analysis` reader and report |
| Description | pytest + xacro | frames exist, offsets, URDF and MJCF agree |
| Node | pytest with rclpy, or `launch_testing` | topics appear, services respond |
| C++ helpers | gtest | executor helper functions |
| Slicer module | the module's own test class, run inside Slicer | hierarchy, reslicing, metrics |
| System | written manual procedure with a measured number | anything involving MuJoCo, MoveIt2 or the real robot |

"Tests pass" means: the new package's tests pass and no test fails that passed in `TEST_BASELINE.md`.

## 11. Naming

- Packages `ultrasound_*`, nodes and topics in `snake_case`, topics under `/scan/`.
- Names say what the thing is for: `probe_tip_pose_in_base`, not `T` or `pose2`.
- Transform variables say both frames: `probe_tip_from_flange` or `FlangeToProbeTip`, one style per language.
- Every source file starts with a short comment saying what it is for; every function has a
  docstring or comment; non-obvious maths gets a comment with the formula.
