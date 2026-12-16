# PLAN: robotic ultrasound scanning with Panda, MoveIt2 and 3D Slicer

Last updated: 2026-12-15 (P3-T3 done)
Thesis deadline: **2027-05-01**. Real robot is required.

This file is the **only** place where progress is tracked. The other documents explain; they do
not carry status.

| Document | Purpose | Reader |
|---|---|---|
| `docs/project/ROADMAP.md` | One-page overview | everyone |
| `docs/PLAN.md` (this file) | Phases, tasks, acceptance checks, status | Opus, Daniel |
| `docs/project/ARCHITECTURE.md` | Packages, nodes, topics, frames, conventions | Opus, Sonnet |
| `docs/project/DECISIONS.md` | Decisions made, proposed and open | Opus, Daniel |
| `docs/project/WORKFLOW.md` | How Opus plans and Sonnet codes; task brief template | Opus, Sonnet |
| `docs/project/STUDENT_GUIDE.md` | Learning path, tips, pitfalls | Daniel |
| `docs/project/LAB_CHECKLIST.md` | What to find out and do in the lab | Daniel |

## How to use this file

- Status marks: `[ ]` not started, `[~]` in progress, `[x]` done, `[-]` dropped (say why).
- A task is done only when it builds, its tests pass, its "Done when" check was actually
  performed, and this file is updated.
- Task types: **code** (Sonnet implements from a brief), **config** (small file changes),
  **lab** (Daniel, at the robot), **learn** (Daniel), **decision** (Daniel decides, Opus prepares).
- Tasks in Phases 0 to 4 are specified. Tasks in Phases 5 to 9 are outlines: before starting one,
  Opus writes a task brief (template in `WORKFLOW.md`) using the lab information that exists by then.
- Dates are estimates made on 2026-11-17. Adjust them here when reality differs; do not silently slip.
- When a task changes an interface (topic, frame, parameter), update `ARCHITECTURE.md` in the same commit.
- Facts marked **(verify)** were not tested when this plan was written.

## Timeline

| Phase | Content | Window | Needs lab hardware |
|---|---|---|---|
| 0 | Foundation: repo, workspace, baseline | Nov 17 to Nov 29 | no |
| 1 | Probe model and first ROS 2 nodes | Nov 30 to Dec 13 | no |
| 2 | MoveIt2 on the MuJoCo simulation | Dec 14 to Jan 3 | no (R0: yes) |
| 3 | Surface and scan path, synthetic camera | Jan 4 to Jan 17 | no |
| 4 | Slicer pipeline with synthetic images | Jan 18 to Feb 6 | no |
| 5 | Existing probe mount on the real robot | parallel, complete by Jan 30 | yes |
| 6 | Real 3D camera | Feb 1 to Feb 13 | yes |
| 7 | Real ultrasound images | Feb 8 to Feb 27 | yes |
| 8 | Contact-controlled scanning | Feb 15 to Mar 19 | sim first, then yes |
| 9 | Integration, evaluation, segmentation | Mar 15 to Apr 3 | yes |
| 10 | Writing and buffer | Apr 4 to May 1 | no |

Checkpoints:

- **R0, by Dec 19:** real robot moves in free space under our launch files and Slicer mirrors it.
- **M-A, by Feb 6:** full synthetic pipeline: click a path, robot scans in simulation, Slicer
  reconstructs a volume from synthetic images and segments it.
- **M-B, by Feb 27:** first reconstructed volume from real ultrasound images with robot poses.
- **M-C, by Mar 26:** full real pipeline on the abdomen phantom.
- **Feature freeze, Apr 3:** after this date only bug fixes, experiments and writing.

If behind schedule, cut in this order (see "Cut lines" at the end).

---

## Phase 0: Foundation (Nov 17 to Nov 29)

Goal: a known-good, maintained base that builds, runs sim to Slicer, and has a recorded test baseline.

- [x] **P0-T1 Confirm base decisions** (decision, Daniel). Confirm or change D1 (switch to
  `tenfoldpaper/multipanda_ros2`), D2 (new workspace `~/ros2_ws_3`, old one kept as fallback),
  D3 (MuJoCo is the main simulation) in `DECISIONS.md`.
  Done when: the three decisions are marked "decided".
  Done 2026-11-19: all three confirmed as proposed; D3 adds RViz on its own where no simulation is needed.
- [x] **P0-T2 Build the maintained repo in a new workspace** (config, Daniel with Opus guiding).
  Steps in outline: install MuJoCo 3.2.0 into its own prefix (for example
  `~/Libraries/mujoco-3.2.0`, not `/usr/local`, so the old workspace keeps working with 3.1.6);
  clone the fork into `~/ros2_ws_3/src`; add the maintained repo as a remote; bring `ultrasound`
  onto its `humble` (the fork's `humble` is an ancestor, so this is a rebase of one commit plus
  these docs); `git submodule update --init --recursive` for `mujoco_ros_pkgs`; `rosdep install`;
  build Release.
  Done when: `ros2 launch franka_bringup franka_sim.launch.py` opens MuJoCo with one Panda in the
  new workspace, and the old workspace still launches too.
  Done 2026-11-21: both checks passed. 28 packages built; MuJoCo 3.2.0 confirmed in the log.
  `ros-humble-rosbridge-server` had to be installed by hand (not in `package.xml`). Details,
  harmless log errors and known shutdown crashes in `docs/project/briefs/P0-T2.md`, "Result".
  The rebased `ultrasound` was pushed to `origin` (`danielglavas/multi_franka_arm_ros2`) on 2026-11-21.
  That fork's `humble` matches `upstream/humble` (`tenfoldpaper/multipanda_ros2`) at `44076f1`.
- [x] **P0-T3 Install missing ROS packages** (config, Daniel, needs sudo).
  At least `ros-humble-moveit-simple-controller-manager` and `ros-humble-joint-trajectory-controller`
  (or `ros-humble-ros2-controllers`). Let `rosdep install --from-paths src --ignore-src -r` list the rest.
  2026-11-21: both packages installed during P0-T2 (rosdep now lists nothing); the `move_group` check is still open.
  2026-11-21: started; brief in `docs/project/briefs/P0-T3.md` (launch audited: sim only).
  Done 2026-11-21: `move_group` starts with no plugin errors; a plan to `extended` executed in
  MuJoCo ("Execution completed: SUCCEEDED"). RViz first showed no robot: the desktop's `hr_HR`
  number format made ROS read `0.05` as text inside RViz; `~/start_env.sh` now sets
  `LC_NUMERIC=en_US.UTF-8`. No repo code changed. Rough edges (red arm, sim time, gripper name)
  are in `STUDENT_GUIDE.md`, section 14, and the brief's "Result".
  Done when: `ros2 launch franka_moveit_config sim_moveit.launch.py` starts `move_group` without
  plugin-not-found errors and a motion planned in RViz executes in MuJoCo.
- [x] **P0-T4 Restore the Slicer connection on the new base** (config). Redo the DAE to STL change
  for the moved xacro files (`franka_description/robots/common/panda_arm.xacro`, `hand.xacro`).
  Also fix `franka_description/test/urdf_tests.py` (Daniel approved this `franka_*` change on
  2026-11-21). It loads `robots/panda_arm.urdf.xacro`, which upstream moved to
  `robots/real/panda_arm.urdf.xacro`, so all 6 cases fail (see `TEST_BASELINE.md`). Changing the
  path is enough: all 6 assertions passed against the moved file when checked by hand on 2026-11-21.
  Fix it first, so the test guards the DAE to STL edit.
  Done when: Slicer shows the Panda from the new workspace and it follows the simulation;
  `franka_description_urdf_tests` passes 6 of 6 and is removed from `TEST_BASELINE.md`.
  Done 2026-11-21:
  - `urdf_tests` passes 6 of 6.
  - 10 STL files restored from `15be685`; 11 visual mesh paths switched.
  - Daniel checked: the sim starts, Slicer shows the Panda and follows MuJoCo.
  - Known difference: in Slicer both fingers move together. The URDF makes `finger_joint2` mimic
    `finger_joint1`, while MuJoCo couples them only by a soft equality constraint, so a finger
    pushed in the viewer can differ there. Not a problem: the probe replaces the gripper.
  - Pitfall found: a comment with a colon followed by a space inside a xacro macro breaks the launch
    (`robot_description` is parsed as YAML). Details in `docs/project/briefs/P0-T4.md`.
  - SlicerROS2 v1.2 loads DAE with colours; the upgrade is open decision D14.
- [x] **P0-T5 Update the Claude Code setup** (config). `CLAUDE.md` and `.claude/` are in the repo
  and move with the branch; update their workspace paths (`ros2_ws_2` to the new workspace), the
  remotes and `~/start_env.sh`.
  Done when: a new session started in the new repo folder loads `CLAUDE.md` and the
  `sonnet-implementer` subagent without warnings.
  Done 2026-11-21: a new session in `~/ros2_ws_3/src/multi_franka_arm_ros2` loaded `CLAUDE.md`,
  `.claude/settings.json` and `sonnet-implementer`. The edit-check hook is silent on success, so it is not yet shown to run. Details in `docs/project/briefs/P0-T5.md`.
- [x] **P0-T6 Record the test baseline** (config). Run `colcon test` on the untouched packages and
  save the summary to `docs/project/TEST_BASELINE.md` (which packages fail which linters/tests).
  Done when: the file exists and "tests pass" is defined against it (no new failures).
  Done 2026-11-21: 28 packages tested in 17 s; 3268 tests, 2888 failures, 142 skipped. 20 packages
  fail, almost all on style linters. The one functional failure is `franka_description_urdf_tests`
  (6 of 6): it loads `robots/panda_arm.urdf.xacro`, which upstream moved to `robots/real/`. cppcheck
  is skipped everywhere (version 2.7 counts as too slow). Details and the pass rule in `TEST_BASELINE.md`.
- [x] **P0-T7 Create the package skeleton** (code). Folder `ultrasound/` in the repo with empty but
  building packages as listed in `ARCHITECTURE.md`, each with license, description, and a passing
  lint/test setup. For the C++ package `ultrasound_scan_execution`, turn cppcheck on. Humble's
  `ament_cppcheck` skips the installed cppcheck 2.7 unless `AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS` is
  set (see `TEST_BASELINE.md`). Set it only for that package's `cppcheck` test, for example with
  the CTest `ENVIRONMENT` property **(verify)**, not globally, so the `franka_*` baseline is unchanged.
  Done when: `colcon build` and `colcon test` succeed for the new packages, and the `cppcheck`
  result of `ultrasound_scan_execution` shows the test ran, not "skipped".
  Done 2026-11-23: four packages under `ultrasound/` (`ultrasound_scan_interfaces` left out until a
  custom type is needed). Build and tests pass: 40 tests, 0 failures, 0 skipped. cppcheck runs in
  `ultrasound_scan_execution` (the CTest `ENVIRONMENT` property works) and fails on a planted bug;
  `franka_semantic_components` still skips it. D4 and D8 decided. Brief and result in
  `docs/project/briefs/P0-T7.md`.
- [x] **P0-T8 Explain the 2026-11-13 tf failure** (config). The Slicer log showed "panda_link0 does
  not exist" for all tf lookups. Reproduce or rule out: check `ros2 run tf2_ros tf2_echo
  panda_link0 panda_link8`, `use_sim_time`, start order, tf prefix.
  Done when: the cause is written in `STUDENT_GUIDE.md` under "Known problems", or it is shown not to recur.
  2026-11-24: started; brief in `docs/project/briefs/P0-T8.md`. The original Slicer log is lost
  (it was in `/tmp`). The 2026-11-13 run used the old workspace's sim launch; with today's
  `sim_moveit.launch.py` the error did not appear.
  Done 2026-11-24: not a failure. The lines mean Slicer has the robot model but no `/tf` for the
  moving joints yet; they stop by themselves and the robot then follows. Few or none when the robot
  is added to a running sim, half a second or more when it is added before the sim. Five runs (sim
  only, MoveIt, both start orders, old workspace) in `docs/project/briefs/P0-T8.md`; explanation in
  `STUDENT_GUIDE.md` section 14.
- [x] **P0-T9 Load SlicerIGSIO and SlicerIGT into Slicer** (config, Daniel). They are built in
  `~/slicer/modules` but not on Slicer's module path **(verify they were built against this Slicer 5.6.2)**.
  Done when: the "Volume Reconstruction" and "Sequences" modules are available in Slicer.
  2026-11-24: started; brief in `docs/project/briefs/P0-T9.md`. Both extensions were built against
  this Slicer build tree (Release). Sequences is part of Slicer 5.6 itself; Volume Reconstruction
  comes from SlicerIGT.
  Done 2026-11-24: Slicer started with `~/slicer/modules/SlicerIGT-build/SlicerWithSlicerIGT` loads
  Volume Reconstruction, SequenceIO, Sequences and SlicerROS2; both panels open. No settings changed,
  nothing built. Start command in `STUDENT_GUIDE.md` section 8.
- [~] **P0-T10 Collect lab information** (lab, Daniel). Work through `LAB_CHECKLIST.md`: Daniel
  fills `~/ros2_ws_3/src/lab_private/lab_checklist_fill_in.txt` at the lab (outside the repo, photos
  stay there too), then a session copies the non-private answers into `LAB_CHECKLIST.md`.
  Done when: sections A to D of `LAB_CHECKLIST.md` are filled in (private items as "see private notes").
  2026-11-28: first answers copied. Main findings: robot system 4.2.0 (too old for libfranka 0.9.2,
  upgrade to 4.2.2 planned, P2-T7); a separate lab PC controls the robot (P2-T6); a probe and
  camera mount already exists (Phase 5); probe is a Telemed MicrUs Pro-L40S USB probe, images via
  a Windows VM (D6); camera is a RealSense D405 (D10). Open items are listed in `LAB_CHECKLIST.md`.

## Phase 1: Probe model and first ROS 2 nodes (Nov 30 to Dec 13)

Goal: the simulated robot carries a placeholder probe that Slicer shows, and Daniel has written
and understood a first node.

- [ ] **P1-T1 ROS 2 basics** (learn, Daniel). The list in `STUDENT_GUIDE.md`, section "Learning path", block 1.
  Done when: Daniel can explain node, topic, service, parameter, launch file, tf frame, and has run the tutorials.
- [x] **P1-T2 Placeholder probe description** (code). Package `ultrasound_probe_description`:
  xacro for mount, probe and camera as simple shapes, with all dimensions as named xacro
  properties in one file so real values drop in later. Frames `probe_mount`, `probe_tip`,
  `camera_link` as defined in `ARCHITECTURE.md`. Visual meshes as STL in metres, with no `scale`
  attribute: SlicerROS2 applies one scale to all links of the robot (`ARCHITECTURE.md` section 6).
  Use the datasheet values as defaults (`LAB_CHECKLIST.md` B and C): probe 111 x 76 x 30 mm,
  228 g; camera 42 x 42 x 23 mm, 58 g; mount, probe and camera together about 1 kg. The probe
  offset stays a placeholder until the lab's TCP-to-flange matrix is rechecked (P5-T1).
  Done when: pytest confirms the xacro parses with and without probe, the three frames exist, and
  `probe_tip` is at the configured offset from `panda_link8`.
  2026-11-30: started; brief in `docs/project/briefs/P1-T2.md`. Geometry agreed with Daniel from
  drawings: one mount for probe and camera, camera 100 mm from the probe, tilted 10 degrees toward
  it on a wedge; `camera_link` keeps REP 103 (x = viewing direction). All values in one YAML file.
  Done 2026-11-30:
  - Build succeeds; 25 tests, 0 failures, 0 skipped (12 pytest cases plus the ament linters).
  - Dimensions live in `config/probe_geometry.yaml` (read by xacro, the mesh generator and the
    tests) instead of xacro properties, so later tests (P1-T3) can read the same numbers.
  - `probe_tip` is 0.131 m below the flange; `camera_link` at (0, 0.1337, 0.0450) m in
    `probe_mount`, rpy (0, -80, -90) degrees; mount turned -135 degrees about the flange axis.
  - Not yet seen in Slicer or RViz: that check belongs to P1-T4. Details in the brief's "Result".
- [x] **P1-T3 Probe in the MuJoCo model** (code). MuJoCo uses its own model file (MJCF), separate
  from the URDF. Add the probe body with matching geometry, mass and inertia to a copy of the
  gripper-less scene.
  Done when: a test compares probe mass and tip offset between URDF and MJCF and they agree; the
  simulation runs with the probe.
  2026-12-01: started; brief in `docs/project/briefs/P1-T3.md`. Agreed with Daniel: the MJCF is
  generated at build time from Franka's `panda_ng.xml` and `probe_geometry.yaml` (absolute mesh
  path, MuJoCo reads only binary STL so the probe parts are boxes); `gravcomp="1"` on the probe
  bodies; `panda_ee_site` moves to the probe tip; no change to Franka code (sim `O_T_EE` stays at
  the flange, revisit in P8-T1); tests use the MuJoCo Python package 3.2.x, installed by Daniel
  with `pip install --user`, not listed in `package.xml`.
  2026-12-04: implemented and viewer-checked, not closed. 42 tests, 0 failures, 0 skipped. The
  generated model also uses the Panda URDF joint limits (Franka's MJCF has FR3 ranges) and fixes
  two friction values against Gaz et al. 2019 (joint 6 damping, joint 7 frictionloss). Mount yaw
  stays −135° with joint 7 = π/4 in the start pose. Open: the `O_T_EE` question (Daniel, forked
  session), then the close. Findings in the brief's "Result so far".
  Done 2026-12-04:
  - Build succeeds; 42 tests, 0 failures, 0 skipped (rerun after the `robot_sim.cpp` change).
    Daniel's viewer check in `simulate`: probe on the flange, simulation runs.
  - `O_T_EE` (Daniel chose option A, end effector = probe tip in sim and on the real robot):
    `franka_hardware/src/sim/robot_sim.cpp` now reads `O_T_EE` from `panda_ee_site` instead of the
    flange site, so the `franka_multi_mode_controller` Cartesian controllers get pose and Jacobian
    at the same point. Original lines kept as comments. Checked in `franka_sim.launch.py`: `o_t_ee`
    equals tf `panda_hand_tcp` within 0.10 mm. Recorded in `ARCHITECTURE.md` sections 8 and 9.
  - For P5-T1: set the real robot's EE (Desk or `~/set_tcp_frame`) and load to the probe tip offset
    and the mount, probe and camera masses, so sim and robot control the same point.
  - Details in the brief's "Result".
- [x] **P1-T4 Bringup launch with probe** (code). `ultrasound_scan_bringup/launch/probe_sim.launch.py`.
  Done when: one command starts the simulation with the probe, and Slicer shows the probe on the flange.
  2026-12-05: started; brief in `docs/project/briefs/P1-T4.md`. Agreed with Daniel: own launch
  reusing Franka's MuJoCo server launch and controller YAML unchanged; spawns only
  `joint_state_broadcaster` and `franka_robot_state_broadcaster` (no motion controller, the arm
  holds under gravcomp). `start_probe_sim` added to `~/start_env.sh`.
  Done 2026-12-05:
  - Build succeeds; `ultrasound_scan_bringup` 18 tests, `ultrasound_probe_description` 42 tests,
    0 failures, 0 skipped.
  - Daniel's run (`start_probe_sim use_rviz:=true`): `mujoco_ros` loads the generated model, the
    hardware plugin and both broadcasters start. `tf2_echo panda_link0 probe_tip` in the start
    pose: (0.307, -0.000, 0.459) m, rpy (180, 0, 90) degrees, as in P1-T3. MuJoCo, RViz and
    Slicer show mount, probe and camera on the flange and follow a pose change. Slicer's warnings
    are the known harmless ones (`STUDENT_GUIDE.md`); the MuJoCo crash on Ctrl-C is the known
    upstream shutdown bug (P0-T2).
  - Addendum A: RViz refused the ASCII STL meshes, so the P1-T2 generator now writes binary STL
    (RViz, Slicer and MuJoCo all read it); meshes regenerated, tests read binary.
  - With no controller running all actuator gains are 0, so the arm is free (gravcomp only). The
    viewer's joint sliders work only while paused; while running, move the arm with a
    perturbation (double-click a link, Ctrl + right-drag); checked, RViz and Slicer follow.
- [x] **P1-T5 Probe pose publisher node** (code, learning task). Python node that looks up
  `panda_link0` to `probe_tip` in tf and publishes it as `geometry_msgs/PoseStamped`. Brief is
  written out in `WORKFLOW.md` as example 1.
  Done when: unit tests pass and `ros2 topic echo /scan/probe_pose` shows the pose changing with the robot.
  2026-12-05: started; brief in `docs/project/briefs/P1-T5.md`. Agreed with Daniel: Sonnet writes
  it with detailed teaching comments (Daniel learns by reading); added to example 1: sim time,
  rclpy node tests with own test frames, `ValueError` plus exit code 1 on a bad rate.
  Done 2026-12-06:
  - Build succeeds; 10 tests, 0 failures, 0 skipped (3 conversion, 4 node, 3 linters). Use
    `colcon test-result --test-result-base build/ultrasound_scan_planning`: without it, old
    results of other packages in `build/` are counted.
  - Daniel's run with `start_probe_sim` and `use_sim_time:=true`: start pose (0.3069, 0.0000,
    0.4593) m, quaternion (0.7071, 0.7071, 0, 0) = rpy (180, 0, 90) degrees, as `tf2_echo` in
    P1-T4; pose changes after moving the arm; stamps are sim time. One "transform does not exist
    yet" warning at startup is normal.
  - Node test: tf2 normalises quaternions, so the test compares against the normalised value.
- [x] **P1-T6 Probe transform in Slicer, verified** (config, Daniel). Create the tf lookup in
  Slicer and compare its numbers with `tf2_echo` at three different robot poses.
  Done when: position agrees within 0.1 mm and rotation within 0.1 degree after unit conversion,
  and the unit and axis convention found is written into `ARCHITECTURE.md`.
  2026-12-06: started; procedure and comparison helper in `docs/project/briefs/P1-T6.md`.
  Agreed with Daniel: `tf2_echo -p 6` (default 3 decimals = 1 mm is too coarse), readings taken
  with MuJoCo paused so both show the same tf message. Expected from SlicerROS2's code: metres x
  1000, rotation unchanged, ROS x/y/z = Slicer R/A/S (to be confirmed by the run).
  Done 2026-12-06:
  - Daniel's run with `start_probe_sim`: in three poses (start pose and two with the wrist
    turned) Slicer agrees with `tf2_echo` within 0.0006 mm and 0.0001 degrees (limit 0.1 mm,
    0.1 degree); the remaining error is tf2_echo's 6-decimal rounding. The LPS-flip hypothesis
    fails by 614 to 839 mm. Start pose (306.89, 0.00, 459.28) mm, as in P1-T4 and P1-T5.
  - Convention confirmed and written into `ARCHITECTURE.md` section 6 and `STUDENT_GUIDE.md`
    section 8: m x 1000 = mm, rotation unchanged, ROS x/y/z = Slicer R/A/S, `panda_link0` at
    the Slicer origin.
  - `/tf` stops while MuJoCo is paused (checked). A point at (0, 0, 0) under the lookup
    transform rides on the probe tip. Numbers in the brief's "Result".
  - No build or tests: the task changed only documentation.

## Phase 2: MoveIt2 on the simulation (Dec 14 to Jan 3)

Goal: a list of poses can be planned and executed on the simulated robot with the probe.

- [ ] **P2-T1 MoveIt2 concepts** (learn, Daniel). `STUDENT_GUIDE.md`, learning block 2.
- [x] **P2-T2 MoveIt2 configuration with probe** (code). SRDF with planning group ending at
  `probe_tip`, collision pairs disabled between mount and neighbouring links, and
  `probe_sim_moveit.launch.py` derived from the repo's `sim_moveit.launch.py`.
  Done when: the SRDF test passes and a pose goal for `probe_tip` set in RViz is planned and executed in MuJoCo.
  2026-12-07: started; brief in `docs/project/briefs/P2-T2.md`. Agreed with Daniel: all in
  `ultrasound_scan_bringup`; group `panda_probe`; self-contained launch (`probe_sim.launch.py`
  stays as legacy); disabled collision pairs only among link 7, link 8 and the probe links;
  `multi_mode_controller` loaded inactive on request (`load_multi_mode_controller:=true`).
  Two-Panda setup dropped for this project.
  Done 2026-12-07:
  - Build succeeds; `ultrasound_scan_bringup` 43 tests, 0 failures, 0 skipped (17 new pytest
    cases for SRDF, YAML and launch file, the P1-T4 tests and the linters).
  - Daniel's run (`probe_sim_moveit.launch.py load_multi_mode_controller:=true`): controllers as
    planned (`panda_arm_controller` and both broadcasters active, `multi_mode_controller`
    inactive). RViz shows the drag marker at `probe_tip` without an `<end_effector>` element; a
    pose goal was planned (RRTConnect, 0.05 s) and executed ("Execution completed: SUCCEEDED"),
    MuJoCo followed. No "start state in collision" and no "time diff" warning (sim time fixed
    the P0-T3 problem).
  - Switch experiment: `panda_arm_controller` → `multi_mode_controller` and back both `ok=True`;
    with the MMC active MoveIt's Execute is refused, after switching back it works. Under a push
    in MuJoCo both controllers looked the same to Daniel (both hold the pose with joint springs;
    gains not compared).
  - Found: MoveIt 2.5 reads IK from `robot_description_kinematics.<group>`; Franka's launch lacks
    the prefix. The MotionPlanning panel was hidden by the copied RViz layout; Daniel resaved
    `rviz/probe_moveit.rviz` from RViz. Harmless messages in `STUDENT_GUIDE.md` section 14.
  - For P2-T4: no joint acceleration limits are set (MoveIt uses 1 rad/s²).
  - `start_probe_moveit_sim` added to `~/start_env.sh`.
- [x] **P2-T3 Planning scene from a file** (code). Node that adds the table and a placeholder
  phantom as collision objects from a YAML file.
  Done when: objects appear in RViz and a plan through the table is refused.
  2026-12-07: started; brief in `docs/project/briefs/P2-T3.md`. Agreed with Daniel: C++ node
  `planning_scene_publisher` in `ultrasound_scan_execution` (settles the language left open in
  D4), boxes only, one-shot via `/get_planning_scene` + `/apply_planning_scene`. Found:
  `panda_link0`'s collision spheres reach 3 cm below the base, so the table gets an allowed
  contact with `panda_link0` in the ACM.
  Done 2026-12-08:
  - Build succeeds; `ultrasound_scan_execution` 69 tests (25 new loader gtests),
    `ultrasound_scan_bringup` 45 tests (2 new launch tests), 0 failures, 0 skipped.
  - Daniel's first run: every plan failed with "Start state appears to be in collision", table vs
    `panda_link1`. Its collision sphere (r 0.09 m) is centred on the base and reaches z = -0.09 m;
    the brief had checked only `panda_link0`. Fix: the table also allows `panda_link1` (safe:
    its shapes lie on the vertical joint 1 axis). Brief, YAML comment and ARCHITECTURE.md updated.
  - Daniel's run after the fix (`start_probe_moveit_sim`): node logs both objects and exits 0;
    RViz Scene Objects shows one `table`, one `phantom`; `ready` and `extended` plan and execute;
    tip inside the table refused (`camera_link` vs `table`), tip inside the phantom refused
    (`probe_tip` vs `phantom`); a goal above the phantom plans and executes. Second run of the
    node by hand: exit 0, still one table and one phantom (ADD replaces). Both services listed.
    `load_planning_scene:=false` starts without objects and plans as before.
  - The objects exist only in MoveIt, not in MuJoCo. Table values are placeholders until
    LAB_CHECKLIST.md has the table.
  - Not from this task: move_group, RViz and MuJoCo crash on Ctrl+C (also without the scene).
- [x] **P2-T4 Scan path executor** (code). C++ node using `MoveGroupInterface`: receives a
  `PoseArray`, plans the approach, computes a Cartesian path through the poses, and executes
  **only** when its `execute` service is called. Refuses when the achieved path fraction is below a threshold.
  Done when: a hand-written list of five poses is executed in simulation; a path with an
  unreachable pose is refused with a clear message.
  2026-12-08: started; brief in `docs/project/briefs/P2-T4.md`. Agreed with Daniel: planning on
  `/scan/plan` (not on receipt); `minimum_path_fraction` 1.0; speed through MoveGroupInterface's
  scaling factors (0.1), which MoveIt 2.5.10 also sends with Cartesian paths (PR #1968, checked
  in the installed changelogs); plus a joint velocity guard that refuses a plan faster than the
  scaling allows (protects against MoveIt older than 2.5.10); the refusal names the first
  unreached pose (floor with a 1e-9 tolerance against rounding).
  Done 2026-12-10:
  - Build succeeds; `ultrasound_scan_execution` 138 tests, `ultrasound_scan_bringup` 55 tests,
    0 failures, 0 skipped (new gtests for the pure checks and the plan/execute gate, pytest for
    the pose files and the launch file).
  - Daniel's first run (2026-12-08): five poses planned (fraction 1.0) and executed; the
    unreachable list refused with "pose 2 of 5 (1.200, 0.000, 0.200) not reached" (35.1 %);
    execute without a plan refused; abort stopped the approach. Found: approaches differed every
    time (8.2 to 16.4 s; different start states, 7-joint redundancy, random RRTConnect), one
    `INVALID_MOTION_PLAN` (TOTG corner rounding, `path_tolerance` 0.1, probably cut into the
    phantom; replanning worked), and a second `/scan/execute` queued instead of being refused.
  - Addendum A: abort checked before and after each part (a gap of milliseconds remains with
    `MoveGroupInterface::execute()`; P8 replaces it by an own action client); planning state in
    the gate. Addendum B: `/scan/execute` in a reentrant callback group; the motion is three parts
    (joint target `ready`, then IK of pose 0 seeded from `ready`, then the Cartesian path).
  - Daniel's run after B (2026-12-10): first plan from the start pose skips "move to ready" (the
    start pose is `ready`); six plans all gave approach 3.9 s, Cartesian path 1.8 s, IK solution
    0.808 rad from `ready`; Daniel saw the same arm configuration at pose 0 every time. Execute
    during a motion refused at once; aborts during the approach and the Cartesian path named the
    right part, and the next plan's move to `ready` started where the arm stopped (2.5 s, 0.8 s).
    Abort during "move to ready" itself was not hit (same code path).
  - `ros2 service call` takes about 2.7 s (2.2 s CPU starting the tool) and 5.4 to 5.6 s when
    it first waits for service discovery, seen only during motions; the node answers in
    milliseconds. A software stop for P8 must be an already running client.
  - For P2-T5: Cartesian path of the test line 1.8 s at velocity scaling 0.1.
- [x] **P2-T5 Tracking error measurement** (code). Script that records commanded and actual
  `probe_tip` positions during a run and reports RMS and maximum error.
  Done when: the number is produced for the P2-T4 run and written here and into the brief's "Results".
  2026-12-10: started; brief in `docs/project/briefs/P2-T5.md`. Agreed with Daniel: new package
  `ultrasound_scan_analysis` (offline analysis of recorded runs); rosbag of
  `/panda_arm_controller/controller_state` (commanded and measured joints in one message), FK in
  numpy, per-motion RMS/max position and orientation error, plus deviation from the line through
  the poses; results go here and into the brief (no separate thesis-notes file).
  Done 2026-12-10:
  - Build succeeds; `ultrasound_scan_analysis` 56 tests, `ultrasound_scan_bringup` 55 tests,
    0 failures, 0 skipped. `panda_arm_controller` now publishes its state at 100 Hz.
  - Record: `ros2 run ultrasound_scan_analysis record_tracking_run <dir>`; report:
    `ros2 run ultrasound_scan_analysis tracking_error_report <dir> [--csv <file>]`. Bags live in
    `~/ros2_ws_3/recordings/` (outside git).
  - Daniel's run (test line, scaling 0.1, sim): FK equals `/tf` within 0.001 mm; last commanded
    tip = pose 4; scan motion 1.781 s.

    | Motion | Duration s | Position RMS / max mm | Orientation RMS / max ° |
    |---|---|---|---|
    | approach to pose 0 | 3.934 | 0.701 / 2.651 | 0.227 / 0.407 |
    | scan line | 1.781 | 1.263 / 3.051 | 0.241 / 0.468 |

    Line deviation of the scan line, RMS / max: commanded 0.022 / 0.055 mm, actual 0.538 / 2.434 mm.
  - The error is mostly along the line, in the acceleration and deceleration phases: 3.0 mm lag
    at 0.22 s; 2.4 mm overshoot past pose 4, settled within 0.25 mm after about 0.2 s. Across
    the line the RMS is 0.25 mm. Cause: the effort JTC has PD gains with velocity feedforward
    only, nothing for the arm's inertia.
  - Found: the scan starts about 70 ms after the approach ends, while about 1.4 mm of the
    approach error is still there (below 0.1 mm only after 475 ms). The executor does not wait
    for the arm to settle; relevant for P8 (contact scan) and for stop-and-go (D11).
  - Controller state samples: median 10 ms, but 24 % of the intervals are 11 to 26 ms (max 39 ms).
  - Found: while recording, `ros2 topic pub --once` reached only the recorder, so the executor
    missed the poses (it waits for one subscriber; the topic is volatile). Send poses with
    `--once -w 2` while recording (brief and ARCHITECTURE.md section 8).
  - Experiment, scaling 0.2 instead of 0.1 (table in the brief): the scan line took 1.283 s
    instead of 1.781 s; position error RMS 1.97 mm instead of 1.26 mm; maximum unchanged at
    3.04 mm.
  - **Found: `max_acceleration_scaling` has no effect.** Velocity doubled; joint acceleration
    stayed at about 1 rad/s² in both runs. MoveIt 2.5.10's TOTG uses 1 rad/s² **unscaled** for
    joints without acceleration limits, and none are defined. So since P2-T4 every motion
    accelerated about 10 times harder than the 0.1 setting says. Fixed by P2-T5.1.
- [x] **P2-T5.1 Joint acceleration limits** (code + config). Added 2026-12-10 after P2-T5's
  finding, at Daniel's request. Give MoveIt joint acceleration limits
  (`robot_description_planning.joint_limits`), so `max_acceleration_scaling` takes effect.
  Needed before P2-R0, so the real robot really moves gently.
  Done when: tests pass; in a recorded sim run, move_group no longer warns "Joint acceleration
  limits are not defined", and the commanded joint accelerations stay within 0.1 times the new
  limits at MoveIt's trajectory waypoints. (Amended with Daniel after the run: between the
  waypoints the controller's spline interpolation overshoots, see below.)
  2026-12-10: started; brief in `docs/project/briefs/P2-T5.1.md`. Values: 25 % of libfranka
  0.9.2's `kMaxJointAcceleration` (3.75, 1.875, 2.5, 3.125, 3.75, 5, 5 rad/s²), equal to
  MoveIt's own Panda config; velocity limits stay from the URDF. In
  `config/probe_joint_limits.yaml`, passed as `robot_description_planning` to move_group,
  scan_path_executor and RViz. The real-robot MoveIt launch for P2-R0 must load the same file.
  Done 2026-12-10:
  - Build succeeds; `ultrasound_scan_bringup` 58 tests (3 new), 0 failures, 0 skipped.
  - Daniel's run (test line, scaling 0.1, sim, bag `2026-12-10_p2t51_line`): the warning is gone
    from move_group's log. The plan is now approach 4.9 s and Cartesian path 2.1 s (before 3.9 s
    and 1.8 s).
  - Commanded joint acceleration (controller `reference.accelerations`): exactly 1.00 × (0.1 ×
    limit) at TOTG's waypoints, every 0.1 s. Between them the JTC's spline interpolation reaches
    up to 1.36× (joint 2 in the approach) and 1.34× (joint 7 in the scan line). That is 3.4 % of
    the libfranka hardware limit. Before the limits: up to 5.6×.
  - Accepted with Daniel: MoveIt 2.5.10's Cartesian path service has no `resample_dt`
    parameter, so a smaller value would help only the OMPL part.
  - New baseline at scaling 0.1, which replaces P2-T5's numbers for comparisons:

    | Motion | Duration s | Position RMS / max mm | Orientation RMS / max ° |
    |---|---|---|---|
    | approach to pose 0 | 4.855 | 0.566 / 0.913 | 0.221 / 0.249 |
    | scan line | 2.040 | 0.839 / 1.744 | 0.218 / 0.349 |

    Line deviation of the scan line, RMS / max: commanded 0.013 / 0.030 mm, actual 0.240 / 0.774 mm.
- [-] **P2-T5.5 Pilz planner and comparison** (code + config). Added 2026-12-10 at Daniel's
  request, after P2-T4's sim run showed that RRTConnect (OMPL) plans a different arm motion each
  time. Pilz (`pilz_industrial_motion_planner`) plans deterministically: PTP (point-to-point in
  joint space) for the moves to `ready` and to pose 0, LIN (straight line) for the scan path.
  Comes after P2-T5 so its tracking error script can compare both.
  - Needs the apt package `ros-humble-pilz-industrial-motion-planner` (on the laptop since
    2026-12-11; not needed on the lab PC, as the task is dropped).
  - Pilz reads its limits from `robot_description_planning` (checked in the 2.5.10 source): the
    joint limits of P2-T5.1, plus `cartesian_limits` for LIN, which are not set.
  - `scan_path_executor` gets a parameter to choose the planner per part; OMPL stays the default
    until the comparison is done.
  Done when: the same reachable pose list is planned and executed 5 times with each planner from
  different start states, and for each planner this file has: tracking error (P2-T5),
  durations of the parts, and the joint configuration reached at pose 0 (spread over the runs).
  Daniel then decides which planner is the default.
  Dropped 2026-12-11 by Daniel, before any brief or code. Pilz was never run; its numbers below
  are calculated from the 2.5.10 source and the P2-T5.1 bag.
  - Approach, OMPL instead of PTP: since P2-T4 addendum B the IK of pose 0 is seeded from `ready`
    and OMPL gets it as a joint target, so the arm configuration at pose 0 no longer varies (six
    plans: same configuration, 3.9 s each). OMPL already moves almost directly (4.86 s measured,
    PTP 4.87 s calculated) and can plan around obstacles, where PTP fails. Little tested: moves
    to `ready` from unusual positions or around obstacles.
  - Scan, Cartesian path instead of LIN: both follow a surface in small straight steps, but LIN
    stops at every pose (20 cm in 5 mm steps: about 12 s flat, 50 s on a 40 mm radius). P8 is
    proposed to use impedance control (D7), which needs neither.
  - Stop-and-go (D11, still open) does not need Pilz: plan one Cartesian path per pose, let the
    arm settle, take the image. Settling and imaging, which Pilz does not cover, take most of
    the time.
  - Cost avoided: launch and executor changes, tests, an install on the lab PC, ten comparison
    runs and a second mode to maintain on the real robot.
  - Revisit if OMPL makes strange or failed approaches. The package is installed on the laptop
    (2.5.10) and can stay: nothing loads it.
- [ ] **P2-T6 Workspace on the lab PC** (config, Daniel). The robot is controlled by a separate
  Ubuntu lab PC, not this laptop. Record its Ubuntu and ROS version and kernel (realtime or not),
  then install and build this workspace there (libfranka 0.9.2, MuJoCo 3.2.0, Eigen 3.3.9 as on
  this laptop; `sudo` steps are Daniel's).
  Done when: the workspace builds on the lab PC and its tests match `TEST_BASELINE.md`.
  2026-12-08: step-by-step guide in `docs/project/LAB_PC_SETUP.md` (Parts A to G; Slicer in Part J).
- [ ] **P2-T7 Robot system upgrade to 4.2.2** (lab, Daniel). The robot runs 4.2.0; libfranka 0.9.2
  needs 4.2.1 or newer.
  Done when: Desk shows 4.2.2 and libfranka's `communication_test` connects from the lab PC.
  2026-12-08: steps in `docs/project/LAB_PC_SETUP.md` Parts H and I. Ask first who else uses the
  robot: the upgrade probably ends support for libfranka 0.8.x and older.
- [ ] **P2-R0 Real robot smoke test** (lab, Daniel). Needs P2-T6 and P2-T7.
  Free-space only, with the existing probe and camera mount on the flange: first set its payload
  in Desk (about 1 kg, from P5-T1 or a first estimate). Bring up the real robot with the repo's
  real launch, mirror it in Slicer, execute one small MoveIt2 motion at low speed.
  Done when: checkpoint R0 is met and anything surprising is noted in `STUDENT_GUIDE.md`.
  Note added 2026-12-13 (extra measurement at Daniel's request, for D12): **how many commands reach
  the robot in time.** Record `/franka_robot_state_broadcaster/robot_state` during the same small
  motion twice, without and with Slicer running, and compare the average of
  `control_command_success_rate` while the arm moves.
  - The value is the share (0 to 1) of the last 100 commands the robot received in time; average it
    over the whole motion, since one sample only resolves 0.01. It is 0 when no controller runs.
  - It shows delays between PC and robot only. If the ROS loop stalls, the robot thread repeats the
    last command and the value stays high, so also watch for controller manager overrun warnings.
  - For comparison, the Salerno paper (arXiv:2608.19740, Table 1) reports 0.41 % missed cycles for
    its separate robot thread and 5.91 % for Franka's official driver. Our driver also uses a
    separate thread, so a value near 0.996 is expected, but it was never measured.
  - Repeat with the Windows VM running in P7-T2.

## Phase 3: Surface and scan path with a synthetic camera (Jan 4 to Jan 17)

Goal: clicking points on a surface produces a probe path that follows the surface, and the
simulated robot executes it. The real camera later replaces only the point cloud source.

- [x] **P3-T1 Synthetic surface publisher** (code). Publishes a `PointCloud2` on
  `/scan/surface_cloud` in frame `panda_link0`, sampled from analytic shapes (plane, cylinder
  roughly like a forearm, ellipsoid cap roughly like an abdomen) with configurable noise.
  Done when: the cloud shows in RViz at the same place as the phantom object in MuJoCo.
  2026-12-11: started, ahead of schedule (the rest of Phase 2 waits for the lab); brief in
  `docs/project/briefs/P3-T1.md`. Agreed with Daniel: MuJoCo gets a display-only phantom (it had
  none), generated from the same YAML; launch argument `phantom_shape`. Fourth shape
  `arched_block` is the default: the real phantom's top is a section of a cylinder of about 1 m
  radius (Daniel's estimate), the arch spanning the 26 cm side.
  Done 2026-12-11:
  - Build succeeds; `ultrasound_scan_planning` 59 tests, `ultrasound_scan_bringup` 93 tests,
    0 failures, 0 skipped.
  - Test: for all four shapes the noise-free cloud and the MuJoCo phantom agree within 0.05 mm
    (MuJoCo rays; the test fails if the phantom is moved by 1 cm).
  - Daniel's run (`start_probe_moveit_sim`): the cloud in RViz matches the phantom in MuJoCo.
  - Found: RViz's Publish Point hits MoveIt's phantom box instead of the cloud. Near the ends of
    the arch, clicks gave z of about 0.125 m (the box top); the cloud is at 0.117 m there. Making
    the box transparent does not help. Fixed by P3-T1.1, needed before P3-T4.
- [x] **P3-T1.1 MoveIt phantom in the shape of the cloud** (code). Added 2026-12-11, Daniel's idea
  after P3-T1's run. MoveIt's phantom becomes the shape chosen with `phantom_shape`, scaled to
  0.95, so the cloud lies on top of it. Clicks then reach the cloud, and P3-T5's hovering probe
  is not blocked by a box that fills space where the cylinder and ellipsoid have none.
  Done when: tests pass; in the simulator, clicks near the ends of the arch give the z of the
  cloud (about 0.117 m, not 0.125 m), and MoveIt still refuses a goal inside the phantom.
  2026-12-11: approved by Daniel, to be done in a new session; no brief yet. Agreed: the build
  script writes a scaled STL per shape and a planning scene file that uses it; the C++ loader
  (`planning_scene_loader`) learns to load an STL; the launch file picks by `phantom_shape`; the
  scale is a setting. The cloud and the MuJoCo phantom keep their true size.
  - Calculated: scaled about the middle of the bottom face, 0.95 leaves 3.1 to 6.8 mm between
    cloud and body, and at most 1 noisy point lies under it. 0.97 hides 57 of the cylinder's points.
  - Drawback: MoveIt then sees the phantom 3 to 7 mm too small (see the note at P8-T5).
  Done 2026-12-11 (brief in `docs/project/briefs/P3-T1.1.md`):
  - Build succeeds; `ultrasound_scan_planning` 59 tests, `ultrasound_scan_execution` 154 (16 new),
    `ultrasound_scan_bringup` 129 (36 new), 0 failures, 0 skipped.
  - Daniel's run (`start_probe_moveit_sim`), all checks passed: clicks near the ends of the arch
    give the z of the cloud, a goal inside the phantom is refused, and MoveIt's body lies just
    under the cloud for all four shapes.
  - Checked without the simulator, with the generated meshes in MoveIt's collision checker: every
    goal tried with the tip inside the phantom is refused. Meshes are hollow for MoveIt (a link
    wholly inside is not reported), but the mount or an arm link then crosses the surface.
  - Found: with the 2 mm squares RViz drew, about 32 % of the clicks from above would pass between
    the noisy points and hit the body below (calculated). RViz now draws 4 mm squares (0.3 %).
- [x] **P3-T2 Surface processing library** (code). Pure Python, no ROS imports: crop, downsample,
  normal estimation with consistent orientation.
  Done when: tests on the analytic shapes give a mean normal error below 5 degrees with 1 mm noise.
  2026-12-13: started; brief in `docs/project/briefs/P3-T2.md`. Agreed with Daniel: Open3D
  (`python3-open3d` from apt) instead of our own numpy + scipy code, and an extra smoothing step
  that moves each point onto its fitted plane.
  Done 2026-12-13 (`surface_processing.py` in `ultrasound_scan_planning`):
  - Build succeeds; `ultrasound_scan_planning` 103 tests (44 new), 0 failures, 0 skipped. Nine
    deliberate mistakes in a copy of the module were all caught by the tests.
  - Mean normal error with 1 mm noise (worst of 5 seeds): plane 1.3, arched block 1.3, ellipsoid
    1.5, cylinder 2.2 degrees.
  - More than 12 mm from the edge: normals within 4.6 degrees, points within 0.8 mm of the surface.
  - For P3-T3 and P3-T4: near the edge the normals are worse (up to 17 degrees on the cylinder),
    so scan paths should stay about 12 mm away from it.
  - For P6-T3: 200,000 points take about 5 s, so thin a dense camera cloud first. Several views
    must be oriented one by one, each with its own camera position.
- [x] **P3-T3 Path generation library** (code). Pure Python: project clicked points onto the
  surface, resample at a fixed spacing along the surface, build poses with probe axis along the
  inward normal and the image plane across the travel direction, add approach and retreat poses,
  and give every pose a status (ok, warning, refused) with a reason.
  Done when: tests on plane and cylinder pass (position on surface within 1 mm, axis within 5 degrees, no orientation flips).
  2026-12-15: started; brief in `docs/project/briefs/P3-T3.md` (replaces example 2 of
  `WORKFLOW.md`, which did not fit the thinned output of P3-T2). Agreed with Daniel:
  - Across mode only (sweeping across the image plane fills a volume); camera side (+y) away from
    the robot base. Travel direction averaged with its sign kept continuous, so sharp corners and
    going back need no refusal.
  - Contact rule instead of a fixed 12 mm edge distance: the flat face (stand-in 76 x 30 mm) is put
    down on the surface; refused if it tips over or a gap under the centre is longer than 60 % of
    the face; warning if it bridges a gap or lies within 12 mm of the edge of the seen surface.
  - Waypoints are never moved by the library; Daniel moves or deletes them in RViz (P3-T4).
  - Prototype (1 mm noise, four shapes): ok poses within 0.86 mm and 2.2 degrees.
  Done 2026-12-15 (`path_generation.py` in `ultrasound_scan_planning`, new apt dependency
  `python3-scipy`, already installed):
  - Build succeeds; `ultrasound_scan_planning` 159 tests (56 new), 0 failures, 0 skipped, in
    27 s. Ten deliberate mistakes in a copy of the module were all caught by the tests.
  - 2026-12-16, before the commit: the "surface turns away" error now says the cause and the fix
    (add a waypoint on the steep part) and has a test (a 40 mm step). Not done (parked): returning
    the path with those poses refused, and an early warning for steep tilts.
  - 2026-12-16, before the commit (decided by Daniel): refused poses keep their point on the path
    and the axes of the local fit (on the 40 mm step they had moved up to 44 mm off the path; now
    every pose is within 1.4 mm of the step). `find_edge_points` vectorised with numpy in chunks
    of 2,000 points: identical result, test file 18 s instead of 64 s.
  - Random paths, 1 mm noise (Sonnet's sample): ok poses within 0.83 mm and 2.2 degrees of the true
    surface and normal on all four shapes; warning poses within 1.18 mm and 8.7 degrees (cylinder,
    near the edge; the test allows 9). Noise-free plane exact within 1e-6.
  - Holes, edge and corners as in the brief: 20 mm hole bridged, 50 mm refused; centre 3 / 10 /
    20 mm inside the plane edge: refused / warning / ok; out and back keeps the orientation.
  - Speed (2026-12-16, arched block, 4,696 points, 0.17 m path, 38 poses): with the first,
    looped edge search one call took 0.53 s, 0.45 s of it the edge search. Vectorised (see below)
    the edge search takes about 0.06 s; without it the call takes 0.08 s. C++ is not needed.
- [ ] **P3-T4 Scan path generator node** (code). ROS wrapper: subscribes to the cloud and to
  clicked points, offers services to generate and clear, publishes `PoseArray`, `Path` and markers.
  Done when: clicking three points in RViz shows a path lying on the surface.
  Note (2026-12-16, from P3-T3): `find_edge_points` was vectorised with numpy inside P3-T3
  (decided by Daniel), so one call costs about 0.14 s instead of 0.53 s. If dragging still feels
  slow, cache the edge points per cloud (they do not depend on the waypoints; small interface
  change), which brings a drag to about 0.08 s. The service
  `/scan/generate_path` returns the text of a `ValueError` from the library in its response
  message, so the user sees why no path was made.
  Agreed with Daniel 2026-12-15 (during P3-T3): every waypoint is an RViz interactive marker
  (Python `interactive_markers`, installed): drag it, or right-click for Delete, Clear all and
  Generate. The same actions also as services (`/scan/clear_waypoints`, new
  `/scan/remove_last_waypoint`). Path poses and waypoints are coloured by the status from P3-T3.
  Decided by Daniel 2026-12-16 (from P3-T3, a 40 mm step): **the node filters.** It never
  publishes a path on `/scan/path_poses` that contains a refused pose, so the executor stays
  unchanged and only sees poses it may execute (`PoseArray` has no status field; the executor
  plans one Cartesian path through all poses). In RViz: refused poses red, warnings orange, ok
  green, with their reason; using `ScanPath.segment_indices`, the waypoint markers of legs with
  refused poses are coloured too, so Daniel sees which clicks to drag or delete. `/scan/generate_path`
  returns in its response message why nothing was published: the refused poses and their
  reasons, or the `ValueError` text from the library.
  Decided by Daniel 2026-12-16: a click from RViz's Publish Point tool is added at the end of the
  waypoint list. To put a waypoint between two others (for example on a steep part, see the
  "surface turns away" error of P3-T3), each waypoint marker's right-click menu has "Insert
  waypoint after this one": a new marker on the surface in the middle of that leg, which Daniel
  then drags. No automatic insertion.
  Rejected for now: carrying statuses to the executor (custom message or second topic; needs a
  message package and C++ changes). Parked: splitting a path into runs of usable poses (retreat,
  free-space move, approach the next run), only if real clouds need it; fits the multi-stage note
  at P8-T2.
- [ ] **P3-T5 End to end in simulation, hovering** (config). Click, generate, plan, execute, with
  the path offset 10 mm above the surface so no contact is needed yet.
  Done when: the simulated probe follows the surface at the offset; tracking error is recorded.
- [ ] **P3-T6 Waypoints from Slicer** (decision D5, then code). Only if D5 is decided for Slicer.

## Phase 4: Slicer pipeline with synthetic images (Jan 18 to Feb 6)

Goal: checkpoint M-A. Everything after the robot pose works on artificial data: image placement,
recording, volume reconstruction, comparison with ground truth, basic segmentation.

- [ ] **P4-T1 Slicer Python basics** (learn, Daniel). `STUDENT_GUIDE.md`, learning block 3.
- [ ] **P4-T2 Slicer module skeleton** (code). Scripted module `UltrasoundScan` in the repo folder
  `ultrasound/slicer_modules/` (Python 3.9, not a ROS package). Connects to the SlicerROS2 node,
  creates the tf lookup, builds the transform hierarchy from `ARCHITECTURE.md`.
  Done when: the module loads, a button creates the hierarchy, and its self-test passes.
- [ ] **P4-T3 Ground-truth phantom volume** (code). Generated volume with inclusions of known
  size and position (spheres, cylinder), placed in the robot base frame at the same pose as the
  simulated phantom.
  Done when: the volume appears in Slicer where the robot scans, and its parameters are stored in one file.
- [ ] **P4-T4 Synthetic ultrasound image generator** (code). On each update, cut the image plane
  defined by the probe pose and `ImageToProbe` out of the phantom volume and show it as a 2D image
  that moves with the probe.
  Done when: moving the robot changes the image, and the image matches the phantom at three checked poses.
- [ ] **P4-T5 Recording** (code). Record image and transform together during a scan (Sequences).
  Done when: a recorded scan replays in Slicer with image and pose in step.
- [ ] **P4-T6 Volume reconstruction** (code). Scripted reconstruction from the recording (SlicerIGSIO).
  Done when: a volume is produced from a simulated sweep.
- [ ] **P4-T7 Comparison with ground truth** (code). Metrics between reconstruction and phantom in
  the scanned region. Include a perturbation experiment: add a known error to `ImageToProbe` and
  show the metrics degrade. (Needed because slicing and reconstructing with the same transform
  always agree; see `STUDENT_GUIDE.md`, "The circularity trap".)
  Done when: a table of metrics for zero and non-zero perturbation exists.
- [ ] **P4-T8 Basic segmentation** (code). Scripted threshold-based segmentation of the
  reconstructed volume; measured inclusion sizes compared with the known sizes.
  Done when: size errors are reported for each inclusion.

## Phase 5: Existing probe mount on the real robot (parallel, complete by Jan 30)

Outline. Opus writes briefs when `LAB_CHECKLIST.md` sections A, B and E are filled.
A mount holding the probe and the camera is already on the robot (lab, 2026-11-28); it is
modelled, not designed.

- [ ] **P5-T1 Measure and document the existing mount** (lab, Daniel). Get its CAD or STL if the
  lab has one, otherwise measure it; weigh mount, probe and camera; note how the probe is clamped
  and where the cables run; recheck the lab's TCP-to-flange matrix. Checks in `STUDENT_GUIDE.md`,
  section 12 "The existing mount".
  Done when: dimensions, masses and the rechecked matrix are written down (non-private parts in the repo).
- [ ] **P5-T2 Real dimensions into the models** (code). xacro, MJCF, SRDF, STL meshes. The Phase 1 tests must still pass.
  Note from P1-T4: the placeholder MuJoCo model uses boxes because MuJoCo read no ASCII STL. With
  binary STL (since P1-T4) the real mount mesh can be the MuJoCo visual geom
  (`contype="0" conaffinity="0"`), shared with the URDF, with simple primitives or convex parts
  for collision and mass and inertia from the YAML.
- [ ] **P5-T3 Payload configuration** (lab). Mass, centre of mass and inertia of mount, probe and
  camera set on the robot. Done when: the external force estimate is near zero at five different free-space poses.
- [ ] **P5-T4 Real bring-up with probe** (lab). Free-space MoveIt2 motion, Slicer mirrors.
- [ ] **P5-T5 Tool-tip check** (lab). Rotate about `probe_tip` while it touches a fixed point.
  Done when: tip wander is measured and recorded.

## Phase 6: Real 3D camera (Feb 1 to Feb 13)

Outline. Needs checklist section C and decision D10.

- [ ] **P6-T1 Camera driver** (lab/config). RealSense D405 driver running on the lab control PC
  (kernel from P2-T6), publishing a point cloud.
- [ ] **P6-T2 Camera-to-flange calibration** (lab). Result stored in the description package.
- [ ] **P6-T3 Surface capture node** (code). Captures one or more clouds, transforms to the base
  frame, crops to the workspace, filters, publishes on `/scan/surface_cloud` (same interface as P3-T1) and saves to a file.
  Note (2026-12-13, from P3-T2): `process_surface_cloud` takes one camera position per call. If one
  view is not enough, extend it to a list of (cloud, camera position): compute and orient the
  normals per scan, then merge, then thin out and smooth once. Check the distance between scans
  where they overlap; a bad calibration (P6-T2) shows the surface as two layers.
- [ ] **P6-T4 Accuracy check** (lab). Touch surface points with the probe tip and compare with the cloud. Done when: the error is recorded.

## Phase 7: Real ultrasound images (Feb 8 to Feb 27)

Outline. Needs checklist section D and decision D6.

- [~] **P7-T1 Decide the image path** (decision D6). Decided for now on 2026-11-28: Telemed
  Echo Wave II in a Windows 11 VM, a "frame sender" program sends images to Ubuntu; PLUS on the
  same VM is tested afterwards. Open: the frame sender program, USB passthrough, frame timestamps.
- [ ] **P7-T2 Live images in Slicer** (code/config), no pose yet. Over the D6 route.
  Also measure the control loop with the VM running (D12).
- [ ] **P7-T3 Fix and document imaging settings** (lab): depth, gain, pixel spacing, set in Echo Wave II.
- [ ] **P7-T4 Spatial calibration** (lab + code): `ImageToProbe`, with residual error reported.
- [ ] **P7-T5 Timing** (decision D11): temporal calibration, or stop-and-go acquisition.
- [ ] **P7-T6 First real reconstruction** (lab): robot guided by hand over the phantom, images
  recorded with poses, volume reconstructed. This is checkpoint M-B and needs no path planning.

## Phase 8: Contact-controlled scanning (Feb 15 to Mar 19)

Outline. The simulation part (T1 to T4) needs no lab and may start earlier if Phase 4 finishes early.

- [ ] **P8-T1 Decide the control strategy** (decision D7), after reading the repo's impedance controllers.
- [ ] **P8-T2 Contact scan executor in simulation** (code): switch controllers, stream the target pose along the path, log the force estimate.
  Note (2026-12-08, from the P2-T4 discussion): before writing this brief, decide whether to use
  MoveIt Task Constructor (MTC). A contact scan is a multi-stage task (approach, touch down, scan
  under impedance, lift off), which MTC models as stages planned together; it would also replace
  P2-T4's two separate `execute()` calls and their abort gap. MTC is not installed
  (`sudo apt install ros-humble-moveit-task-constructor-core`, 0.1.3 available; needed on the lab
  PC too). It does not replace the plan/execute gate, speed guard or abort. Alternative: keep
  `MoveGroupInterface` plus our own `ExecuteTrajectory` action client (planned for P8 anyway).
  The Pilz planner, named here as a third option, was dropped on 2026-12-11 (P2-T5.5).
- [ ] **P8-T3 Tuning in simulation** (code/config): stiffness and offset against resulting force; force plot.
  Note (2026-12-16, from P3-T3): the path is planned on the surface as the camera saw it before
  contact; how deep the probe sinks into soft material is the controller's job (force is roughly
  stiffness times depth), not the path's. Pressing also squashes the tissue under the probe, so a
  reconstructed volume can come out flattened against the true phantom: keep the contact force
  low and steady, record it, and report it next to the volume errors (P9). The real phantom's
  stiffness is not known yet.
- [ ] **P8-T4 Safety layer** (code): force limit, speed limit, workspace bounds, watchdog, each proven by a deliberate fault in simulation.
- [ ] **P8-T5 Real robot on a rigid dummy, then the phantom** (lab): low stiffness first; force checked against a scale.
  Note (2026-12-11, from P3-T1.1): before any real-robot scan, decide the scale of MoveIt's
  phantom. At 0.95 MoveIt may plan a motion 3 to 7 mm into the real surface.
- [ ] **P8-T6 Force regulation** (stretch).

## Phase 9: Integration, evaluation, segmentation (Mar 15 to Apr 3)

- [ ] **P9-T1 Full real pipeline on the abdomen phantom** (lab). Checkpoint M-C.
- [ ] **P9-T2 Experiment protocol and recording** (config): every run stores rosbag, Slicer scene, settings and git commit.
- [ ] **P9-T3 Evaluation metrics** (code): see `ROADMAP.md`, "What the thesis measures".
  Note (2026-12-16): report the contact force of each run next to its volume errors; pressing
  squashes the tissue (see the note at P8-T3).
- [ ] **P9-T4 Segmentation of real volumes** (code).
  - Possible subtask (added 2026-12-11 at Daniel's request): **try a newer Slicer**, only if
    segmentation in Slicer 5.6.2 is not good enough. Download a ready-made Slicer (5.10 or newer;
    5.12.4 was the newest on 2026-12-11) as a separate copy next to 5.6.2, not an upgrade: save the
    reconstructed volume as `.nrrd` in 5.6.2 and open it there. Main gain: the nnInteractive
    extension (click-based AI segmentation), which cannot run in 5.6.2 (needs Python 3.11+).
    SlicerROS2 v1.2 works with 5.6.2 (D14, 2026-12-13), so nothing needs a newer Slicer earlier.
- [ ] **P9-T5 Arm scan demonstration** (stretch, lab): only with supervisor approval and the P8-T4 limits proven.

## Phase 10: Writing and buffer (Apr 4 to May 1)

- [ ] **P10-T1 Thesis text complete** (Daniel). Writing starts in January; this phase finishes it.
- [ ] **P10-T2 Repeat any experiment whose data is weak.**
- [ ] **P10-T3 Clean repository, final README, tagged release.**

---

## Cut lines (if behind schedule, drop in this order)

1. P9-T5 arm demonstration.
2. P8-T6 force regulation: keep plain impedance contact.
3. P3-T6 waypoints from Slicer: keep RViz clicking.
4. Multi-view camera capture: one view only.
5. P7-T5 temporal calibration: use stop-and-go acquisition.
6. Automated segmentation: do it by hand in Slicer's Segment Editor and report it as manual.

Never cut: R0, M-B, the safety layer P8-T4, the evaluation P9-T3.

## Change log

- 2026-11-17: initial plan written (Fable 5.2) from the setup investigation and discussion with Daniel.
- 2026-11-18: Claude Code setup (`CLAUDE.md`, `.claude/`) moved into the repo; P0-T5 reduced to updating paths.
- 2026-11-19: P0-T1 done; Daniel decided D1, D2 and D3 as proposed.
- 2026-11-21: P0-T2 done in `~/ros2_ws_3`; P0-T3's packages installed early. From now on `~/ros2_ws_3` is the main workspace.
- 2026-11-21: P0-T5 done; a new session in `~/ros2_ws_3` loads the Claude Code setup.
- 2026-11-21: P0-T6 done; test baseline in `docs/project/TEST_BASELINE.md`. `franka_description_urdf_tests` fails on the moved xacro path.
- 2026-11-21: Fixing `urdf_tests.py` added to P0-T4 (Daniel approved the `franka_*` change). cppcheck for our C++ package added to P0-T7.
- 2026-11-21: P0-T4 done; Slicer mirrors the MuJoCo Panda from `~/ros2_ws_3`. D14 (SlicerROS2 upgrade) added as open.
- 2026-11-21: P0-T3 done; MoveIt2 plans and executes on the MuJoCo Panda. Locale fix in `~/start_env.sh`.
- 2026-11-23: P0-T7 done; package skeleton under `ultrasound/`. Daniel decided D4 and D8 as proposed.
- 2026-11-24: P0-T8 done; the 2026-11-13 tf "failure" is a startup delay in Slicer, not a fault.
- 2026-11-24: P0-T9 done; Slicer with SlicerIGT/SlicerIGSIO starts through the `SlicerWithSlicerIGT` launcher.
- 2026-11-28: P0-T10 first lab answers copied into `LAB_CHECKLIST.md`. Daniel decided D6 for now
  (Windows VM route). Added P2-T6 (workspace on the lab PC) and P2-T7 (robot upgrade to 4.2.2) as
  prerequisites of R0; Phase 5 now models the existing mount; P1-T2 gets datasheet defaults.
- 2026-11-30: P1-T2 done; placeholder probe, mount and camera in `ultrasound_probe_description`.
  Dimensions moved from xacro properties to one YAML file.
- 2026-12-04: P1-T3 done; generated MuJoCo model with probe. First change to Franka C++ code:
  sim `O_T_EE` now uses the end-effector site (`robot_sim.cpp`, `ARCHITECTURE.md` section 9).
- 2026-12-05: P1-T4 done; `probe_sim.launch.py` starts the probe simulation. Probe meshes switched
  to binary STL (RViz refused ASCII).
- 2026-12-06: P1-T5 done; `probe_pose_publisher` publishes `/scan/probe_pose`.
- 2026-12-06: P1-T6 done; SlicerROS2 tf lookup verified (m x 1000, no axis flip).
- 2026-12-07: P2-T2 done; MoveIt2 plans and executes for `probe_tip` in MuJoCo
  (`probe_sim_moveit.launch.py`, group `panda_probe`). Two-Panda setup dropped for this project.
- 2026-12-08: P2-T3 done; table and phantom in MoveIt's planning scene from
  `config/planning_scene.yaml` (C++ node `planning_scene_publisher`, D4 language settled).
- 2026-12-10: P2-T4 done; `scan_path_executor` plans on `/scan/plan` (ready, IK-seeded approach,
  Cartesian path) and moves only on `/scan/execute`.
- 2026-12-10: Added P2-T5.5 (Pilz planner, compared with OMPL using P2-T5's measurement) at
  Daniel's request, after the P2-T4 run showed different arm motions for the same poses.
- 2026-12-10: P2-T5 done; package `ultrasound_scan_analysis` records a run (rosbag) and reports
  tracking error and line deviation. Test line in sim: 1.26 mm RMS, 3.05 mm max tracking error.
- 2026-12-10: P2-T5 found that `max_acceleration_scaling` had no effect (no joint acceleration
  limits). Added and finished P2-T5.1: `config/probe_joint_limits.yaml` (25 % of libfranka's
  limits). Scan line now 0.84 mm RMS, 1.74 mm max tracking error.
- 2026-12-11: P2-T5.5 (Pilz planner) dropped by Daniel: redundant since P2-T4 addendum B, and
  stop-and-go does not need it. Reasons at the task.
- 2026-12-11: Phase 3 started early. P3-T1 done; `synthetic_surface_publisher` publishes
  `/scan/surface_cloud`, and MuJoCo shows the same shape. Added P3-T1.1 (MoveIt's phantom in the
  shape of the cloud), because its box catches the clicks meant for the cloud.
- 2026-12-11: P3-T1.1 done; MoveIt's phantom is a mesh of the chosen shape at 0.95 size, so clicks
  in RViz reach the cloud.
- 2026-12-13: Daniel decided D14: SlicerROS2 upgraded to v1.2 (own workspace `~/ros2_ws_slicer_v12`,
  Slicer stays 5.6.2). `start_slicer` now starts it with SlicerIGT/SlicerIGSIO instead of using the
  `SlicerWithSlicerIGT` launcher. An actual volume reconstruction with it is still to be tried
  before P4-T6.
- 2026-12-13: P3-T2 done; `surface_processing.py` turns the cloud into clean points with outward
  normals. Daniel chose Open3D for it, a new apt dependency.
- 2026-12-15: P3-T3 started; the brief replaces `WORKFLOW.md` example 2 (across mode, contact
  rule, per-pose status). P3-T4 gets interactive markers for editing waypoints. D5 got a proposed
  note: click waypoints in the camera image (Phase 6).
- 2026-12-15: P3-T3 done; `path_generation.py` turns waypoints into `probe_tip` poses with a status
  each. New apt dependency `python3-scipy` (already installed).
