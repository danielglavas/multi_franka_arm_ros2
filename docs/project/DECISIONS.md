# Decisions

Status values: **decided** (Daniel agreed), **proposed** (recommended, awaiting Daniel),
**open** (needs information first). When a decision changes, keep the old entry and add the new
one below it with the date, so the thesis can explain why.

Only Daniel moves a decision to "decided". Opus may add entries and recommendations.

| ID | Topic | Status | Needed by |
|---|---|---|---|
| D1 | Base repository | decided 2026-11-19 | Phase 0 |
| D2 | Workspace for the new base | decided 2026-11-19 | Phase 0 |
| D3 | Simulation: MuJoCo or fake hardware with RViz | decided 2026-11-19 | Phase 0 |
| D4 | Languages | decided 2026-11-23 | Phase 1 |
| D5 | Where waypoints are clicked | proposed | Phase 3 |
| D6 | How ultrasound images reach Slicer | decided 2026-11-28 (for now) | Phase 7 |
| D7 | Contact control strategy | proposed | Phase 8 |
| D8 | Own code in separate packages | decided 2026-11-23 | Phase 0 |
| D9 | Where synthetic images are generated | proposed | Phase 4 |
| D10 | Camera model and driver | open | Phase 6 |
| D11 | Continuous or stop-and-go acquisition | open | Phase 7 |
| D12 | Slicer on the robot PC or a second PC | open | Phase 5 |
| D13 | Calibration method for image-to-probe | open | Phase 7 |
| D14 | Upgrade SlicerROS2 from `e7bf7fe` to v1.2 | decided 2026-12-13 | before Phase 3 (D5) or Phase 4 |

---

## D1 Base repository (decided: switch to `tenfoldpaper/multipanda_ros2`)

**Decided 2026-11-19 by Daniel:** switch to `tenfoldpaper/multipanda_ros2`, as proposed.

Found on 2026-11-17 by reading both repositories (not built or run):

- The current fork's `humble` is an old snapshot (July 2024) of the maintained repo, which has
  111 newer commits, the latest from 2026-10-28.
- Same targets: Humble, Panda, libfranka 0.9.2, Eigen 3.3.9. Needs MuJoCo 3.2.0 (installed: 3.1.6)
  and the `mujoco_ros_pkgs` fork as a submodule (branch `wip_ros_control_humble`).
- Gains: MoveIt2 on MuJoCo (`sim_moveit.launch.py`), a gripper-less Panda, impedance controllers
  commanded over topics for sim and real, fixes to the simulated external force, sim cameras.
- Costs: different simulation structure and file layout; STL mesh change must be redone; no
  Cartesian command interface in simulation.

Alternative: stay on the current fork and write the MoveIt2-on-MuJoCo launch ourselves.
Why switch: the missing pieces are exactly the ones this project needs, and the cost of switching
grows with every commit.

## D2 Workspace (decided: new `~/ros2_ws_3`, keep `~/ros2_ws_2` until the new one drives Slicer)

**Decided 2026-11-19 by Daniel:** use a new workspace `~/ros2_ws_3`, as proposed.

Alternative: update `ros2_ws_2` in place. Rejected because the working sim-to-Slicer setup would
be gone until the new one runs. Install MuJoCo 3.2.0 into its own folder so both workspaces work.

## D3 Simulation (decided: MuJoCo as the stand-in robot, RViz as a viewer on top)

**Decided 2026-11-19 by Daniel:** MuJoCo is the simulation. RViz stays in use as a viewer, also
on its own for use cases where no simulation is needed.

RViz only displays. The real choice is fake hardware (joints jump to commands, no physics) or
MuJoCo. MuJoCo is needed because contact force is in scope, and it exposes the same controllers
as the real robot. Fallback for planning-only work if MuJoCo tracking is troublesome: fake hardware.

## D4 Languages (decided 2026-11-23: Python for planning nodes and Slicer; C++ for the MoveIt2 executor and controllers)

Daniel confirmed the proposal on 2026-11-23, while P0-T7 was being prepared. The language of
`planning_scene_publisher` (P2-T3) was left to its brief; Daniel chose C++ on 2026-12-07, so the
MoveIt dependencies and CMake set up there are reused by the P2-T4 executor.

- Python is quicker to learn and test, and the planning maths is not time-critical.
- MoveIt2 on Humble has no official Python API (`moveit_py` came later), so the executor uses the
  C++ `MoveGroupInterface`.
- Fallback if C++ becomes a time sink: call MoveIt2's planning service and execution action from
  Python directly, or use the third-party `pymoveit2`.

## D5 Waypoint input (proposed: RViz first, Slicer later if time allows)

- RViz: the "Publish Point" tool already publishes a clicked 3D point on a point cloud. No new code.
- Slicer: one user interface for the whole thesis, but SlicerROS2 has no point cloud type, so the
  surface would have to be exported to a file and loaded in Slicer, and waypoints sent back as a pose array.
- The generator takes waypoints on a topic either way, so the second option can be added without rework.

### D5 update 2026-12-13 (still proposed: the Slicer option became easier)

The statement above that SlicerROS2 has no point cloud type no longer holds: v1.2 (D14) shows a
`PointCloud2` topic in Slicer without a file export. Our Slicer module would have to scale the
points to millimetres and place them in the right frame itself (`ARCHITECTURE.md` section 7).
Tested only with a 200-point demo cloud, not with a camera-sized one.

### D5 note 2026-12-15 (still proposed: a third option for Phase 6)

From the P3-T3 discussion. RViz clicks stay for Phase 3; P3-T4 adds draggable waypoint markers.
For the real camera (Phase 6) a third option: click in the 2D colour image. Pixel (u, v) with the
aligned depth d gives `X = (u - cx) d / fx`, `Y = (v - cy) d / fy`, `Z = d` in the optical frame;
tf to `panda_link0` with the camera pose at the time of the image; then onto the processed surface.
The generated path can be drawn back onto the image. Pixels without depth: nearest valid depth, or
refuse.
- `rqt_image_view` 1.2.0 on this PC contains mouse-publishing functions (seen in the library, not
  run), so a small node may be enough.
- Later option: a textured mesh from the depth image, clicked in Slicer (SlicerIGT "Texture Model",
  not verified).
- Not checked: how well the D405's depth lines up with its colour image at close range, and how
  many phantom pixels lack depth. One recording of the phantom in the lab answers both.

## D6 Ultrasound image path into Slicer (open)

Needs `LAB_CHECKLIST.md` section D. Options, to be judged once the machine is known:

| Option | Fits when | Concerns |
|---|---|---|
| PLUS toolkit and OpenIGTLink into Slicer | The machine or a frame grabber is supported by PLUS | Many vendor interfaces are Windows-only; Linux support must be checked; SlicerOpenIGTLink must be built for this Slicer |
| Frame grabber as a video device, read in ROS, bridged to Slicer | Machine has a video output | SlicerROS2 has no image type: needs a ROS-to-OpenIGTLink bridge or an added message type |
| Frame grabber read directly inside Slicer (Python) | Simplest hardware, one PC | Timestamps are Slicer's own; needs care for timing |
| Record on the machine, load files afterwards | Nothing live is possible | No live view; timing must come from stop-and-go |

Whatever is chosen, image timestamps and pose timestamps must be comparable (see D11).

### D6 update 2026-11-28 (decided for now: Telemed software in a Windows VM, frame sender to Ubuntu)

**Decided 2026-11-28 by Daniel, for now:** use the route a former student already used in the lab.

The lab system turned out to be a Telemed MicrUs Pro-L40S (P0-T10). Its beamformer sits inside the
probe, which connects to a computer by USB-C: there is no separate machine and no video output, so
the frame grabber options above do not apply. Telemed's software and drivers exist for Windows
(Echo Wave II) and Android (Echo Wave A) only; PLUS supports Telemed on Windows only.

| Option | Fits when | Concerns |
|---|---|---|
| Telemed Echo Wave II in a Windows 11 VM on Ubuntu; a small "frame sender" program sends images over TCP/IP to Ubuntu | Already worked in this lab | USB passthrough into the VM; unknown whether frames carry timestamps; the program must be obtained |
| Android app (Echo Wave A) made to run on Ubuntu | No Windows needed | Android app has B mode only (Windows: B, M, B+M); unclear if it can run or be changed |

Why the VM route: the Windows application offers more imaging options, and the route is known to
work here. Still to find out (in the private lab notes as TODO): the frame sender program and its
source, how USB was passed to the VM, and whether each frame has a timestamp (D11 depends on it).
A later option on the same VM: PLUS (Telemed device) sending to Slicer over OpenIGTLink.
Plan: start with the frame sender (known to work here), then test PLUS on the same VM.

| | Frame sender | PLUS on the VM |
|---|---|---|
| Status | Worked in this lab; program and source still to be obtained | PLUS device `TelemedVideo`, tested by PLUS with MicrUs; MicrUs Pro not named, untested here |
| Into Slicer | Own TCP/IP format: needs our own receiver (ROS or Slicer Python) | OpenIGTLink: Slicer reads it with the SlicerOpenIGTLink extension, which is not built for our Slicer 5.6.2 yet |
| Timestamps | Unknown | Each frame gets an acquisition timestamp (general PLUS behaviour, not checked on the Telemed page) |
| Imaging settings | Probably in Echo Wave II (unknown) | PLUS sets a subset (depth, frequency, gain, power, focus); PLUS docs advise Telemed software for the rest |
| Extras | None known | Recording to file; fCal for image-to-probe calibration (relevant to D13) |

Open for PLUS: whether Echo Wave II and PLUS can use the probe at the same time or only one after
the other, and whether PLUS works over USB passthrough in the VM.

### D6 note 2026-12-13 (route unchanged)

SlicerROS2 v1.2 (D14) has an image type, unlike the version the first table was written for. A
receiver that publishes the frame sender's images as `sensor_msgs/Image` could therefore show them
in Slicer without OpenIGTLink. From reading the code, not tested: the message's timestamp is not
passed on (matters for D11), the image may appear upside down, and the pixel spacing must be set
by us.

## D7 Contact control (proposed: MoveIt2 for the approach, Cartesian impedance for the scan)

- Position-controlled trajectories in contact make the Panda stop with reflex errors, and give no control over force.
- Under impedance control the commanded pose lies slightly below the surface; force is roughly
  stiffness times that depth. Low stiffness along the probe axis, higher sideways.
- Stretch (P8-T6): add a force term along the probe axis regulated on the estimated external force.
- Open detail: which controller from the repo, and how the executor switches controllers. Decide in P8-T1 after reading the code.

## D8 Own packages (decided 2026-11-23: all new code under `ultrasound/` in this repo)

Daniel confirmed the proposal on 2026-11-23, while P0-T7 was being prepared.

Alternative: a separate repository for our packages. Simpler history, but two repos to keep in
step. One repo with a clear folder is enough unless the base is switched again.

## D9 Synthetic images (proposed: generated inside Slicer)

The image is cut out of a known volume at the probe pose by a Slicer module. No image transport
is needed, so Phase 4 does not depend on D6. Limitation: this cannot reveal a wrong transform by
itself (see the circularity note in `STUDENT_GUIDE.md`).

## D10 Camera (open)

Needs checklist section C: exact model, minimum working distance, whether its driver runs on the
realtime kernel. The mount design depends on the working distance.

### D10 update 2026-11-28 (still open: the model is known, the driver is not)

The lab camera is an Intel RealSense D405 and is already on the existing mount (P0-T10). From the
D400 datasheet: passive stereo with no IR projector; minimum distance 70 mm at 848x480 and 100 mm
at 1280x720; ideal range 7 to 50 cm; USB 3.1 Micro-B. A mount design no longer depends on it.
Still open: whether the RealSense driver (librealsense and the ROS 2 wrapper) runs on the lab
control PC and its kernel (P2-T6, P6-T1).

## D11 Acquisition timing (open)

- Continuous: robot moves while images stream. Needs the delay between image and pose streams measured.
- Stop-and-go: robot stops at each pose, one image is taken. Slower, but timing no longer matters.
- Recommendation once images work: start with stop-and-go to get M-B, then try continuous.

## D12 Slicer PC (open)

Slicer, RViz and MuJoCo load the same PC that runs the 1 kHz robot control loop. If the real robot
reports communication errors while Slicer runs, move Slicer to a second PC on the same network
(ROS 2 needs the same `ROS_DOMAIN_ID` on both). Decide after P2-R0.

### D12 update 2026-11-28 (still open)

Facts from P0-T10: the robot is controlled by a separate Ubuntu lab PC, not this laptop. The
image path (D6) adds a Windows 11 VM running the Telemed software, which is a heavy load on
whichever PC hosts it. Options now: everything on the lab PC; the VM (and Slicer) on a second
PC, sending images over the network; or Slicer on this laptop. Measure the control loop with the
VM running (P7-T2) before deciding. Whether a second PC is available is checklist item F.

## D13 Image-to-probe calibration method (open)

Depends on what phantoms and tools the lab has (checklist section D). Candidates: a point target
imaged from many robot poses; a wire phantom; a method provided by PLUS. The robot is the tracker.
2026-11-28: the lab's calibration tools are still unknown (checklist D). If PLUS runs on the
Windows VM (D6), its calibration tool fCal becomes available.

## D14 SlicerROS2 version (decided 2026-12-13: upgrade to v1.2)

Added 2026-11-21 during P0-T4. Facts from `git fetch` and reading upstream `rosmed/slicer_ros2_module`
(not built or tested here):

- **Installed:** `main` at `e7bf7fe`, built against Slicer 5.6.2 on Humble, with an uncommitted
  workaround in `MRML/CMakeLists.txt` (the `rosbag2_interfaces` services `Play`, `SplitBagfile` and
  `Stop` are commented out). It loads every link mesh with `vtkSTLReader`, so the Panda needs STL
  visual meshes (done in P0-T4). It colours each link from the URDF `<material>`, or grey without one.
- **Upstream `main`:** now `4f52f10` (release v1.2, 145 commits newer). It includes:
  - DAE loading through Assimp, with one mesh per colour (v1.1, commit `c1de4b6`). The Panda
    would show its real colours with no STL files.
  - `PointCloud2` subscribers.
  - A `ROS2MotionControl` module: MoveIt planning **and execution** from Slicer, IK, trajectories, obstacles.
  - The build moves into the colcon workspace instead of the Slicer build tree.
- **Tested upstream on:** Ubuntu 24.04, Jazzy, Slicer 5.10 and 5.12. v1.0 is described as the last
  version known to work on 20.04 and tested on 22.04. Nothing says Humble or Slicer 5.6 still work.
- The rosbag2 lines our workaround comments out are still on upstream `main`, so the workaround would still be needed.
- New dependencies: `assimp` (`libassimp-dev` 5.2.2 is installed) and MoveIt libraries (installed through apt).

| Option | For | Against |
|---|---|---|
| Stay on `e7bf7fe` | Known to work here; nothing to rebuild | Grey or one-colour links; no point clouds; no MoveIt in Slicer |
| Upgrade to v1.2 against Slicer 5.6.2 | Colours, point clouds, MoveIt tools; current upstream | Unknown if it builds on Humble and 5.6.2; motion execution from Slicer must be covered by the safety rules |
| Upgrade Slicer to 5.10+ as well | Matches upstream's tested versions | Several-hour source build on 7 GB RAM; SlicerIGSIO/SlicerIGT (P0-T9) rebuilt too |

Why it matters beyond colours:
- D5 assumes "SlicerROS2 has no point cloud type". That is no longer true in v1.1+.
- MoveIt planning from Slicer could replace part of P3-T6 and help Phase 4.

Recommendation: decide after a **test build** of v1.2 against Slicer 5.6.2 in a separate copy of
the module, so the working install is not touched. If it builds and the Panda shows from the DAE
files, the STL change in `franka_description` can be undone by switching the 11 paths back.

### D14 update 2026-12-13 (decided: upgrade to v1.2, keep Slicer 5.6.2)

**Decided 2026-12-13 by Daniel:** upgrade to SlicerROS2 v1.2, after the test build worked.

- **Where:** own workspace `~/ros2_ws_slicer_v12` (tag `v1.2`, `8ae3e65`). It no longer installs into
  the Slicer build tree. `start_slicer` in `~/start_env.sh` starts it together with SlicerIGT and
  SlicerIGSIO. Build steps: `LAB_PC_SETUP.md`, Part J.3.
- **Humble patch:** 15 added and 14 removed lines in 5 files: 7 MoveIt includes from `.hpp` to `.h`,
  `plan.trajectory` to `plan.trajectory_` (4 places), the 3 rosbag2 services commented out as
  before, and a missing `#include <cstring>`. Uncommitted in that workspace.
- **Linker:** the standard `ld` got stuck (53 minutes, stopped by hand) on a link command that lists
  about 9800 libraries, only 435 of them different. `gold` (already installed) needs about 1 second.
- **Tested with the probe simulation:** the Panda appears in Slicer and follows MuJoCo; a demo point
  cloud shows; Volume Reconstruction, SequenceIO and Sequences load next to v1.2.
- **Not tested:** live images, MoveIt planning from Slicer, a camera-sized point cloud, DAE meshes
  (the STL paths stay for now), and an actual volume reconstruction.
- **Safety:** the `ROS2MotionControl` module can execute motions. Use it only in simulation until
  the safety rules cover it.
- **Fallback:** the previous files are in `~/slicer/old_slicerros2`, their source in `~/ros2_ws`.

Alternatives: staying on `e7bf7fe` (no point clouds or images in Slicer), or also upgrading Slicer
to 5.10+ (hours of building and too little free disk space, with little gain for this project).
