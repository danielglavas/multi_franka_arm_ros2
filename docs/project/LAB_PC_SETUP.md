# Lab PC setup (P2-T6) and robot upgrade (P2-T7)

Step-by-step guide for the lab PC that controls the real Panda. It replaces Daniel's laptop notes
("Environment steps", April to November 2026) with the steps that are still needed for this
project, in order, with every version pinned.

Written 2026-12-08 from: Daniel's notes, the laptop's actual state (`dpkg`, apt history,
CMake caches, `~/start_env.sh`), this repo's `README.md` and `tools/Dockerfile`, and the
upstream pages listed under "Sources". Nothing in this guide has been run on the lab PC yet.

**This file is public.** Do not write the lab PC's user name, IP addresses, network card names,
the Desk login or Franka World account details here. Write them into
`~/ros2_ws_3/src/lab_private/lab_checklist_fill_in.txt`. This guide uses placeholders such as
`<fci-ip>`.

**Safety.** Parts A to G never move the robot. Part H (`communication_test` **moves the arm**)
and Part I (system upgrade) involve the robot: do them only with the lab's permission, with the user stop in
reach, and following the lab rules.

---

## 0. Versions (the compatibility contract)

Everything below must match. A different version of any row is the most likely reason for a
build failure or a robot that refuses to connect.

| Component | Version | Why exactly this one | Where it goes on the lab PC |
|---|---|---|---|
| Ubuntu | 22.04 LTS (jammy) | ROS 2 Humble debs exist only for 22.04 | (system) |
| Kernel | Ubuntu Pro `realtime` (PREEMPT_RT), 5.15 | libfranka needs a PREEMPT_RT kernel for the 1 kHz loop | (system) |
| ROS 2 | Humble, apt | the whole repo is Humble-only | `/opt/ros/humble` |
| MoveIt2 | 2.5.x from apt (laptop: 2.5.10) | Humble's release; installed by `rosdep` | `/opt/ros/humble` |
| libfranka | **0.9.2** | the version this repo (tenfoldpaper base) is tested with; needs robot system ≥ 4.2.1 | `~/Libraries/libfranka-0.9.2` |
| Panda robot system | **4.2.2** (now 4.2.0) | libfranka ≥ 0.9.1 needs system ≥ 4.2.1 (robot server version 5) | (robot, Part I) |
| MuJoCo | **3.2.0** | `mujoco_ros` asks for exactly `find_package(mujoco 3.2.0)` | `~/Libraries/mujoco-3.2.0` |
| Eigen | **3.3.9** | the multi-mode controller does not compile with Eigen 3.4 (repo `README.md`) | `~/Libraries/eigen-3.3.9` |
| DQ Robotics (C++) | `libdqrobotics` from the **release** PPA | used by `panda_motion_generators` | `/usr/lib` (apt) |
| `mujoco_ros_pkgs` | submodule at `b3a65f3` (tenfoldpaper fork, branch `wip_ros_control_humble`) | pinned by this repo | inside the repo |
| gcc / CMake | 11.4 / 3.22.1 (Ubuntu 22.04 defaults) | what the laptop builds with | (system) |

Only needed if Slicer runs on the lab PC (Part J, decision D12):

| Component | Version | Note |
|---|---|---|
| 3D Slicer | **v5.6.2**, built from source, Qt5 from apt | SlicerROS2's current docs target Jazzy and Slicer 5.10/5.12: do **not** follow them for Humble |
| SlicerROS2 | `rosmed/slicer_ros2_module` at tag **`v1.2`** + the Humble patch | see D14 |
| SlicerIGSIO | **`96ec83b`** | the commit the laptop builds |
| SlicerIGT | **`20ff7ab`** (2023-12-01) | newer commits do not build against Slicer 5.6.2 |

### Ground rules for a shared lab PC

The lab PC may already be used by other people and projects, and may already have its own
libfranka, Eigen or MuJoCo. So this guide differs from the laptop on purpose:

- **Project libraries go into `~/Libraries/<name>-<version>`, not `/usr/local` or `/opt`.**
  This needs no `sudo`, cannot replace someone else's version, and is removed by deleting one
  folder. It is also how the upstream `tools/Dockerfile` installs them. The laptop instead has
  libfranka in `/usr/local` (and a second copy as a `.deb` in `/usr`), Eigen in `/opt` and an
  old MuJoCo 3.1.6 in `/usr/local`. That works there, but on a shared PC it would affect others.
- **`sudo` only for apt, the realtime kernel and the realtime group.** Daniel runs these.
- **Never remove or upgrade a package that is already on the lab PC** (for example
  `libeigen3-dev` or `ros-humble-libfranka`) without asking whoever administers the PC.
- **Record before changing.** Part A only reads.

---

## A. Survey the lab PC (read only, about 10 minutes)

Run each line and write the answers into `lab_private/lab_checklist_fill_in.txt`. Then copy the
non-private ones (Ubuntu, kernel, ROS, versions) into `LAB_CHECKLIST.md`.

```bash
lsb_release -ds                          # Ubuntu version
uname -a                                 # kernel; realtime shows "PREEMPT_RT" or "-realtime"
cat /sys/kernel/realtime 2>/dev/null     # 1 = realtime kernel
nproc; free -h; df -h ~                  # cores, RAM, free disk space in home
ls /opt/ros                              # ROS 2 distributions installed
groups                                   # is "realtime" listed?
ulimit -r -l                             # realtime priority and locked memory limits
dpkg -l | grep -E 'libfranka|ros-humble-libfranka|libeigen3-dev|dqrobotics|mujoco'
ls /usr/local/lib | grep -E 'franka|mujoco'; ls /usr/local/lib/cmake /usr/local/share/eigen3 2>/dev/null
nvidia-smi 2>/dev/null | head -4         # NVIDIA driver (matters for the realtime kernel)
cat ~/.bashrc | grep -vE '^\s*#' | grep -E 'source|export'   # does it already source something?
```

Decide from the answers:

| Finding | What to do |
|---|---|
| Ubuntu 22.04 | go on |
| Ubuntu 20.04 or 24.04 | **stop.** This workspace is Humble-only. Reinstalling the OS of a lab PC is the lab's decision. Fallback: the upstream Docker image (`tools/setup_env`, then `./run`), which pins the same versions on top of the host's realtime kernel. Talk to Claude before starting either. |
| Free disk space < 30 GB | workspace + libraries need about 1 GB; Slicer (Part J) needs about 15 GB. Ask for space first |
| Kernel not realtime | Part B.2 |
| `realtime` group missing or `ulimit -r` is not 99 | Part B.3 |
| `/opt/ros/humble` missing | Part C |
| A libfranka (any version) already installed | leave it. Our build is pointed at ours explicitly; check in F.4 that ours was used |
| `ros-humble-libfranka` installed | same, and expect F.4 to need `-DFranka_DIR` (see there) |
| `~/.bashrc` sources another workspace | do not source two workspaces in one terminal. Use `start_env.sh` (Part E) in a fresh terminal |

Also ask in the lab: who else uses ROS 2 on this PC or this network (checklist item A,
`ROS_DOMAIN_ID`), and who else uses the robot with which libfranka version (needed for Part I).

---

## B. Operating system (skip each step the survey shows as done)

### B.1 Updates

```bash
sudo apt update && sudo apt upgrade
```
The ROS docs warn that on 22.04 the `systemd` and `udev` packages must be up to date
before ROS is installed. Reboot if a new kernel came in.

### B.2 Realtime kernel (Ubuntu Pro)

A free personal Ubuntu Pro subscription allows 5 machines. On a lab PC, ask first whose
subscription to attach (yours, or the lab's).

```bash
sudo apt install ubuntu-pro-client     # usually installed already
sudo pro attach                        # prints a link and code to confirm in the browser
sudo pro enable realtime-kernel        # generic variant; answers "y" to disabling Livepatch
sudo reboot
```
Check after the reboot: `uname -a` contains `PREEMPT_RT` and `cat /sys/kernel/realtime` prints `1`.

From the laptop:
- NVIDIA drivers (DKMS) sometimes do not build for the realtime kernel after an update. Then boot
  the generic kernel from the GRUB "Advanced options" menu, finish the update, and boot back
  into the realtime kernel.
- Keep the generic kernel installed as a fallback.

### B.3 Realtime permissions for libfranka

```bash
sudo addgroup realtime
sudo usermod -a -G realtime $(whoami)
```
Add to `/etc/security/limits.conf` (with `sudo nano`):
```
@realtime soft rtprio 99
@realtime soft priority 99
@realtime soft memlock 102400
@realtime hard rtprio 99
@realtime hard priority 99
@realtime hard memlock 102400
```
Log out and in again, then check that `ulimit -r -l` prints `99` and `102400`.

**Why 99 and not 98:** the ROS 2 real-time tutorial advises at most 98. But libfranka 0.9.2 asks
the kernel for the highest priority (`sched_get_priority_max(SCHED_FIFO)`, i.e. 99,
`src/control_tools.cpp`), and `franka_hardware` uses `RealtimeConfig::kEnforce`. With a limit of
98 it fails with "unable to set realtime scheduling". This answers the open point in the laptop
notes: keep 99, as Franka's docs say.

### B.4 CPU frequency scaling off (recommended by Franka)

Power saving changes the CPU clock and can make the control loop miss its 1 ms deadline.
```bash
sudo apt install cpufrequtils
cpufreq-info | grep -E 'governor|current CPU'    # look at the current governor
```
If the governor is `powersave`:
```bash
sudo systemctl disable ondemand
sudo systemctl enable cpufrequtils
sudo sh -c 'echo "GOVERNOR=performance" > /etc/default/cpufrequtils'
sudo systemctl daemon-reload && sudo systemctl restart cpufrequtils
```
This is a system-wide change. Check with whoever administers the PC if it is shared.

---

## C. ROS 2 Humble (skip if `/opt/ros/humble` exists)

From the current Humble install page. The apt key is now installed by the `ros2-apt-source`
package (the older keyring commands in Daniel's notes are outdated).

```bash
locale                                   # must show UTF-8
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade
sudo apt install ros-humble-desktop      # NOT --install-suggests (installs gigabytes of extras)
sudo apt install ros-dev-tools           # colcon, rosdep, vcstool
sudo rosdep init                         # only if /etc/ros/rosdep/sources.list.d/ is empty
rosdep update                            # as yourself, without sudo
```
Do **not** add `source /opt/ros/humble/setup.bash` to `~/.bashrc` on a shared PC. `start_env.sh`
(Part E) sources it.

Quick check, in two terminals: `ros2 run demo_nodes_cpp talker` and `ros2 run demo_nodes_py listener`.

---

## D. Libraries (about 30 to 60 minutes)

Use roughly half the cores for `make`. On the laptop (4 physical cores, 8 GB RAM) that was
`-j4`. The commands below compute it: `JOBS=$(( $(nproc) / 2 ))`.

### D.1 apt prerequisites

```bash
sudo apt install build-essential cmake git wget curl \
  libpoco-dev libfmt-dev \
  libglfw3 libglfw3-dev libgl1-mesa-dev libxinerama-dev libxcursor-dev libxrandr-dev libxi-dev \
  zlib1g-dev ninja-build \
  ros-humble-ros2controlcli
```
What each group is for: Poco and fmt for libfranka; GLFW and the X/GL headers for MuJoCo's viewer
and `mujoco_ros`; `ros2controlcli` gives `ros2 control list_controllers` (installed by hand on the
laptop on 2026-12-07; no package.xml asks for it).

### D.2 DQ Robotics (release PPA)

```bash
sudo add-apt-repository ppa:dqrobotics-dev/release
sudo apt update && sudo apt install libdqrobotics
```
Only the **release** PPA, never the development PPA as well (the two conflict).

### D.3 Source folder

All sources go into one folder (the laptop's is `~/za_libfranku`). Keep it: `make uninstall` and
rebuilds need it.
```bash
mkdir -p ~/Libraries ~/lib_sources
JOBS=$(( $(nproc) / 2 ))
```

### D.4 Eigen 3.3.9 (header-only, no sudo)

```bash
cd ~/lib_sources
curl -L https://gitlab.com/libeigen/eigen/-/archive/3.3.9/eigen-3.3.9.tar.gz -o eigen-3.3.9.tar.gz
tar -xzf eigen-3.3.9.tar.gz && cd eigen-3.3.9 && mkdir -p build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/Libraries/eigen-3.3.9
cmake --install .
```
CMake lists many missing optional packages (for Eigen's tests and demos). That is expected.
**Never `apt remove libeigen3-dev`**: ROS depends on it. Both versions live side by side, and
`start_env.sh` puts 3.3.9 first.

### D.5 MuJoCo 3.2.0

```bash
cd ~/lib_sources
git clone https://github.com/google-deepmind/mujoco.git mujoco-3.2.0
cd mujoco-3.2.0 && git checkout 3.2.0
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/Libraries/mujoco-3.2.0
cmake --build . -- -j$JOBS
cmake --install .
```
MuJoCo downloads its own dependencies during `cmake`. A stable network is needed; if a download
breaks off, delete `build/` and run it again. Check: `ls ~/Libraries/mujoco-3.2.0/lib` shows
`libmujoco.so.3.2.0` and a `cmake/` folder.

### D.6 libfranka 0.9.2

```bash
cd ~/lib_sources
git clone https://github.com/frankarobotics/libfranka.git libfranka-0.9.2
cd libfranka-0.9.2 && git checkout 0.9.2
git submodule update --init --recursive        # pulls libfranka-common
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF \
         -DCMAKE_INSTALL_PREFIX=$HOME/Libraries/libfranka-0.9.2
cmake --build . -- -j$JOBS
cmake --install .
```
- `BUILD_TESTS=OFF`: libfranka's own unit tests need extra downloads and are not needed.
  Examples stay on, so `communication_test` is built (Part H).
- No Boost 1.77, Pinocchio, urdfdom, tinyxml2, console_bridge or assimp from source. Those
  are in the current libfranka README, section "4. Building from Source (Advanced)", which is
  written for newer libfranka versions. libfranka 0.9.2
  needs only Poco and Eigen, and nothing in this workspace uses them (checked 2026-12-08).
- No `checkinstall` and no `.deb`: the install is a folder, so `rm -rf` removes it.

Check: `ls ~/Libraries/libfranka-0.9.2/lib/cmake/Franka` exists and
`ls ~/Libraries/libfranka-0.9.2/bin | grep communication_test` finds the test program. If `bin/`
has no examples, they are in `~/lib_sources/libfranka-0.9.2/build/examples/`.

---

## E. Environment script `~/start_env.sh` on the lab PC

The laptop's `~/start_env.sh` has `/home/daniel/...` paths, `/opt/eigen-3.3.9` and
`/usr/local`. On the lab PC create this version instead, with `nano ~/start_env.sh`. Do not
use it for `.bashrc`; source it by hand in each terminal.

```bash
#!/usr/bin/env bash
# Environment for the Panda + ultrasound project on the LAB PC.
# Usage in every new terminal:  source ~/start_env.sh
# Project libraries live in ~/Libraries (not /usr/local), so other users' versions are untouched.

# Project library versions (must match docs/project/LAB_PC_SETUP.md, section 0).
export MUJOCO_DIR="$HOME/Libraries/mujoco-3.2.0"
export EIGEN_DIR="$HOME/Libraries/eigen-3.3.9"
export LIBFRANKA_DIR="$HOME/Libraries/libfranka-0.9.2"

# Our libraries come FIRST, so CMake and the loader find them before any system copy.
# Guarded so sourcing twice adds nothing twice.
if [ -z "$PROJECT_ENV_SET" ]; then
    export PROJECT_ENV_SET=1
    export CMAKE_PREFIX_PATH="$LIBFRANKA_DIR:$MUJOCO_DIR:$EIGEN_DIR:$CMAKE_PREFIX_PATH"
    export LD_LIBRARY_PATH="$LIBFRANKA_DIR/lib:$MUJOCO_DIR/lib:$LD_LIBRARY_PATH"
    export LIBRARY_PATH="$MUJOCO_DIR/lib:$LIBRARY_PATH"
    export PATH="$LIBFRANKA_DIR/bin:$PATH"          # communication_test, echo_robot_state
fi

# Decimal point for numbers in Qt programs (RViz, Slicer) on a non-English desktop (P0-T3).
export LC_NUMERIC=en_US.UTF-8

# ROS 2 discovery. Localhost-only keeps our nodes private on a shared lab network. libfranka
# talks to the robot directly (FCI), so the robot is not affected. If Slicer runs on ANOTHER PC
# (decision D12), set ROS_LOCALHOST_ONLY=0 and use the same private ROS_DOMAIN_ID on both PCs.
export ROS_LOCALHOST_ONLY=1
# export ROS_DOMAIN_ID=<agreed number, 1..101>     # only if ROS_LOCALHOST_ONLY=0

source /opt/ros/humble/setup.bash
# The workspace overlay exists only after the first build (Part F).
if [ -f "$HOME/ros2_ws_3/install/setup.bash" ]; then
    source "$HOME/ros2_ws_3/install/setup.bash"
fi

# Simulation helpers, the same as on the laptop (no real robot involved).
start_probe_sim()        { ros2 launch ultrasound_scan_bringup probe_sim.launch.py "$@"; }
start_probe_moveit_sim() { ros2 launch ultrasound_scan_bringup probe_sim_moveit.launch.py "$@"; }
```
The laptop also defines `start_panda_sim`, `start_moveit_sim` and `start_slicer`. Add
`start_slicer` only after Part J. There are deliberately no helpers for the real robot: those
launches are started by hand, on purpose.

---

## F. Workspace build and tests (P2-T6)

### F.1 Clone (with the submodule)

```bash
mkdir -p ~/ros2_ws_3/src && cd ~/ros2_ws_3/src
git clone --recursive -b ultrasound https://github.com/danielglavas/multi_franka_arm_ros2.git
cd multi_franka_arm_ros2
git submodule status          # must show b3a65f3... mujoco_ros_pkgs
git log -1 --oneline          # write down which commit the lab PC builds
```
- The fork is public, so cloning needs no login. **Do not store a GitHub token or `gh` login on
  a shared lab PC.** Make changes on the laptop and `git pull` on the lab PC. If a fix must be
  made at the lab, copy it back as a patch (`git diff > fix.patch`).
- Only commits pushed to `origin/ultrasound` reach the lab PC. Push before going to the lab.
- If the lab PC needs a `lab_private` folder, create it by hand
  (`mkdir ~/ros2_ws_3/src/lab_private && touch ~/ros2_ws_3/src/lab_private/COLCON_IGNORE`).

### F.2 Dependencies through rosdep

```bash
source ~/start_env.sh
cd ~/ros2_ws_3
rosdep install --from-paths src --ignore-src -r -y
```
This is how MoveIt2, ros2_control, the controllers, `warehouse_ros_sqlite`, `backward_ros` and
the rest arrive. On the laptop, apt's history shows one `apt-get install -y` per package
on 2026-05-21, which is how rosdep installs; that is where MoveIt2 2.5.x came from. No
`package.xml` asks for libfranka, so rosdep will **not** install `ros-humble-libfranka`.
Since P3-T2 (2026-12-13) it also installs Open3D (`python3-open3d`, 0.14.1 on the laptop) for the
surface processing. If you skip rosdep: `sudo apt install python3-open3d`.

Check the MoveIt2 version afterwards: `apt policy ros-humble-moveit-ros-move-group` must show
**2.5.10 or newer**. Older versions run Cartesian paths at full joint speed, ignoring the
scaling factors (MoveIt PR #1968, in 2.5.10). `scan_path_executor` (P2-T4) refuses such a
plan, but on an older MoveIt it would then refuse every Cartesian path.

### F.3 Build

In a **fresh** terminal (the overlay must not be sourced from an earlier build; `start_env.sh`
sources it only if it exists, which is fine for rebuilds):
```bash
source ~/start_env.sh
cd ~/ros2_ws_3
MAKEFLAGS="-j4" colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```
The limits are for 7 to 8 GB RAM. With 16 GB or more, `--parallel-workers 4` is fine. Many
warnings and "stderr output" are normal; only "Failed" or "Aborted" is a failure.

### F.4 Check that OUR library versions were used (important)

```bash
cd ~/ros2_ws_3
grep -h -E '^(Franka_DIR|mujoco_DIR|Eigen3_DIR)' build/*/CMakeCache.txt | sort | uniq -c
ldd install/franka_hardware/lib/libfranka_hardware.so | grep libfranka
```
Expected: every `Franka_DIR` under `~/Libraries/libfranka-0.9.2`, every `mujoco_DIR` under
`~/Libraries/mujoco-3.2.0`, every `Eigen3_DIR` under `~/Libraries/eigen-3.3.9`, and `ldd` shows
`libfranka.so.0.9`.

If any line points elsewhere (for example `/opt/ros/humble/...` because `ros-humble-libfranka`
is installed, or `/usr/lib/cmake/eigen3`), rebuild with the paths given explicitly:
```bash
rm -rf build install log
MAKEFLAGS="-j4" colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DFranka_DIR=$HOME/Libraries/libfranka-0.9.2/lib/cmake/Franka \
  -DEigen3_DIR=$HOME/Libraries/eigen-3.3.9/share/eigen3/cmake \
  -Dmujoco_DIR=$HOME/Libraries/mujoco-3.2.0/lib/cmake/mujoco
```

### F.5 Tests against the baseline

```bash
source ~/start_env.sh
cd ~/ros2_ws_3
colcon test --parallel-workers 2
colcon test-result --all | grep -E 'Summary|failure' | head -50
```
Compare the failing test names with `TEST_BASELINE.md`. The rule is the same as on the laptop:
no failing test that is not in the table, and zero failures in every `ultrasound/` package.
A different linter count is fine if the apt linter versions differ. Note it.

### F.6 Simulation smoke test (still no robot)

```bash
source ~/start_env.sh && start_probe_sim            # MuJoCo starts paused: press Space
```
In a second terminal, `start_probe_moveit_sim` (after closing the first) should plan and execute
in RViz like on the laptop. If both work, **P2-T6 is done** (once `PLAN.md` is updated).

---

## G. Network to the robot (FCI)

All concrete values here (addresses, interface name, Desk login) are private. Write them only
into `lab_private`.

- The lab PC connects by Ethernet to the **LAN port of the Control box**, not to the port on
  the arm's base. No switch in between if possible.
- Desk ("Settings, Network"): Control's LAN address is static (DHCP client off).
- Lab PC: that network card gets a manual IPv4 address in the same subnet (Franka's example:
  PC `172.16.0.1/24`, Control `172.16.0.2`). Franka's docs say to set it back to automatic when
  the card is used for something else.
- Probably already set up by the lab (FCI is "already in use", checklist A). Then only record
  the values privately.

Latency check (needs `sudo`; it sends 10 000 pings at 1 ms intervals, which is harmless):
```bash
sudo ping <fci-ip> -i 0.001 -D -c 10000 -s 1200
```
Franka's requirement: round-trip time plus control loop time must stay below 1 ms. Write down
the average and maximum.

---

## H. Communication test (end of P2-T7, needs the robot at ≥ 4.2.1)

**`communication_test` moves the robot.** It first drives the arm, at speed factor 0.5, to
the joint pose `{0, -π/4, 0, -3π/4, 0, π/2, π/4}` (Franka's "ready" pose). Then for 10 s it
sends zero torques: the arm floats, held only by the robot's own gravity compensation
(libfranka 0.9.2, `examples/communication_test.cpp`). So:
- The path to the ready pose must be free. The probe and camera mount sits on the flange:
  clear the table and the phantom away from the arm.
- **Set the payload in Desk first** (end effector mass about 1 kg, as planned for P2-R0). With
  a wrong payload, the floating arm drifts down during the 10 s.
- Robot unlocked in Desk (brakes open), **"Activate FCI"** in Desk, the user stop in your hand,
  nobody in the workspace. The program waits for Enter before it moves.

```bash
source ~/start_env.sh
communication_test <fci-ip>
```
At the end it prints the lost robot states and the control command success rate (max, avg,
min). If it prints "WARNING: THIS SETUP IS PROBABLY NOT SUFFICIENT FOR FCI!", the network or
realtime setup is not good enough (B.2 to B.4, G). Write down the summary. If it says "Incompatible library version", the
robot is not at 4.2.1 or newer (server version 5), or a different libfranka was picked up
(`which communication_test` should be under `~/Libraries/libfranka-0.9.2`).

Run first, because it does not move the robot: `echo_robot_state <fci-ip>` connects, prints
robot states and stops. If this already reports "Incompatible library version", do not go on
to `communication_test`.

---

## I. Robot system upgrade 4.2.0 → 4.2.2 (P2-T7)

**Before anything, get the lab's permission and check who else is affected.** From the
libfranka compatibility matrix: libfranka 0.8.x goes with system ≥ 4.0.0 (robot server
version 4), libfranka ≥ 0.9.1 with system ≥ 4.2.1 (server version 5). So the robot at 4.2.0
probably speaks server version 4 (inferred, not stated by Franka). After the upgrade, **any
other program in the lab built on libfranka 0.8.x or older will stop connecting.** Ask who uses
the robot and with which libfranka before upgrading.

What is needed:
- Access to the **Franka World** account the robot is registered to (the lab's, not a new one),
  and the Desk administrator login. Both go into `lab_private` only.
- The FCI feature stays registered to the robot in Franka World. Check under Desk "Settings,
  System, Installed Features" after the upgrade.

Procedure. Franka World's current manual (Franka World 2.0) describes it like this. The menu
names on a Panda's Desk 4.2.0 **may differ**, and whether Franka World still offers 4.2.2
for this robot must be checked in the account itself.
1. In Franka World, open the robot. Under "Configuration, Target", pin the system version
   **4.2.2** (not "Latest": that may jump to a version libfranka 0.9.2 cannot talk to), then
   "Apply Changes".
2. If the robot is online, it shows "Sync Required" and fetches the update itself.
   If it is offline (more likely in a lab network):
   1. Desk: "Settings, Software Update": download the **Status File**. Franka World:
      "Upload Status File".
   2. Franka World: "Download Sync File" (several hundred MB, onto a USB stick or the PC that
      opens Desk).
   3. Desk: "Settings, Software Update": apply the Sync File. Do not switch off the Control
      box while it installs.
   4. Desk: download a new Status File and upload it to Franka World, so the account knows the
      new state.
3. Desk shows **4.2.2**. Activate FCI again.
4. Run Part H.

If 4.2.2 is not offered, **4.2.1 is enough** for libfranka 0.9.2 (the repo is tested with both).
If neither is offered, contact Franka support (`support@franka.de`, with the robot's serial
number), and talk to Claude before trying any other libfranka version: 0.9.2 is fixed by the
repo.

**P2-T7 is done** when Desk shows 4.2.2 (or 4.2.1, noted as a deviation) and `communication_test`
connects from the lab PC.

---

## J. Slicer stack on the lab PC (needed for P2-R0 only if D12 puts Slicer there)

Not part of P2-T6. D12 is still open: Slicer can also stay on the laptop, connected over the
network (then `ROS_LOCALHOST_ONLY=0` and a shared `ROS_DOMAIN_ID` on both PCs, Part E). Building
Slicer takes about **4 hours** and **15 GB**, and it needs a stable network: an interrupted
download means deleting the build folder and starting again.

### J.1 Slicer 5.6.2

```bash
sudo apt install git build-essential cmake cmake-curses-gui cmake-qt-gui subversion \
  libqt5x11extras5-dev qtmultimedia5-dev libqt5svg5-dev qtwebengine5-dev libqt5xmlpatterns5-dev \
  qttools5-dev qtbase5-private-dev qtscript5-dev libxt-dev libssl-dev
mkdir -p ~/slicer && cd ~/slicer
git clone --branch v5.6.2 https://github.com/Slicer/Slicer
mkdir Slicer-SuperBuild-Release && cd Slicer-SuperBuild-Release
cmake -DCMAKE_BUILD_TYPE:STRING=Release -DSlicer_USE_SYSTEM_OpenSSL=ON ../Slicer
make -j$(( $(nproc) / 2 ))
```
Qt5 only from apt, never the Qt online installer (SlicerROS2 docs: it breaks the ROS 2 build).
`SetupForDevelopment.sh` is only needed for contributing to Slicer; skip it. Optional check:
`cd Slicer-build && ctest -j4` (about 650 tests, 30 minutes; the laptop had 1 failure).

### J.2 SlicerIGSIO and SlicerIGT (pinned)

```bash
mkdir -p ~/slicer/modules && cd ~/slicer/modules
git clone https://github.com/IGSIO/SlicerIGSIO && (cd SlicerIGSIO && git checkout 96ec83b)
git clone https://github.com/SlicerIGT/SlicerIGT && (cd SlicerIGT && git checkout 20ff7ab)
mkdir SlicerIGSIO-build SlicerIGT-build
cd SlicerIGSIO-build
cmake -DCMAKE_BUILD_TYPE:STRING=Release -DSlicer_DIR:PATH=$HOME/slicer/Slicer-SuperBuild-Release/Slicer-build ../SlicerIGSIO
make -j$(( $(nproc) / 2 ))
cd ../SlicerIGT-build
cmake -DCMAKE_BUILD_TYPE:STRING=Release -DSlicer_DIR:PATH=$HOME/slicer/Slicer-SuperBuild-Release/Slicer-build \
      -DSlicerIGSIO_DIR:PATH=$HOME/slicer/modules/SlicerIGSIO-build/inner-build ../SlicerIGT
make -j$(( $(nproc) / 2 ))
```
`start_slicer` uses the module folders and `AdditionalLauncherSettings.ini` of these builds. The
launcher `SlicerWithSlicerIGT` that the build also creates is not used (reason in J.4).

### J.3 SlicerROS2 v1.2 (separate workspace `~/ros2_ws_slicer_v12`, pinned + Humble patch)

Replaced the `e7bf7fe` steps on 2026-12-13 (D14). Built this way on the laptop: about 10 to 20
minutes with 2 jobs on 7 GB RAM. Upstream supports v1.2 only on Jazzy with Slicer 5.10, so the
patch and the linker option below are needed.

```bash
sudo apt install ros-humble-moveit ros-humble-rosbag2-interfaces ros-humble-turtlesim \
  liborocos-kdl-dev libassimp-dev
```

1. Open a clean shell, so `~/.bashrc` paths (MuJoCo, Eigen 3.3.9) do not mix into the build. Use it
   for all steps of J.3:
```bash
env -i HOME="$HOME" USER="$USER" TERM="$TERM" LANG=C.UTF-8 PATH=/usr/bin:/bin bash --noprofile --norc
source /opt/ros/humble/setup.bash
```

2. Download. The link makes the compiler take Ubuntu's assimp headers even if another assimp is in
   `/usr/local` (as on the laptop):
```bash
mkdir -p ~/ros2_ws_slicer_v12/src ~/ros2_ws_slicer_v12/assimp_headers
ln -s /usr/include/assimp ~/ros2_ws_slicer_v12/assimp_headers/assimp
git clone --branch v1.2 https://github.com/rosmed/slicer_ros2_module ~/ros2_ws_slicer_v12/src/slicer_ros2_module
cd ~/ros2_ws_slicer_v12/src/slicer_ros2_module
```

3. Humble patch: MoveIt header names, a MoveIt variable name, three rosbag2 services that Humble
   does not have, and a missing header:
```bash
sed -i -E 's#(<moveit/[^>]+)\.hpp>#\1.h>#' MRML/vtkMRMLROS2RobotNode.cxx MRML/vtkMRMLROS2RobotNodeInternals.h MRML/vtkMRMLROS2MotionControlNode.cxx
sed -i -E 's/\bplan\.trajectory\b/plan.trajectory_/' MRML/vtkMRMLROS2MotionControlNode.cxx
sed -i -E 's@^  ("rosbag2_interfaces/srv/(Play|SplitBagfile|Stop)")@  #\1@' MRML/CMakeLists.txt
sed -i '1i #include <cstring>' MRML/vtkROS2ToSlicer.cxx
git diff --stat    # must end with: 5 files changed, 15 insertions(+), 14 deletions(-)
```
   Effect of the rosbag2 lines: the bag Play/Stop/Split controls inside Slicer are missing;
   `ros2 bag` on the command line works as usual.

4. Build. The `gold` linker (part of Ubuntu's `binutils`) is required: the default `ld` gets stuck
   on "Linking CXX shared library". The warning that `mold` is missing can then be ignored:
```bash
cd ~/ros2_ws_slicer_v12 && export CPATH=$HOME/ros2_ws_slicer_v12/assimp_headers
MAKEFLAGS=-j2 colcon build --packages-select slicer_ros2_module --event-handlers console_direct+ --cmake-args \
  -DSlicer_DIR:PATH=$HOME/slicer/Slicer-SuperBuild-Release/Slicer-build -DCMAKE_BUILD_TYPE=Release \
  -Dassimp_DIR:PATH=/usr/lib/x86_64-linux-gnu/cmake/assimp-5.2 \
  -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=gold -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=gold
```

It installs into its own workspace, not into the Slicer build tree. After starting Slicer (J.4),
check in its Python console that `slicer.modules.ros2.path` contains `ros2_ws_slicer_v12`.

### J.4 Running and module paths

Add `start_slicer` and the `SLICER_...` variables above it from the laptop's `~/start_env.sh` to the
lab PC's (with `$HOME` instead of `/home/daniel`). It passes the SlicerROS2, SlicerIGT and
SlicerIGSIO folders in one `--additional-module-paths` list, because Slicer ignores a second list;
do not combine it with `SlicerWithSlicerIGT` or `ros2 run slicer_ros2_module slicer`. In Slicer, "Edit, Application Settings, Modules, Additional module paths": add
`~/ros2_ws_3/src/multi_franka_arm_ros2/ultrasound/slicer_modules/UltrasoundScan` (once that
module exists). Start order: robot or simulation first, then Slicer, then add the robot in the
ROS2 module (else "parameter service for /robot_state_publisher is not ready").

---

## K. What was dropped from the laptop notes, and why

| Laptop step | On the lab PC | Reason |
|---|---|---|
| Boost 1.77 from source | skip (Daniel had already skipped it) | conflicts with Ubuntu 22.04's Boost 1.74; not needed |
| Pinocchio, urdfdom, tinyxml2, console_bridge, assimp from source into `/usr/local` | skip | from the current libfranka README (written for newer libfranka versions); libfranka 0.9.2 and this workspace do not use them; they can shadow ROS's own copies |
| MuJoCo 3.1.6 into `/usr/local` | skip | only for the old `~/ros2_ws_2` workspace |
| libfranka installed twice (`.deb` in `/usr` and `make install` in `/usr/local`) | once, into `~/Libraries` | two copies make it unclear which one is linked (the laptop links `/usr/local`) |
| Eigen 3.3.9 into `/opt`, `sudo ldconfig` | `~/Libraries`, no sudo | header-only, so `ldconfig` changes nothing for Eigen |
| `checkinstall` | skip | a prefix folder is removed with `rm -rf` |
| `apt install ros-humble-desktop --install-suggests` | plain `ros-humble-desktop` | the notes already say so |
| `source` lines in `~/.bashrc` | `~/start_env.sh` per terminal | on a shared PC, `.bashrc` must not pull in a project |
| DAE → STL mesh conversion in Blender | nothing to do | done in the repo since P0-T4 and P1-T4 |
| `ros2_sensable_omni_model` test robot | skip | only a SlicerROS2 demo |
| ROS 2 apt key via keyring (old docs) | `ros2-apt-source` package | current ROS docs |
| `yilmazabdurrah/multi_franka_arm_ros2` | Daniel's fork, branch `ultrasound` | base switched to tenfoldpaper (D1) |
| Tweaks, Firefox, LibreOffice styling, Claude Desktop, unlimited terminal scrollback | personal choice | not needed for the project; do not log into personal accounts on a shared PC |

Added compared with the notes: the realtime permissions check (B.3, 99 vs 98 answered), CPU
governor (B.4), the apt list for MuJoCo/GLFW and `ros2controlcli` (D.1), the `~/start_env.sh`
for the lab PC (E), `--recursive` for the submodule (F.1), rosdep as the source of MoveIt2 (F.2),
the check of which libraries were linked (F.4), the tests against the baseline (F.5), the network
and latency check (G), and the warning about other libfranka users before the robot upgrade (I).

---

## L. What to record afterwards

- `LAB_CHECKLIST.md` (public): lab PC Ubuntu and kernel version, realtime yes/no, ROS version,
  cores and RAM, the robot system version after the upgrade, the ping and `communication_test`
  summaries (numbers only).
- `lab_private/` only: user name, IP addresses, network card, Desk and Franka World logins,
  photos.
- `PLAN.md`: P2-T6 and P2-T7 status, the commit the lab PC builds, any deviation (for example
  4.2.1 instead of 4.2.2, or `-DFranka_DIR` needed).
- `TEST_BASELINE.md`: only if the lab PC's linter results differ, as a short note.

## Sources (read 2026-12-08)

- libfranka CHANGELOG (0.9.0 to 0.9.2: "Requires Panda system version >= 4.2.1"): https://github.com/frankarobotics/libfranka/blob/main/CHANGELOG.md
- libfranka compatibility matrix: https://frankarobotics.github.io/docs/doc/libfranka/docs/compatibility_matrix.html
- libfranka realtime kernel and permissions: https://frankarobotics.github.io/docs/doc/libfranka/docs/real_time_kernel.html
- libfranka system requirements, getting started (network), troubleshooting (CPU governor, communication_test): https://frankarobotics.github.io/docs/doc/libfranka/docs/system_requirements.html, https://frankarobotics.github.io/docs/doc/libfranka/docs/getting_started.html, https://frankarobotics.github.io/docs/troubleshooting.html
- Franka World 2.0 user guide (software update via Status and Sync files): https://download.franka.de/franka-world-manual/
- Ubuntu Pro realtime kernel: https://documentation.ubuntu.com/pro-client/en/latest/howtoguides/enable_realtime_kernel/
- ROS 2 Humble deb install (source of the docs page): https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst
- ROS 2 real-time demo (rtprio 98 advice): https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Demos/Real-Time-Programming.rst
- DQ Robotics C++ install: https://dqroboticsgithubio.readthedocs.io/en/latest/installation/cpp.html
- Slicer Linux build: https://slicer.readthedocs.io/en/latest/developer_guide/build_instructions/linux.html
- SlicerROS2 getting started (now Jazzy and Slicer 5.10+) and releases (v1.0 is the last tested on 22.04): https://slicer-ros2.readthedocs.io/en/devel/pages/getting-started.html, https://github.com/rosmed/slicer_ros2_module/releases
- This repo: `README.md` (manual installation), `tools/Dockerfile` (pinned versions and `~/Libraries` layout)
