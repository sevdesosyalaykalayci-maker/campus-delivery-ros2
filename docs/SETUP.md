# Installation Guide (from scratch)

This guide goes step by step from an empty computer to a running project.
Target versions: **Ubuntu 24.04 LTS · ROS 2 Jazzy · Gazebo Harmonic**.
Total time: about 2 hours including the installation (mostly downloads).

Contents
1. [Installing Ubuntu 24.04](#1-installing-ubuntu-2404)
2. [Installing ROS 2 Jazzy](#2-installing-ros-2-jazzy)
3. [Project dependencies](#3-project-dependencies)
4. [Cloning the repository](#4-cloning-the-repository)
5. [Building and running](#5-building-and-running)
6. [NVIDIA graphics card (hybrid laptops)](#6-nvidia-graphics-card-hybrid-laptops)
7. [Common problems](#7-common-problems)

---

## 1. Installing Ubuntu 24.04

> We recommend a **real installation** over WSL or a virtual machine: Gazebo + LiDAR + RViz need a graphics card.

**Requirements:** a USB stick of at least 8 GB, at least **50 GB** of free disk space (100 GB is comfortable), 16 GB of RAM recommended.

1. Download the ISO: <https://ubuntu.com/download/desktop> → *Ubuntu 24.04 LTS*.
2. Write it to the USB stick:
   - Windows: **Rufus** (<https://rufus.ie>), partition scheme *GPT*, target *UEFI*.
   - Windows/macOS/Linux: **balenaEtcher** (<https://etcher.balena.io>).
3. **To install next to Windows (dual boot):**
   - In Windows, open *Disk Management* (Win+X → Disk Management), right-click the C: drive → **Shrink Volume** → free 50–100 GB (do not format it, leave it unallocated).
   - If **BitLocker** is on, first save the recovery key (aka.ms/myrecoverykey) or suspend BitLocker; otherwise Windows asks for the key at startup.
   - Turn off *Fast Startup* in Windows (Control Panel → Power Options → Choose what the power buttons do).
4. Boot from the USB stick (F2/F12/Esc/Del at startup, depending on the brand), *Try or Install Ubuntu* → **Install Ubuntu**.
   - Dual boot: choose **"Install Ubuntu alongside Windows"** (or manually: ext4 `/` in the free space).
   - Tick **"Install third-party software for graphics and Wi-Fi"**.
   - If **Secure Boot** is on, the installer asks for a **MOK password** for the third-party driver. Choose a simple one;
     after the restart a blue **"Perform MOK management"** screen appears → *Enroll MOK* → *Continue* → enter the same password.
     If you skip this step, the NVIDIA driver does not load.
5. Update the system after the installation:

```bash
sudo apt update && sudo apt full-upgrade -y
sudo reboot
```

## 2. Installing ROS 2 Jazzy

Official source: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>
(The commands below are the current **ros2-apt-source** method from that page.)

```bash
# Locale (UTF-8)
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Universe repository
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe

# ROS 2 apt source (ros2-apt-source package)
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# ROS 2 Jazzy desktop + developer tools (colcon, rosdep, vcstool)
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

Load ROS automatically in every terminal:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
ros2 --help    # if this works, you are done
```

**Gazebo Harmonic** is not installed separately: it comes with `ros-jazzy-ros-gz` in the next step
(`gz sim --version` → 8.x).

## 3. Project dependencies

All packages used in this repository (taken from the `src/*/package.xml` files):

```bash
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-teleop-twist-keyboard \
  python3-numpy python3-yaml python3-pytest
```

The same list is in the repository as `setup/install_deps.sh`. After cloning (§4), **rosdep** installs anything still missing:

```bash
sudo rosdep init          # once per computer; "already initialized" is not a problem
rosdep update
cd ~/campus-delivery-ros2
rosdep install --from-paths src --ignore-src -y
```

## 4. Cloning the repository

```bash
sudo apt install -y git
cd ~
git clone https://github.com/sevdesosyalaykalayci-maker/campus-delivery-ros2.git
cd campus-delivery-ros2
```

## 5. Building and running

```bash
cd ~/campus-delivery-ros2
colcon build --symlink-install
source install/setup.bash      # in every new terminal (or add it to ~/.bashrc)

colcon test && colcon test-result --verbose    # expected: 0 errors, 0 failures
```

| Command | What it starts |
|---------|----------------|
| `ros2 launch campus_delivery_bringup bringup.launch.py` | Gazebo + 2 robots + SLAM + map merging + Nav2 ×2 + fleet_manager + RViz |
| `ros2 launch campus_delivery_bringup bringup.launch.py gui:=false` | without the Gazebo window (lighter), RViz on |
| `ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false` | fully headless |
| `ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true` | Gazebo + RViz on the NVIDIA card (see §6) |
| `ros2 launch campus_delivery_gazebo sim.launch.py` | only Gazebo + 2 robots |
| `ros2 run campus_delivery_tasks demo_requests` | sample cargo requests → assignment + route plan |
| `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/agile/cmd_vel` | drive agile with the keyboard |

Of the two **2D Goal Pose** tools at the top of RViz, the first sends a goal to heavy and the second to agile.

To source the workspace from `.bashrc`:

```bash
echo "source ~/campus-delivery-ros2/install/setup.bash" >> ~/.bashrc
```

## 6. NVIDIA graphics card (hybrid laptops)

Most laptops have two cards (Intel/AMD + NVIDIA). By default Gazebo runs on the weaker integrated one.

```bash
lspci | grep -iE 'vga|3d'      # an NVIDIA line means you have the card
nvidia-smi                      # a table means the driver is already installed
```

If there is no driver:

```bash
sudo ubuntu-drivers install
sudo reboot                     # with Secure Boot the MOK screen appears: Enroll MOK → password (see §1)
nvidia-smi                      # should now show an "NVIDIA GeForce ..." table
```

Running Gazebo on the NVIDIA card (PRIME render offload):

```bash
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true
# or by hand, for any program:
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ros2 launch campus_delivery_gazebo sim.launch.py
```

Shortcut (alias):

```bash
echo "alias gpu='__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia'" >> ~/.bashrc
source ~/.bashrc
gpu ros2 launch campus_delivery_bringup bringup.launch.py
```

To check that the card is really used, run `nvidia-smi` in another terminal while the simulation is open:
`gz sim server` and `gz sim gui` should appear in the *Processes* list at the bottom.
(Verified with this repository on an RTX 3050 laptop: both on the GPU, real-time factor 1.0.)

**Without NVIDIA, or with driver problems:**
- Close the Gazebo window with `gui:=false`; RViz is enough (the sensors still work).
- Last resort (very slow, software rendering): `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ...`

## 7. Common problems

| Symptom | Cause / solution |
|---------|------------------|
| `Package 'campus_delivery_...' not found` | `source install/setup.bash` was not run in this terminal (or `colcon build` was never run). |
| `ros2: command not found` | `source /opt/ros/jazzy/setup.bash` is missing → the `.bashrc` line in §2. |
| Robots of someone else on the same network appear in your RViz, or commands get mixed up | Everyone should use a **different** `ROS_DOMAIN_ID`: `echo "export ROS_DOMAIN_ID=11" >> ~/.bashrc` (for example 11, 12, 13, 14, one per person; range 0–101). |
| The Gazebo window is black or very slow | Try `use_nvidia:=true` (§6). Otherwise `gui:=false`. |
| Gazebo opens but there is no robot | The first start can be slow, wait a few seconds; check for `/heavy/scan` in `ros2 topic list`. If an earlier Gazebo is still running, close it: `pkill -f "gz sim"`. |
| `rosdep install` says "cannot locate rosdep definition" | Run `rosdep update`; if it persists, install the package with the `apt` command in §3. |
| `colcon test` reports a flake8/pep257 error | Code style: lines ≤ 99 characters, import order, first docstring line empty. The message gives file:line. |
| The NVIDIA driver is installed but `nvidia-smi` fails | The computer was not restarted, or the Secure Boot MOK enrollment was skipped (§1). Check with `sudo mokutil --sb-state`. |
