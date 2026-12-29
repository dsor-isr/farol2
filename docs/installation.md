# Installation

Every method builds the same workspace: your code and its build stay in your
workspace folder, and a container only supplies ROS 2 and the dependencies.

| Method | For | Status |
| --- | --- | --- |
| [Native](#native) | Ubuntu 24.04 with ROS 2 Jazzy | Available |
| [Docker](#docker) | Any Linux with Docker, without installing ROS | Available |
| [Apptainer](#apptainer) | Shared machines without root access | Planned |
| [HPC](#hpc) | The ISR HPC cluster | Planned |

## Get the code

The repository and its submodule are cloned over SSH, so your GitHub account
needs an [SSH key](https://docs.github.com/en/authentication/connecting-to-github-with-ssh).

```bash
mkdir -p ~/dsor/farol2_ws/src && cd ~/dsor/farol2_ws/src
git clone --recurse-submodules git@github.com:dsor-isr/farol2.git
farol2/farol2_cli/install.sh
```

`install.sh` installs the [`farol` command](../farol2_cli/README.md). In a new
terminal, choose the workspace; every terminal then uses it:

```bash
farol ws use farol2_ws
```

`farol up` also needs tmux (`sudo apt install tmux`). To click its windows, scroll
with the wheel and keep more output, turn on the mouse and a longer history:

```bash
cat >> ~/.tmux.conf <<'EOF'
set -g mouse on
set -g history-limit 50000
EOF
```

With the mouse on, hold `Shift` while dragging to select text for the clipboard.

## Native

Install the [ROS 2 Jazzy development environment](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
colcon and rosdep. Then make `~/.bashrc` end with this block; `install.sh`
already added its last two lines:

```bash
#---------------------------------------------
# FAROL 2 CONFIGURATIONS                     |
#---------------------------------------------

# source ros jazzy
source /opt/ros/jazzy/setup.bash
# get colors on the terminal for ros2_warn and ros2_error
export RCUTILS_COLORIZED_OUTPUT=1
# directory for saving ROS bags
export ROSDATA_DIR="$HOME/dsor/ROSData"
mkdir -p "$ROSDATA_DIR"
# discovery range: SUBNET (the default) also reaches other machines;
# LOCALHOST makes multi-vehicle simulations lose vehicles
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# set colcon_cd autocomplete
source /usr/share/colcon_cd/function/colcon_cd.sh
source /usr/share/colcon_cd/function/colcon_cd-argcomplete.bash

# added by install.sh: keep these last
export PATH="$HOME/.local/bin:$PATH"
source "$HOME/.local/share/farol/farol.bash"
```

In a new terminal, install the dependencies and build:

```bash
sudo rosdep init   # only if you have never used rosdep
rosdep update
rosdep install --from-paths ~/dsor/farol2_ws/src --ignore-src -y
farol build
```

## Docker

Install Docker; ROS is not needed on the host. Then make `~/.bashrc` end with
this block; `install.sh` already added its last two lines:

```bash
#---------------------------------------------
# FAROL 2 CONFIGURATIONS                     |
#---------------------------------------------

# build and run FAROL 2 in containers
export FAROL_ENV=docker
# get colors on the terminal for ros2_warn and ros2_error
export RCUTILS_COLORIZED_OUTPUT=1
# directory for saving ROS bags
export ROSDATA_DIR="$HOME/dsor/ROSData"
mkdir -p "$ROSDATA_DIR"
# discovery range: SUBNET (the default) also reaches other machines;
# LOCALHOST makes multi-vehicle simulations lose vehicles
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

# added by install.sh: keep these last
export PATH="$HOME/.local/bin:$PATH"
source "$HOME/.local/share/farol/farol.bash"
```

Containers get these settings, and `ROSDATA_DIR` is shared with them, so bags
recorded in a container land on the host.

In a new terminal, build the image and the workspace:

```bash
farol env build   # the farol2-env image, about 2 GB: once, and after a package.xml dependency changes
farol build       # compiles in a container
```

Every `farol` command that needs ROS now runs in a throwaway container, as your
user, with the workspace mounted. `farol env shell` opens a shell in one.

## Isaac Sim

Optional, to simulate with [Isaac Sim](https://github.com/dsor-isr/Farol-Isaac).
Needs an NVIDIA GPU and Docker with the NVIDIA Container Toolkit:

```bash
git clone --recurse-submodules git@github.com:dsor-isr/Farol-Isaac.git ~/dsor/Farol-Isaac
~/dsor/Farol-Isaac/tools/farol_docker.sh --build
```

Then add `export FAROL_ISAAC_ROOT=~/dsor/Farol-Isaac` to the FAROL 2 block in
`~/.bashrc`, above the `install.sh` lines. Farol-Isaac's
[setup guide](https://github.com/dsor-isr/Farol-Isaac/blob/main/docs/Usage/00-Setup.md)
has the details.

## Apptainer

**Planned:** `FAROL_ENV=apptainer`, the Docker method for machines where you cannot
use Docker. Farol-Isaac already runs Isaac Sim with Apptainer.

## HPC

**Planned:** Isaac Sim and FAROL 2 as Slurm jobs on the ISR HPC cluster, for
GPU-heavy work. Farol-Isaac's setup guide already covers Isaac Sim there.
