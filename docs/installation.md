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
mkdir -p ~/dsor/dsor_simulation_ws/src && cd ~/dsor/dsor_simulation_ws/src
git clone --recurse-submodules git@github.com:dsor-isr/farol2.git
farol2/farol2_cli/install.sh
```

`install.sh` installs the [`farol` command](../farol2_cli/README.md). In a new
terminal, choose the workspace; every terminal then uses it:

```bash
farol ws use dsor_simulation_ws
```

`farol up` also needs tmux (`sudo apt install tmux`).

## Native

Install the [ROS 2 Jazzy development environment](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
colcon and rosdep, then the dependencies, and build:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ~/dsor/dsor_simulation_ws/src --ignore-src --rosdistro jazzy -r -y
farol build
```

## Docker

Install Docker, then add this line to `~/.bashrc`, above the lines `install.sh`
added:

```bash
export FAROL_ENV=docker
```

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

Then add `export FAROL_ISAAC_ROOT=~/dsor/Farol-Isaac` to `~/.bashrc`. Farol-Isaac's
[setup guide](https://github.com/dsor-isr/Farol-Isaac/blob/main/docs/Usage/00-Setup.md)
has the details.

## Apptainer

**Planned:** `FAROL_ENV=apptainer`, the Docker method for machines where you cannot
use Docker. Farol-Isaac already runs Isaac Sim with Apptainer.

## HPC

**Planned:** Isaac Sim and FAROL 2 as Slurm jobs on the ISR HPC cluster, for
GPU-heavy work. Farol-Isaac's setup guide already covers Isaac Sim there.
