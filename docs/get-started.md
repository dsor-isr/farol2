# Your first simulation

From nothing to three Medusas at Lisbon's Expo in Isaac Sim, steered from a map in
your browser. Everything goes in `~/dsor`. Allow about an hour; most of it is
downloading.

FAROL 2 runs one of two ways. Pick yours in any tab below and the whole page
follows:

- **Docker**: FAROL 2 builds and runs in containers, so you don't install ROS.
- **Native**: FAROL 2 builds and runs on your machine, with ROS 2 Jazzy on
  Ubuntu 24.04.

Isaac Sim and Polar run in Docker either way.

## What you need

- Linux with an NVIDIA RTX GPU and its driver: `nvidia-smi` must work.
- [Docker](https://docs.docker.com/engine/install/), usable
  [without `sudo`](https://docs.docker.com/engine/install/linux-postinstall/),
  and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
- git and tmux: `sudo apt install git tmux` on Ubuntu.
- A GitHub account with an [SSH key](https://docs.github.com/en/authentication/connecting-to-github-with-ssh).
- About 45 GB of free disk space.
- Native only: Ubuntu 24.04 with
  [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
  (`ros-jazzy-desktop` and `ros-dev-tools`).

## 1. Get FAROL 2

```bash
mkdir -p ~/dsor/dsor_simulation_ws/src
cd ~/dsor/dsor_simulation_ws/src
git clone --recurse-submodules git@github.com:dsor-isr/farol2.git
farol2/farol2_cli/install.sh
```

`install.sh` installs the `farol` command and adds two lines to `~/.bashrc`.
Open `~/.bashrc` and add these two lines **above** them:

=== "Docker"

    ```bash
    export FAROL_ENV=docker                     # build and run FAROL 2 in Docker
    export FAROL_ISAAC_ROOT=~/dsor/Farol-Isaac  # where Isaac Sim will be
    ```

=== "Native"

    ```bash
    source /opt/ros/jazzy/setup.bash            # ROS 2, on your machine
    export FAROL_ISAAC_ROOT=~/dsor/Farol-Isaac  # where Isaac Sim will be
    ```

## 2. Build FAROL 2

Open a new terminal, so the changes apply, then:

=== "Docker"

    ```bash
    farol ws use dsor_simulation_ws   # every terminal now works in this workspace
    farol env build                   # the image with ROS 2 and the dependencies, about 2 GB
    farol build                       # compile FAROL 2, in a container
    ```

=== "Native"

    ```bash
    farol ws use dsor_simulation_ws   # every terminal now works in this workspace
    sudo rosdep init                  # only if you have never used rosdep
    rosdep update
    rosdep install --from-paths ~/dsor/dsor_simulation_ws/src --ignore-src -y   # the dependencies
    farol build                       # compile FAROL 2
    ```

## 3. Get Isaac Sim and Polar

```bash
cd ~/dsor
git clone --recurse-submodules git@github.com:dsor-isr/Farol-Isaac.git
Farol-Isaac/tools/farol_docker.sh --build
git clone git@github.com:dsor-isr/polar.git
```

The build downloads Isaac Sim, about 20 GB: this is the slow step.
[Polar](https://github.com/dsor-isr/polar) is the ground control station: a map
in your browser.

## 4. Start the simulation

```bash
farol up expo_3medusa --polar
```

Your terminal becomes a tmux session with a window for each part: `isaac` (the
simulator), `myellow0`, `myellow1` and `myellow2` (each vehicle's FAROL 2
stack), `rosbridge` (the link to the map), `polar` and `shell`. Their names are
listed along the bottom. The Isaac Sim window opens after about a minute, and
then the vehicles start. The first start also builds Polar, which takes a few
minutes.

| Keys | Action |
| --- | --- |
| `Ctrl-b`, then `n` / `p` | Next / previous window |
| `Ctrl-b`, then `d` | Leave the session; everything keeps running |

From any terminal, `farol status` shows what is running and `farol attach`
takes you back.

## 5. Watch it in Polar

Open <http://localhost:5180>: the three vehicles appear on the map at the Expo,
live.

## 6. Steer the vehicle

Open the sidebar (**»**, bottom left) and click `myellow0`: the map centres on
it and its telemetry window opens. Zoom in until the scale bar shows tens of
metres, right-click a spot about 20 m from the vehicle and choose **Go here**.
The vehicle heads there: you see it move on the map and in Isaac Sim.
Polar's [user guide](https://github.com/dsor-isr/polar/blob/main/docs/user-guide.md)
shows what else it can do: dive, missions, plots, tuning.

## 7. Run a cooperative mission

In cooperative path following (CPF), each vehicle follows its own path while the
fleet adjusts their speeds so they stay level with each other. The vehicles start
in no fleet; Polar puts them in one when you upload the mission.

1. Click **CPF** at the top. Set **Length** to 60, **Width** to 20,
   **Reference speed** to 0.4 and **Vehicle spacing** to 5, tick the three
   vehicles, then click **Place at vehicles** and **Show fleet**. Each vehicle
   gets a lane of the same lawnmower. Polar names the fleet `fleet1`; type
   `medusas` in **Fleet name** instead:

    ![Polar's fleet planner with three parallel lanes placed at the vehicles and the fleet name medusas](assets/get-started/cpf-plan.webp)

2. Click **Upload fleet**, then **Start fleet**. Each vehicle joins `medusas`,
   reports **PF + CPF start acknowledged** and heads for its lane; along the way
   they stay abreast:

    ![The three vehicles in fleet medusas on their lanes, a few minutes into the mission](assets/get-started/cpf-running.webp)

3. **Stop fleet** ends the mission. The vehicles stay in `medusas` for the next one.

[farol2_cpf](../farol2_cpf/README.md) explains how the coordination works.

## 8. Change the code

Edit any FAROL 2 package, then rebuild it and restart the vehicle:

```bash
farol build nav          # rebuild only the package you changed
farol restart myellow0   # restart the vehicle's stack; Isaac Sim keeps running
```

Python, launch and configuration files apply after the restart, without a
build.

## 9. Stop

```bash
farol down   # stops Polar, rosbridge, the vehicles and Isaac Sim
```

## Next steps

- No NVIDIA GPU? `farol up three_medusas_cpf --polar` runs three Medusas on
  FAROL 2's built-in simulator, which needs no GPU.
- [Running FAROL 2](running.md): the other scenarios, writing your own, and the
  built-in simulator.
- [How the stack fits together](architecture.md), then the packages.
