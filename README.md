# MorphoCopter MPC

This repository contains the implementation of a **Model Predictive Control (MPC)** based planning framework for **MorphoCopter** — a morphing (folding) drone platform. The MPC is implemented using [Acados](https://docs.acados.org/) and integrated with [ROS 2 Humble](https://docs.ros.org/en/humble/) for real-time trajectory optimization, with simulation support via Gazebo Garden and PX4-Autopilot.

---

## Repository Structure

```
morphocopter_mpc/
├── cpp_folding_drone/        # C++ nodes for the folding drone
├── folding_drone/            # Folding drone launch files, configs, and core package
├── folding_drone_msgs/       # Custom ROS 2 message/service definitions
├── gz_models/                # Gazebo Garden model files for the folding drone
├── morphocopter_planning/    # Single and split MPC planners (Acados), LiDAR viewer, and GCS launch files
├── LICENSE
└── README.md
```

---

## Prerequisites

> **Tested on Ubuntu 22.04**

| Dependency | Version / Notes |
|---|---|
| [Acados](https://docs.acados.org/) (with Python interface) | Latest compatible release |
| [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html) | Desktop install recommended |
| [Gazebo Garden](https://gazebosim.org/docs/garden/install) | 7.9 |
| [PX4-Autopilot](https://docs.px4.io/main/en/) | v1.15.2 |
| [pigpio](https://github.com/joan2937/pigpio) | Built from source |
| [px4_msgs](https://github.com/PX4/px4_msgs) | Built via colcon |
| [Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent) | Built from source |

---

## Installation

### 1. Install Core Dependencies

Make sure **ROS 2 Humble**, **Gazebo Garden 7.9**, **PX4-Autopilot v1.15.2**, and **Acados with its Python interface** are all installed and configured on your system before proceeding.

### 2. Build `px4_msgs`

```bash
cd ~
git clone https://github.com/PX4/px4_msgs.git
cd px4_msgs
colcon build
```

Then add the workspace to your shell environment:

```bash
echo "source ~/px4_msgs/install/local_setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 3. Install pigpio

```bash
cd ~
wget https://github.com/joan2937/pigpio/archive/master.zip
unzip master.zip
cd pigpio-master
make
sudo make install
```

### 4. Install Micro-XRCE-DDS-Agent

```bash
cd ~
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make
sudo make install
sudo ldconfig
```

### 5. Clone and Build This Repository

Clone `morphocopter_mpc` into your ROS 2 workspace source directory and build with colcon:

```bash
cd ~/<your_ros2_ws>/src
git clone https://github.com/harshjmodi1996/morphocopter_mpc.git
cd ~/<your_ros2_ws>
colcon build
source install/local_setup.bash
```

> **Note:** Replace `<your_ros2_ws>` with the path to your ROS 2 workspace (e.g., `carl_ws`).

You can clone the repository anywhere and under any folder name. Some nodes read files directly from the cloned source folder, such as the MPC settings in `common.py` and the CSV tables, so editing them needs no rebuild. `colcon build` records where the clone is. If you move or rename the clone, either rebuild, or point the nodes to the clone in every terminal:

```bash
export MORPHOCOPTER_MPC_ROOT=~/<your_ros2_ws>/src/morphocopter_mpc
```

Controller CSV logs are written to `<your_ros2_ws>/log/custom_logs/folding_drone/log_files/`. This folder is created if it doesn't exist.

---

## Choosing Single or Split MPC

The repository has two MPC planners. You can use either one:

| | Single MPC | Split MPC |
|---|---|---|
| Node | `acados_mpc` | `acados_mpc3` |
| Settings | `morphocopter_planning/acados_mpc/common.py` | `morphocopter_planning/acados_mpc3/common.py` |
| Formulation | One OCP over the full MorphoCopter model | Position OCP, then yaw + joint-angle OCP (see [Split MPC](#split-mpc-acados_mpc3)) |

The LiDAR and setpoint nodes (`lidar_data_processor`, `lidar_data_forwarder`, `mpc_trajectory_to_setpoint`) use the settings of the MPC you choose. Select it in `morphocopter_planning/config/mpc_selection.py`:

```python
MPC_TYPE = 'split'   # 'split' -> acados_mpc3,  'mono' -> acados_mpc
```

This file and both `common.py` files are read from the source folder, so a change needs no `colcon build`. Then run the matching node in Terminal 8 below. If they don't match, the MPC node prints a warning at startup.

---

## Running the MPC Simulation

The simulation requires **multiple terminals**. Open a separate terminal for each step below. Make sure you source your ROS 2 workspace in each terminal.

> **Note:** Replace any instance of `<your_directory>` with the actual path to your workspace source folder.

### Terminal 1 — Start the Micro-XRCE-DDS Agent

```bash
MicroXRCEAgent udp4 -p 8888
```

### Terminal 2 — Set Simulation Mode

```bash
ros2 topic pub /folding_drone/in/is_simulation std_msgs/msg/Bool "{data: True}"
```

### Terminal 3 — Bridge Odometry from Gazebo to ROS 2

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /model/folding_drone_v2_0/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry
```

### Terminal 4 — Bridge LiDAR from Gazebo to ROS 2

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /model/folding_drone/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan
```

### Terminal 5 — Launch PX4 SITL

```bash
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4092 ./build/px4_sitl_default/bin/px4
```

### Terminal 6 — Launch LiDAR Viewer

```bash
ros2 launch morphocopter_planning lidar_viewer.launch.py
```

### Terminal 7 — Launch Ground Control Station with MPC

```bash
ros2 launch morphocopter_planning launch_gcs_mpc.launch.py
```

### Terminal 8 — Run the Acados MPC Node

Run the MPC that matches `MPC_TYPE` in `config/mpc_selection.py`.

**Split MPC** (`MPC_TYPE = 'split'`):

```bash
cd ~/<your_directory>/morphocopter_planning/acados_mpc3
source env/bin/activate
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:"<your_acados_path>/lib"
export ACADOS_SOURCE_DIR="<your_acados_path>"
ros2 run morphocopter_planning acados_mpc3
```

**Single MPC** (`MPC_TYPE = 'mono'`):

```bash
cd ~/<your_directory>/morphocopter_planning/acados_mpc
source env/bin/activate
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:"<your_acados_path>/lib"
export ACADOS_SOURCE_DIR="<your_acados_path>"
ros2 run morphocopter_planning acados_mpc
```

> **Note:** Replace `<your_acados_path>` with the path to your local Acados installation (e.g., `/home/<user>/acados`).

### Terminal 9 — Launch the Folding Drone Simulation

```bash
ros2 launch folding_drone launch.py
```

---

## Split MPC (`acados_mpc3`)

`acados_mpc3` splits the controller into two OCPs that are solved one after the other at every iteration:

1. **Position MPC**: a point-mass double integrator (states: position and velocity; controls: accelerations). It plans the trajectory of the drone center along the reference waypoints, with an obstacle cost on the LiDAR line segments evaluated at the center.
2. **Yaw + joint-angle MPC**: given the planned center trajectory, it plans yaw and arm joint angle (states: yaw, yaw rate, joint angle, joint rate; controls: yaw torque, joint torque). The obstacle cost is evaluated at the four propeller corners, so the drone folds and turns to pass through narrow gaps.

| File | Purpose |
|---|---|
| `morphocopter_planning/morphocopter_planning/acados_mpc3.py` | ROS 2 node (`ros2 run morphocopter_planning acados_mpc3`) |
| `morphocopter_planning/acados_mpc3/common.py` | All settings: horizon, weights, limits, reference track, LiDAR latency compensation |
| `morphocopter_planning/acados_mpc3/acados_settings_position.py`, `sys_dynamics_position.py` | Position OCP |
| `morphocopter_planning/acados_mpc3/acados_settings_attitude.py`, `sys_dynamics_attitude.py` | Yaw + joint-angle OCP |
| `morphocopter_planning/acados_mpc3/tracks/` | Reference waypoint files (select one with `track` in `common.py`) |

Notes:

- Set `MPC_TYPE = 'split'` in `config/mpc_selection.py` so the LiDAR and setpoint nodes read `acados_mpc3/common.py`.
- The generated solver code is included in `acados_mpc3/c_generated_code` and is loaded as is (`building_flag = False` in `common.py`). If you change the OCP, or the included libraries don't load on your machine, set `building_flag = True` for one run to regenerate and rebuild the solvers, then set it back to `False`.
- `lidar_latency_compensation` in `common.py` pairs each LiDAR scan with the pose from `lidar_latency` seconds earlier. It is on by default in `acados_mpc3/common.py`, with 0.11 s measured on the hardware setup, and off in `acados_mpc/common.py` (the original behaviour).

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.

---

## Issues

If you encounter any problems during setup or simulation, please [open an issue](https://github.com/harshjmodi1996/morphocopter_mpc/issues) on this repository.
