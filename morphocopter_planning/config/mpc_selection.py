"""Choose which MPC the helper nodes work with.

    MPC_TYPE = 'split' : split MPC   -> ros2 run morphocopter_planning acados_mpc3  (settings: acados_mpc3/common.py)
    MPC_TYPE = 'mono'  : single MPC  -> ros2 run morphocopter_planning acados_mpc   (settings: acados_mpc/common.py)

lidar_data_processor, lidar_data_forwarder and mpc_trajectory_to_setpoint load the common.py of the
selected MPC, and each MPC node warns at startup if it does not match this setting.
This file is read from the source folder, so changing it needs no colcon rebuild.
"""
import os

MPC_TYPE = 'split'

_SETTINGS_FOLDERS = {'split': 'acados_mpc3', 'mono': 'acados_mpc'}
if MPC_TYPE not in _SETTINGS_FOLDERS:
    raise ValueError(f"MPC_TYPE in {__file__} must be 'split' or 'mono', got {MPC_TYPE!r}")

# folder holding the selected MPC's common.py
MPC_SETTINGS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                _SETTINGS_FOLDERS[MPC_TYPE])
