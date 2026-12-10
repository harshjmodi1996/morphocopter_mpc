"""
Split MPC Node — Cascaded Position + Attitude planners.

MPC1 (Position):  Point-mass [x,y,z,vx,vy,vz], obstacle cost at center.
MPC2 (Attitude):  Yaw+Joint [psi,r,J,Jdot], obstacle cost at 4 corners.

Each MPC iteration:
  1. Update & solve MPC1 → planned center trajectory (6×(N+1))
  2. Pass planned center XY to MPC2 as per-node parameters
  3. Update & solve MPC2 → planned psi, J trajectory (4×(N+1))
  4. Combine & publish: xyz from MPC1, orientation/joint from MPC2
"""

import rclpy
from rclpy.node import Node

from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, Float32, Bool
from folding_drone_msgs.msg import FDOrientationAndRate, FDActuatorCommands

import numpy as np
from time import time
import os
import sys

home_path = os.path.expanduser('~')
from folding_drone.source_paths import REPO_ROOT   # cloned repository, see folding_drone/source_paths.py
sys.path.append(os.path.join(REPO_ROOT, 'morphocopter_planning/acados_mpc3'))

from common import *
sys.path.append(os.path.join(REPO_ROOT, 'morphocopter_planning/config'))
from mpc_selection import MPC_TYPE   # helper nodes follow this; should be 'split' for this node
from acados_settings_position import AcadosPositionOcp
from acados_settings_attitude import AcadosAttitudeOcp

sys.path.insert(1, os.path.join(REPO_ROOT, 'folding_drone/folding_drone'))
from conversion_functions import *


class AcadosMPCNode(Node):
    def __init__(self):
        super().__init__('acados_split_mpc_node')
        if MPC_TYPE != 'split':
            self.get_logger().warn(f"config/mpc_selection.py has MPC_TYPE = '{MPC_TYPE}', but this is the "
                                   f"split MPC: set MPC_TYPE = 'split' so the LiDAR and setpoint nodes use the same settings")
        self.get_logger().info('Initializing Split MPC Node (Position + Attitude)...')

        qos_policy = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10)

        self.trajectory_msg = Float64MultiArray()

        # ---- Subscriptions ----
        self.vehicle_local_position_subscription = self.create_subscription(
            VehicleLocalPosition, '/folding_drone/out/vehicle_local_position',
            self.vehicle_local_position_callback, qos_profile=qos_policy)
        self.vehicle_orientation_and_rate_subscription = self.create_subscription(
            FDOrientationAndRate, '/folding_drone/out/vehicle_orientation_and_rate',
            self.vehicle_orientation_and_rate_callback, qos_profile=qos_policy)
        self.joint_angle_subscription = self.create_subscription(
            Float32, '/folding_drone/out/actual_joint_angle',
            self.joint_angle_callback, qos_profile=qos_policy)
        self.line_segment_subscription = self.create_subscription(
            Float64MultiArray, '/folding_drone/in/obstacle_segments',
            self.line_segment_callback, 10)
        self.line_segment_capture_location_subscription = self.create_subscription(
            Float64MultiArray, '/folding_drone/in/obstacle_segment_capture_location',
            self.line_segment_capture_location_callback, 10)
        self.simulation_confirmation = self.create_subscription(
            Bool, '/folding_drone/in/is_simulation',
            self.simulation_confirmation_callback, qos_profile=qos_policy)

        # ---- Publishers ----
        self.trajectory_publisher = self.create_publisher(
            Float64MultiArray, '/folding_drone/in/mpc_trajectory', qos_profile=qos_policy)
        self.controls_publisher = self.create_publisher(
            FDActuatorCommands, '/folding_drone/in/actuator_commands', 10)
        self.arming_allowed_publisher = self.create_publisher(
            Bool, '/folding_drone/in/arming_allowed', 1)

        # ---- Sensor state ----
        self.current_location = np.array([0.0, 0.0, 0.0])
        self.vehicle_velocity_direct = np.array([0.0, 0.0, 0.0])
        self.vehicle_orientation_rpy = [0.0, 0.0, 0.0]
        self.vehicle_orientation_rates = [0.0, 0.0, 0.0]
        self.commanded_joint_angle = 0.0
        self.commanded_joint_angle_rate = 0.0  # if available from hardware
        self.line_segment = np.zeros((2, 3, 0))
        self.line_segment_capture_location = np.array([0.0, 0.0, 0.0])
        self.simulation = False
        self.vertical_trajectory = False
        self.vertical_ramp = None   # active vertical ramp plan (dict) or None

        # ---- Initialize both OCPs ----
        self.pos_ocp = AcadosPositionOcp()
        self.pos_ocp.setup_acados_ocp()

        self.att_ocp = AcadosAttitudeOcp()
        self.att_ocp.setup_acados_ocp()

        # ---- Bookkeeping ----
        self.t0 = 0.0
        self.mpc_iter = 0
        self.cost_current = 0.0
        self.current_waypoint_index = 1

        # Data logging
        self.times = []
        self.mpc_start_time = None   # wall time of first non-vertical MPC iteration
        self.state_steps_pos = []
        self.state_steps_att = []
        self.control_steps_pos = []
        self.control_steps_att = []
        self.yref_steps_pos = []
        self.yref_steps_att = []
        self.W_steps_pos = []
        self.W_steps_att = []
        self.costs = []

        # Timer
        self.timer = self.create_timer(T_del * 1.0, self.mpc_loop_callback)
        self.get_logger().info('Split MPC Node initialized.')

    # ------------------------------------------------------------------
    #  Add-on: vertical ramp (takeoff only)
    # ------------------------------------------------------------------
    def _vertical_segment_end_z(self):
        """z of the last waypoint sharing the current waypoint's x,y."""
        i = self.current_waypoint_index
        xy = upscaled_reference_waypoints[i, 0:2]
        while (i + 1 < max_waypoint_index and
               np.all(upscaled_reference_waypoints[i + 1, 0:2] == xy)):
            i += 1
        return float(upscaled_reference_waypoints[i, 2])

    def _vertical_ramp_horizon(self, N, T_del):
        """
        Trapezoidal-velocity profile from the z where the vertical segment
        was entered to the segment end. Planned once per segment, then
        sampled along the horizon on wall-clock time. Returns (z, vz) arrays
        of length N+1 in scaled units.
        """
        z_end = self._vertical_segment_end_z()
        if self.vertical_ramp is None or self.vertical_ramp['z1'] != z_end:
            z0 = float(self.current_location[2] * linear_scale)
            D = abs(z_end - z0)
            v, a = vertical_ramp_vel_max, vertical_ramp_acc_max
            if D < v * v / a:            # never reaches cruise: triangle profile
                v = np.sqrt(D * a)
            t_acc = v / a if a > 0 else 0.0
            t_cru = (D - v * t_acc) / v if v > 1e-9 else 0.0
            self.vertical_ramp = dict(
                z0=z0, z1=z_end, sgn=np.sign(z_end - z0), v=v, a=a,
                t_acc=t_acc, t_cru=t_cru, T=2.0 * t_acc + t_cru,
                t_start=time() + vertical_ramp_start_delay)
            self.get_logger().info(
                f'Vertical ramp: z {z0:.2f} -> {z_end:.2f} m in {self.vertical_ramp["T"]:.2f} s '
                f'(starts after {vertical_ramp_start_delay:.1f} s hold)')

        r = self.vertical_ramp
        t_now = time() - r['t_start']
        if t_now < 0.0:   # start delay: hold at z0 over the whole horizon
            return np.full(N + 1, r['z0']), np.zeros(N + 1)
        t = t_now + np.arange(N + 1) * T_del
        t = np.clip(t, 0.0, r['T'])
        v, a, ta, tc = r['v'], r['a'], r['t_acc'], r['t_cru']
        s = np.where(t < ta, 0.5 * a * t**2,
            np.where(t < ta + tc, 0.5 * a * ta**2 + v * (t - ta),
                     0.5 * a * ta**2 + v * tc +
                     v * (t - ta - tc) - 0.5 * a * (t - ta - tc)**2))
        vel = np.where(t < ta, a * t,
              np.where(t < ta + tc, v, np.maximum(v - a * (t - ta - tc), 0.0)))
        return r['z0'] + r['sgn'] * s, r['sgn'] * vel

    # ------------------------------------------------------------------
    #  Trajectory publishing
    # ------------------------------------------------------------------
    def publish_trajectory(self, N, T_del):
        """
        Combine MPC1 (position) and MPC2 (attitude) into the trajectory
        message expected by the downstream controller.

        Published rows:  x, y, z, vx, vy, vz, roll, pitch, yaw, J, total_thrust, time
        - x/y/z/vx/vy/vz:  from MPC1 (point-mass)
        - roll/pitch:       set to 0 (point-mass has no roll/pitch)
        - yaw:              from MPC2 state[0]
        - J:                from MPC2 state[2]
        - total_thrust:     estimated from MPC1 accelerations + gravity
        - time:             shooting-node time offsets
        """
        pos = self.pos_ocp.zeta_N   # (6, N+1)
        # pos[1, :] += 0.2 # Add 0.2 m to the y position #### TEMP
        att = self.att_ocp.zeta_N   # (4, N+1)

        # Estimate total thrust from MPC1 net vertical acceleration:
        #   T ≈ m * (g - az_net)   (NED: az negative = climbing ⇒ thrust > mg)
        u_pos_ext = np.hstack((self.pos_ocp.u_N, np.zeros((3, 1))))
        total_thrust = m * (g - u_pos_ext[2, :])
        total_thrust = total_thrust.reshape(1, -1)

        trajectory_data = np.vstack((
            pos[0:3, :],                          # x, y, z
            pos[3:6, :],                          # vx, vy, vz
            np.zeros((1, N + 1)),                 # roll  (not planned)
            np.zeros((1, N + 1)),                 # pitch (not planned)
            att[0:1, :],                          # yaw from MPC2
            att[2:3, :],                          # J from MPC2
            total_thrust,                         # total thrust estimate
            np.arange(N + 1).reshape(1, -1) * T_del  # time
        ))
        trajectory_data[0:6, :] /= linear_scale

        if hasattr(self, 'active_waypoints') and self.vertical_trajectory:
            print("Vertical trajectory active")
            trajectory_data[0, :] = self.active_waypoints[0, 0] / linear_scale
            trajectory_data[1, :] = self.active_waypoints[0, 1] / linear_scale
            trajectory_data[2, :] = self.active_waypoints[0, 2] / linear_scale
            trajectory_data[3:10, :] = 0.0
            # Ramp only for takeoff (climb: target z more negative in NED);
            # landing keeps the original carrot behaviour.
            is_takeoff = (self.vertical_ramp is not None or
                          self._vertical_segment_end_z() <
                          self.current_location[2] * linear_scale)
            if vertical_setpoint_mode == 'ramp' and is_takeoff:
                z_h, vz_h = self._vertical_ramp_horizon(N, T_del)
                trajectory_data[2, :] = z_h / linear_scale
                trajectory_data[5, :] = vz_h / linear_scale

        self.trajectory_msg.layout.dim.clear()
        rows, cols = trajectory_data.shape
        self.trajectory_msg.layout.dim.append(
            MultiArrayDimension(label='rows', size=rows, stride=rows * cols))
        self.trajectory_msg.layout.dim.append(
            MultiArrayDimension(label='cols', size=cols, stride=cols))
        self.trajectory_msg.layout.data_offset = 0
        self.trajectory_msg.data = trajectory_data.flatten(order='C').tolist()
        self.trajectory_publisher.publish(self.trajectory_msg)

    def publish_controls(self, N, T_del):
        """
        Publish direct actuator commands.
        NOTE: With the split architecture, motor-level forces are not directly
        available (MPC1 outputs accelerations, MPC2 outputs torques).
        This placeholder maps MPC1 thrust to equal motor distribution.
        You will likely need to replace this with your control allocation logic.
        """
        # Estimate total thrust from MPC1
        az_net = float(self.pos_ocp.u_N[2, 0])
        total_thrust = m * (g - az_net)
        per_motor = total_thrust / 4.0

        msg = FDActuatorCommands()
        msg.direct_actuator = True
        msg.motor_controls = [
            per_motor / (m * g / 4.0),
            per_motor / (m * g / 4.0),
            per_motor / (m * g / 4.0),
            per_motor / (m * g / 4.0)]
        msg.joint_angle = float(self.att_ocp.zeta_N[2, 0])
        self.controls_publisher.publish(msg)
        self.arming_allowed_publisher.publish(Bool(data=True))

    # ------------------------------------------------------------------
    #  Main MPC loop
    # ------------------------------------------------------------------
    def mpc_loop_callback(self):
        if self.current_waypoint_index >= max_waypoint_index:
            self.get_logger().info('Track complete! Shutting down.')
            self.on_shutdown('Track complete')
            rclpy.shutdown()
            return

        try:
            t1 = time()

            # Log previous iterates
            self.state_steps_pos.append(self.pos_ocp.zeta_N.copy())
            self.state_steps_att.append(self.att_ocp.zeta_N.copy())
            self.control_steps_pos.append(self.pos_ocp.u_N.copy())
            self.control_steps_att.append(self.att_ocp.u_N.copy())

            # Filter active waypoints
            self.active_waypoints = filter_active_waypoints(
                upscaled_reference_waypoints, self.current_waypoint_index,
                (self.mpc_iter - 1) * T_del,
                self.vehicle_velocity_direct * linear_scale)

            # Detect vertical-only trajectory (takeoff / landing)
            if (self.active_waypoints[1, 0] - self.active_waypoints[0, 0] == 0.0 and
                self.active_waypoints[2, 0] - self.active_waypoints[1, 0] == 0.0 and
                self.active_waypoints[1, 1] - self.active_waypoints[0, 1] == 0.0 and
                self.active_waypoints[2, 1] - self.active_waypoints[1, 1] == 0.0):
                self.vertical_trajectory = True
            else:
                self.vertical_trajectory = False
                self.vertical_ramp = None
                if self.mpc_start_time is None:
                    self.mpc_start_time = time()

            # ========================================
            #  STEP 1 — Position MPC (center of drone)
            # ========================================
            end_condition, yref_pos, W_pos, ref_xyz = self.pos_ocp.reference_update(
                self.current_location * linear_scale,
                self.mpc_iter,
                self.line_segment * linear_scale,
                self.line_segment_capture_location * linear_scale,
                self.active_waypoints)

            self.yref_steps_pos.append(yref_pos)
            self.W_steps_pos.append(W_pos)

            if end_condition:
                self.get_logger().info("Track complete based on end condition!")
                self.on_shutdown('Track complete')
                rclpy.shutdown()
                return

            if not self.vertical_trajectory:
                self.pos_ocp.solve_and_sim(
                    self.current_location * linear_scale,
                    self.vehicle_velocity_direct * linear_scale)
                
            pos_ok = self.pos_ocp.solver.get_status() == 0
            if pos_ok and not self.vertical_trajectory:
                self.get_logger().info(f'Position MPC solved successfully with cost {self.pos_ocp.solver.get_cost():.2f}')

            # ========================================
            #  STEP 2 — Extract planned center trajectory
            # ========================================
            planned_xyz = self.pos_ocp.zeta_N  # (6, N+1); rows 0-2 = x,y,z

            # ========================================
            #  STEP 3 — Attitude MPC (yaw + joint, 4-corner cost)
            # ========================================
            yref_att, W_att = self.att_ocp.reference_update(
                self.current_location * linear_scale,
                self.vehicle_orientation_rpy,
                self.mpc_iter,
                self.line_segment * linear_scale,
                self.line_segment_capture_location * linear_scale,
                planned_xyz,
                self.active_waypoints)

            self.yref_steps_att.append(yref_att)
            self.W_steps_att.append(W_att)

            if not self.vertical_trajectory:
                self.att_ocp.solve_and_sim(
                    self.vehicle_orientation_rpy,
                    self.vehicle_orientation_rates[2],      # yaw rate
                    self.commanded_joint_angle,
                    self.commanded_joint_angle_rate)
            
            att_ok = self.att_ocp.solver.get_status() == 0

            if att_ok and not self.vertical_trajectory:
                self.get_logger().info(f'Attitude MPC solved successfully with cost {self.att_ocp.solver.get_cost():.2f}')

            # ========================================
            #  STEP 4 — Publish combined trajectory
            # ========================================

            if control_type == 'MPC+PID' and pos_ok and att_ok:
                self.publish_trajectory(N, T_del)
            elif control_type == 'MPC+Direct' and pos_ok and att_ok:
                self.publish_controls(N, T_del)

            # Update time
            self.t0 = round(self.t0 + T_del, 3)
            t2 = time()
            self.times.append(t2 - t1)

            # Advance waypoints
            for n in range(self.current_waypoint_index, max_waypoint_index):
                if (np.linalg.norm(self.current_location * linear_scale -
                                   upscaled_reference_waypoints[n, :]) <
                    np.linalg.norm(self.current_location * linear_scale -
                                   upscaled_reference_waypoints[n + 1, :]) and
                    np.linalg.norm(self.current_location * linear_scale -
                                   upscaled_reference_waypoints[n, :]) > waypoint_reach_threshold):
                    self.current_waypoint_index = n
                    break
                if n == max_waypoint_index - 1:
                    self.current_waypoint_index = n

            self.mpc_iter += 1

            cost_pos = self.pos_ocp.solver.get_cost()
            cost_att = self.att_ocp.solver.get_cost()
            self.cost_current = cost_pos + cost_att
            self.costs.append(self.cost_current)

            self.get_logger().info(
                f'Iter {self.mpc_iter} t={self.t0}s  WP={self.current_waypoint_index}  '
                f'Cost pos={cost_pos:.2f} att={cost_att:.2f}  '
                f'Progress={self.current_waypoint_index / max_waypoint_index * 100:.1f}%  '
                f'Solve={1000*(t2-t1):.1f}ms')

        except KeyboardInterrupt:
            self.get_logger().info('KeyboardInterrupt detected. Exiting the control loop.')
            self.on_shutdown('KeyboardInterrupt')
            rclpy.shutdown()

        except Exception as e:
            self.get_logger().error(f'Exception occurred: {e}')
            self.get_logger().info('Exiting the control loop. Saved data up to the last iteration.')
            self.on_shutdown(str(e))
            rclpy.shutdown()

    # ------------------------------------------------------------------
    def _log_all_data(self, reason):
        """Call log_data_split with all accumulated data."""
        log_data_split(
            self.state_steps_pos, self.control_steps_pos,
            self.yref_steps_pos, self.W_steps_pos,
            self.state_steps_att, self.control_steps_att,
            self.yref_steps_att, self.W_steps_att,
            self.mpc_iter, self.t0, reason, self.costs, home_path)

    # ------------------------------------------------------------------
    def on_shutdown(self, reason):
        self.get_logger().info(f'Node is shutting down: {reason}. Performing final logging...')
        self.timer.cancel()
        if self.times:
            self.get_logger().info(f'Max solve: {max(self.times)*1000:.1f}ms  '
                                   f'Avg solve: {np.mean(self.times)*1000:.1f}ms')
        if self.mpc_start_time is not None:
            self.get_logger().info(f'MPC run time (excl. vertical): '
                                   f'{time() - self.mpc_start_time:.2f}s')
        else:
            self.get_logger().info('MPC run time (excl. vertical): MPC never started')
        self._log_all_data(reason)

    # ------------------------------------------------------------------
    #  Callbacks
    # ------------------------------------------------------------------
    def vehicle_local_position_callback(self, msg):
        self.current_location = np.array([msg.x, msg.y, msg.z])
        self.vehicle_velocity_direct = np.array([msg.vx, msg.vy, msg.vz])

    def vehicle_orientation_and_rate_callback(self, msg):
        self.vehicle_orientation_rpy = msg.attitude
        self.vehicle_orientation_rates = msg.angular_velocity

    def joint_angle_callback(self, msg):
        self.commanded_joint_angle = msg.data

    def simulation_confirmation_callback(self, msg):
        self.simulation = msg.data

    def line_segment_callback(self, msg):
        if len(msg.layout.dim) != 3:
            self.get_logger().error("Bad line segment dimensions.")
            return
        num_seg = msg.layout.dim[0].size
        num_pts = msg.layout.dim[1].size
        num_coords = msg.layout.dim[2].size
        data = np.array(msg.data, dtype=np.float64)
        self.line_segment = np.transpose(
            data.reshape((num_seg, num_pts, num_coords)), (1, 2, 0))

    def line_segment_capture_location_callback(self, msg):
        if len(msg.data) != 3:
            self.get_logger().error("Bad capture location size.")
            return
        self.line_segment_capture_location = np.array(msg.data, dtype=np.float64)


def main(args=None):
    rclpy.init(args=args)
    node = AcadosMPCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt detected. Shutting down and logging data.')
        node.on_shutdown('KeyboardInterrupt')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()