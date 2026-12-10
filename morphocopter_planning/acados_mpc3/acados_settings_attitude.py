"""
Attitude/Joint MPC (MPC2) — Simplified yaw + joint dynamics.

States:   [psi, r, J, Jdot]       (4)
Controls: [tau_psi, T_J]           (2)
Outputs:  [psi, J]                 (2)

Center position at each shooting node is a PARAMETER from MPC1.
Obstacle cost is evaluated at all 4 propeller corners (world frame),
computed from center position + yaw + joint angle + arm geometry.
"""

import casadi as ca
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver, AcadosSimSolver
import numpy as np

from common import *
from sys_dynamics_attitude import state_att, control_att, dyn_att


# def _corner_obstacle_cost(check_pos_xy, p_obs, num_segments):
#     """
#     Build a CasADi symbolic expression for the obstacle proximity cost
#     at a single XY check position (no passage scaling — simpler than center cost).

#     Returns a scalar CasADi expression.
#     """
#     distances_sq = []
#     for i in range(num_segments):
#         p1 = p_obs[5 * i: 5 * i + 2]
#         p2 = p_obs[5 * i + 2: 5 * i + 4]
#         seg_vec = p2 - p1
#         seg_len_sq = ca.dot(seg_vec, seg_vec)
#         t = ca.dot(check_pos_xy - p1, seg_vec) / (seg_len_sq + 1e-9)
#         t_clamped = ca.fmax(0.0, ca.fmin(1.0, t))
#         closest = p1 + t_clamped * seg_vec
#         dist_sq = (check_pos_xy[0] - closest[0]) ** 2 + \
#                   (check_pos_xy[1] - closest[1]) ** 2
#         distances_sq.append(dist_sq)

#     # Minimum squared distance across all segments
#     min_dist_sq = distances_sq[0]
#     for i in range(1, num_segments):
#         min_dist_sq = ca.fmin(min_dist_sq, distances_sq[i])

#     # Exponential proximity cost (same kernel as original, without passage scaling)
#     cost = corner_obstacle_cost_weight * \
#         (1.0 / 2.7183) * 2.7183 ** (
#             (obstacle_activation_dist ** 2 - min_dist_sq) / obstacle_activation_dist ** 2)
#     return cost

def _corner_obstacle_cost(check_pos_xy, p_obs, num_segments):
    """
    Build a CasADi symbolic expression for the obstacle proximity cost
    at a single XY check position, WITH passage scaling (narrow gap reduction)
    matching the center obstacle cost in the Position MPC.
 
    Returns a scalar CasADi expression.
    """
    closest_points = []
    distances_sq = []
 
    for i in range(num_segments):
        p1 = p_obs[5 * i: 5 * i + 2]
        p2 = p_obs[5 * i + 2: 5 * i + 4]
        cluster_id = p_obs[5 * i + 4]
        seg_vec = p2 - p1
        seg_len_sq = ca.dot(seg_vec, seg_vec)
        t = ca.dot(check_pos_xy - p1, seg_vec) / (seg_len_sq + 1e-9)
        t_clamped = ca.fmax(0.0, ca.fmin(1.0, t))
        closest = p1 + t_clamped * seg_vec
        dist_sq = (check_pos_xy[0] - closest[0]) ** 2 + \
                  (check_pos_xy[1] - closest[1]) ** 2
        distances_sq.append(dist_sq)
        closest_points.append(ca.vertcat(closest, cluster_id))
 
    # Find the overall closest segment
    min_dist_sq = distances_sq[0]
    closest_point_min = closest_points[0]
    for i in range(num_segments):
        closest_point_min = ca.if_else(distances_sq[i] < min_dist_sq,
                                       closest_points[i], closest_point_min)
        min_dist_sq = ca.fmin(min_dist_sq, distances_sq[i])
 
    # Passage scaling (narrow gap reduction) — same logic as position MPC
    passage_scaling_min = 1.0
    for i in range(num_segments):
        obst_1 = closest_point_min
        obst_2_temp = closest_points[i]
        obst_2 = ca.if_else(closest_points[i][0] > 1000.0, obst_1, obst_2_temp)
        passage_dir = obst_1[:2] - obst_2[:2]
        ov1 = obst_1[:2] - check_pos_xy
        ov2 = obst_2[:2] - check_pos_xy
        c1 = ov1[0] * passage_dir[0] + ov1[1] * passage_dir[1]
        c2 = ov2[0] * passage_dir[0] + ov2[1] * passage_dir[1]
        ps = ca.fabs(c1 + c2) / (ca.fabs(c1) + ca.fabs(c2) + 1e-6)
        # Avoid cost reduction for segments on the same cluster
        ps_no_same = ca.if_else(ca.fabs(obst_1[2] - obst_2[2]) < 1e-1, 1.0, ps)
        passage_scaling_min = ca.fmin(passage_scaling_min, ps_no_same)

    ################################## TEMP DISABLE MU #################################
    # passage_scaling_min = 1.0
    ####################################################################################
 
    # Full obstacle cost with passage scaling
    cost = corner_obstacle_cost_weight * \
        (1.0 - (passage_scaling_min ** 2 - 1.0) ** 2) * \
        (1.0 / 2.7183) * 2.7183 ** (
            (obstacle_activation_dist ** 2 - min_dist_sq) / obstacle_activation_dist ** 2)
    return cost



class AcadosAttitudeOcp:

    def __init__(self):
        self.nx = 4
        self.nu = 2
        self.ny = 2   # psi, J

        self.ocp = None
        self.solver = None
        self.integrator = None

        self.zeta_0 = None
        self.zeta_N = None
        self.u_N = None

    def setup_acados_ocp(self):

        ocp = AcadosOcp()
        model_ac = AcadosModel()
        model_ac.f_expl_expr = dyn_att
        model_ac.x = state_att
        model_ac.u = control_att
        model_ac.name = "attitude_joint"
        ocp.model = model_ac

        ocp.solver_options.N_horizon = N

        # Initial state: [psi0, r0, J0, Jdot0]
        self.zeta_0 = np.array([init_zeta[8], init_zeta[11], init_zeta[12], init_zeta[13]])
        self.zeta_N = np.tile(self.zeta_0.reshape(-1, 1), (1, N + 1))
        self.u_N = np.zeros((self.nu, N))

        ocp.constraints.x0 = self.zeta_0

        # Control constraints
        ocp.constraints.lbu = np.array([tau_psi_min, UJ_MIN])
        ocp.constraints.ubu = np.array([tau_psi_max, UJ_MAX])
        ocp.constraints.idxbu = np.array([0, 1])

        # State constraints: joint angle ∈ [0, pi/2]
        ocp.constraints.lbx = np.array([0.0])
        ocp.constraints.ubx = np.array([np.pi / 2.0])
        ocp.constraints.idxbx = np.array([2])  # J is state index 2

        # ==== Parameters ====
        # Center position from MPC1
        p_center = ca.MX.sym('p_center', 2)   # [center_x, center_y]

        # Obstacle segments (same structure as MPC1)
        num_obs_seg = max_obstacle_segments
        p_obs_no = 5 * num_obs_seg + 2
        p_obs = ca.MX.sym('p_obs', p_obs_no)

        # Reference: [psi_ref, J_ref, tau_psi_ref, T_J_ref]
        p_yref_no = self.ny + self.nu   # 2 + 2 = 4
        p_yref = ca.MX.sym('p_yref', p_yref_no)

        # Weights: [w_psi, w_J, w_tau_psi, w_TJ]
        p_W_no = self.ny + self.nu      # 4
        p_W = ca.MX.sym('p_W', p_W_no)

        ocp.model.p = ca.vertcat(p_center, p_obs, p_yref, p_W)
        ocp.parameter_values = np.zeros(2 + p_obs_no + p_yref_no + p_W_no)

        # ==== Stage cost ====
        ocp.cost.cost_type = "EXTERNAL"

        # Tracking: [psi, J, tau_psi, T_J]
        y_expr = ca.vertcat(model_ac.x[0], model_ac.x[2], model_ac.u)
        y_ref_error = y_expr - p_yref

        W = ca.MX.zeros(self.ny + self.nu, self.ny + self.nu)
        for i in range(self.ny + self.nu):
            W[i, i] = p_W[i]

        tracking_cost = 0.5 * (y_ref_error.T @ W @ y_ref_error)

        # ==== Terminal cost ====
        ocp.cost.cost_type_e = "EXTERNAL"
        y_expr_e = ca.vertcat(model_ac.x[0], model_ac.x[2])   # [psi, J]
        y_ref_error_e = y_expr_e - p_yref[0:2]
        W_e = W[0:2, 0:2]
        tracking_cost_e = 0.5 * (y_ref_error_e.T @ W_e @ y_ref_error_e)

        # ==== 4-corner obstacle avoidance cost ====
        psi_sym = model_ac.x[0]
        J_sym = model_ac.x[2]

        # Arm half-extents projected onto XY plane
        half_width = l * ca.sin(np.pi / 4.0 - J_sym / 2.0)
        half_length = l * ca.cos(np.pi / 4.0 - J_sym / 2.0)

        # 2D yaw rotation matrix
        R_yaw = ca.vertcat(
            ca.horzcat(ca.cos(psi_sym), -ca.sin(psi_sym)),
            ca.horzcat(ca.sin(psi_sym),  ca.cos(psi_sym))
        )

        # Local corner coordinates (from user's geometry)
        corners_local = [
            ca.vertcat( half_length,  half_width),    # right-top
            ca.vertcat(-half_length, -half_width),    # left-bottom
            ca.vertcat( half_length, -half_width),    # right-bottom
            ca.vertcat(-half_length,  half_width),    # left-top
        ]

        # Global corner positions
        total_corner_cost = 0.0
        for c_local in corners_local:
            c_global = p_center + R_yaw @ c_local
            total_corner_cost += _corner_obstacle_cost(c_global, p_obs, num_obs_seg)

        ocp.model.cost_expr_ext_cost = tracking_cost + total_corner_cost
        ocp.model.cost_expr_ext_cost_e = tracking_cost_e   # no obstacle cost at terminal

        # ==== Solver options ====
        ocp.solver_options.integrator_type = "ERK"
        ocp.solver_options.tf = Tf
        ocp.solver_options.sim_method_num_stages = 4
        ocp.solver_options.sim_method_num_steps = 1
        ocp.solver_options.qp_solver = "FULL_CONDENSING_HPIPM"
        ocp.solver_options.hessian_approx = "EXACT"
        ocp.solver_options.nlp_solver_type = "SQP"
        ocp.solver_options.tol = 1e-3
        ocp.solver_options.nlp_solver_max_iter = 50
        ocp.solver_options.regularize_method = 'MIRROR'
        ocp.solver_options.reg_epsilon = 1e-3
        ocp.solver_options.reg_adaptive_eps = False
        ocp.solver_options.reg_max_cond_block = 1e7
        ocp.solver_options.reg_min_epsilon = 1e-8
        ocp.solver_options.levenberg_marquardt = 1e-4

        self.ocp = ocp
        self.solver = AcadosOcpSolver(ocp, json_file="attitude_ocp.json", generate=building_flag, build=building_flag)
        self.integrator = AcadosSimSolver(ocp)
        return True

    def reference_update(self, current_location, vehicle_orientation_rpy, mpc_iter,
                         line_segments, line_segment_capture_location,
                         planned_xyz, active_waypoints):
        """
        Update references for attitude/joint tracking.

        Args:
            planned_xyz: (6, N+1) or (3+, N+1) from Position MPC.
                         Rows 0-2 are [x, y, z] at each shooting node.
            active_waypoints: For joint angle calculation.
        """
        # Joint angle reference from obstacle geometry (same function as original)
        joint_angle_ref = find_joint_angle(
            current_location, vehicle_orientation_rpy,
            active_waypoints[:, 0:3], line_segments, planned_xyz) 
        print(f'Attitude MPC — Joint angle ref: {joint_angle_ref}')

        p_obs_nodes = stage_line_segment_parameters(line_segments, line_segment_capture_location, N + 1)

        yref_return = np.zeros((self.ny + self.nu, N + 1))
        W_return = np.zeros((self.ny + self.nu, N + 1))

        for i in range(N + 1):
            next_idx = min(i + 1, N)

            # Center position from MPC1 at this shooting node
            center_xy = np.array([float(planned_xyz[0, i]), float(planned_xyz[1, i])])

            # Yaw reference from MPC1's planned trajectory heading
            diff_vec = planned_xyz[0:2, next_idx] - planned_xyz[0:2, next_idx - 1]
            ref_yaw_i = calculate_filtered_yaw(
                diff_vec, getattr(self, '_prev_yaw', None), yaw_lowpass_prev_weight)
            self._prev_yaw = ref_yaw_i

            # Reference: [psi, J, tau_psi, T_J] — hover yaw torque = 0
            yref = np.array([ref_yaw_i, joint_angle_ref, 0.0, 0.0])

            if i == N:
                W = np.array([
                    penalty_yaw * terminal_weight_multiplier_yaw,
                    penalty_J * terminal_weight_multiplier_joint_angle,
                    penalty_tau_psi, penalty_TJ
                ])
            else:
                W = np.array([penalty_yaw, penalty_J, penalty_tau_psi, penalty_TJ])

            # Assemble parameter vector: [center_xy, p_obs, yref, W]
            p_values = np.concatenate([center_xy, p_obs_nodes[i], yref, W])
            self.solver.set(i, "p", p_values)

            W_return[:, i] = W
            yref_return[:, i] = yref

        return yref_return, W_return

    def solve_and_sim(self, vehicle_orientation_rpy, vehicle_yaw_rate,
                      joint_angle, joint_angle_rate):
        """
        Solve the attitude OCP.

        Uses current yaw and joint angle as initial state feedback.
        """
        print('Attitude MPC: Solve and Sim')

        self.zeta_0[0] = vehicle_orientation_rpy[2]   # psi
        self.zeta_0[1] = vehicle_yaw_rate             # r (yaw rate)
        self.zeta_0[2] = joint_angle                  # J
        self.zeta_0[3] = joint_angle_rate             # Jdot

        u_0 = self.solver.solve_for_x0(self.zeta_0, fail_on_nonzero_status=False)
        zeta_0_sim = self.integrator.simulate(x=self.zeta_0, u=u_0)

        if np.any(np.isnan(zeta_0_sim)):
            if hasattr(self, 'zeta_0_prev'):
                self.zeta_0 = self.zeta_0_prev.copy()
        else:
            self.zeta_0 = zeta_0_sim

        self.zeta_0_prev = self.zeta_0.copy()

        self.zeta_N = np.array([self.solver.get(i, "x") for i in range(N + 1)]).T
        self.u_N = np.array([self.solver.get(i, "u") for i in range(N)]).T
