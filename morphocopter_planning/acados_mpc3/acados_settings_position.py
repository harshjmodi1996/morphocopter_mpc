"""
Position MPC (MPC1) — Point-mass double integrator.

States:   [x, y, z, vx, vy, vz]   (6)
Controls: [ax, ay, az]             (3)  — net accelerations (hover = 0)
Outputs:  [x, y, z]               (3)

Obstacle avoidance evaluated at the drone center only.
"""

import casadi as ca
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver, AcadosSimSolver
import numpy as np

from common import *
from sys_dynamics_position import state_pos, control_pos, dyn_pos


class AcadosPositionOcp:

    def __init__(self):
        self.nx = 6
        self.nu = 3
        self.ny = 3   # x, y, z

        self.ocp = None
        self.solver = None
        self.integrator = None

        self.zeta_0 = None
        self.zeta_N = None
        self.u_N = None

    def setup_acados_ocp(self):

        ocp = AcadosOcp()
        model_ac = AcadosModel()
        model_ac.f_expl_expr = dyn_pos
        model_ac.x = state_pos
        model_ac.u = control_pos
        model_ac.name = "position_point_mass"
        ocp.model = model_ac

        ocp.solver_options.N_horizon = N

        # Initial state: [x0, y0, z0, vx0, vy0, vz0]
        self.zeta_0 = np.array([
            init_zeta[0], init_zeta[1], init_zeta[2],
            init_zeta[3], init_zeta[4], init_zeta[5]
        ])
        self.zeta_N = np.tile(self.zeta_0.reshape(-1, 1), (1, N + 1))
        self.u_N = np.zeros((self.nu, N))

        ocp.constraints.x0 = self.zeta_0

        # Control constraints (net acceleration bounds)
        ocp.constraints.lbu = np.array([a_min_xy, a_min_xy, a_min_z])
        ocp.constraints.ubu = np.array([a_max_xy, a_max_xy, a_max_z])
        ocp.constraints.idxbu = np.array([0, 1, 2])

        # ==== Parameters ====
        self.num_obstacle_segments = max_obstacle_segments
        p_obs_no = 5 * self.num_obstacle_segments + 2
        p_obs = ca.MX.sym('p_obs', p_obs_no)

        p_yref_no = self.ny + self.nu   # 3 + 3 = 6
        p_yref = ca.MX.sym('p_yref', p_yref_no)

        p_W_no = self.ny + self.nu + 2  # 6 + 2 off-diagonal Q_xy = 8
        p_W = ca.MX.sym('p_W', p_W_no)

        ocp.model.p = ca.vertcat(p_obs, p_yref, p_W)
        ocp.parameter_values = np.zeros(p_obs_no + p_yref_no + p_W_no)

        # ==== Stage cost ====
        ocp.cost.cost_type = "EXTERNAL"
        y_expr = ca.vertcat(model_ac.x[0:3], model_ac.u)   # [x,y,z, ax,ay,az]
        y_ref_error = y_expr - p_yref

        W = ca.MX.zeros(self.ny + self.nu, self.ny + self.nu)
        for i in range(self.ny + self.nu):
            W[i, i] = p_W[i]
        W[0, 1] = p_W[self.ny + self.nu]       # Q_xy off-diagonal
        W[1, 0] = p_W[self.ny + self.nu + 1]

        tracking_cost = 0.5 * (y_ref_error.T @ W @ y_ref_error)

        # ==== Terminal cost ====
        ocp.cost.cost_type_e = "EXTERNAL"
        y_expr_e = model_ac.x[0:3]
        y_ref_error_e = y_expr_e - p_yref[0:3]
        W_e = W[0:3, 0:3]
        tracking_cost_e = 0.5 * (y_ref_error_e.T @ W_e @ y_ref_error_e)

        # ==== Center obstacle avoidance (same as original) ====
        drone_pos = model_ac.x[0:2]
        closest_points = []
        distances_sq = []

        for i in range(self.num_obstacle_segments):
            p1 = p_obs[5 * i: 5 * i + 2]
            p2 = p_obs[5 * i + 2: 5 * i + 4]
            cluster_id = p_obs[5 * i + 4]
            seg_vec = p2 - p1
            seg_len_sq = ca.dot(seg_vec, seg_vec)
            t = ca.dot(drone_pos - p1, seg_vec) / (seg_len_sq + 1e-9)
            t_clamped = ca.fmax(0.0, ca.fmin(1.0, t))
            closest = p1 + t_clamped * seg_vec
            dist_sq = (drone_pos[0] - closest[0]) ** 2 + (drone_pos[1] - closest[1]) ** 2
            distances_sq.append(dist_sq)
            closest_points.append(ca.vertcat(closest, cluster_id))

        min_dist_sq = distances_sq[0]
        closest_point_min = closest_points[0]
        for i in range(self.num_obstacle_segments):
            closest_point_min = ca.if_else(distances_sq[i] < min_dist_sq, closest_points[i], closest_point_min)
            min_dist_sq = ca.fmin(min_dist_sq, distances_sq[i])

        # Passage scaling (same logic as original)
        passage_scaling_min = 1.0
        for i in range(self.num_obstacle_segments):
            obst_1 = closest_point_min
            obst_2_temp = closest_points[i]
            obst_2 = ca.if_else(closest_points[i][0] > 1000.0, obst_1, obst_2_temp)
            passage_dir = obst_1[:2] - obst_2[:2]
            ov1 = obst_1[:2] - drone_pos
            ov2 = obst_2[:2] - drone_pos
            c1 = ov1[0] * passage_dir[0] + ov1[1] * passage_dir[1]
            c2 = ov2[0] * passage_dir[0] + ov2[1] * passage_dir[1]
            ps = ca.fabs(c1 + c2) / (ca.fabs(c1) + ca.fabs(c2) + 1e-6)
            ps_no_same = ca.if_else(ca.fabs(obst_1[2] - obst_2[2]) < 1e-1, 1.0, ps)
            passage_scaling_min = ca.fmin(passage_scaling_min, ps_no_same)

        ################################## TEMP DISABLE MU #################################
        # passage_scaling_min = 1.0
        ####################################################################################

        obstacle_cost = obstacle_cost_weight * \
            (1.0 - (passage_scaling_min ** 2 - 1.0) ** 2) * \
            (1.0 / 2.7183) * 2.7183 ** ((obstacle_activation_dist ** 2 - min_dist_sq) / obstacle_activation_dist ** 2)

        ocp.model.cost_expr_ext_cost = tracking_cost + obstacle_cost
        ocp.model.cost_expr_ext_cost_e = tracking_cost_e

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
        ocp.solver_options.reg_epsilon = 1e-2
        ocp.solver_options.reg_adaptive_eps = False
        ocp.solver_options.reg_max_cond_block = 1e7
        ocp.solver_options.reg_min_epsilon = 1e-8
        ocp.solver_options.levenberg_marquardt = 1e-4

        self.ocp = ocp
        self.solver = AcadosOcpSolver(ocp, json_file="position_ocp.json", generate=building_flag, build=building_flag)
        self.integrator = AcadosSimSolver(ocp)
        return True

    def reference_update(self, current_location, mpc_iter,
                         line_segments, line_segment_capture_location, active_waypoints):
        """Update position references and solve parameters for each shooting node."""
        end_condition = False
        t = np.linspace(mpc_iter * T_del, (mpc_iter + N) * T_del, N + 1)

        ref_xyz = np.zeros((N + 1, 3))
        assigned_any_reference = False

        for i in range(N + 1):
            for j in range(np.shape(active_waypoints)[0]):
                if t[i] < active_waypoints[j, 3]:
                    assigned_any_reference = True
                    wp_prev = active_waypoints[j - 1, 0:3]
                    wp_next = active_waypoints[j, 0:3]
                    t_prev = active_waypoints[j - 1, 3]
                    t_next = active_waypoints[j, 3]
                    vel = (wp_next - wp_prev) / (t_next - t_prev)
                    ref_xyz[i] = wp_prev + vel * (t[i] - t_prev)
                    break

        if not assigned_any_reference:
            end_condition = True
            ref_xyz[0] = current_location[0:3]

        yref_return = np.zeros((self.ny + self.nu, N + 1))
        W_return = np.zeros((self.ny + self.nu + 2, N + 1))
        p_obs_nodes = stage_line_segment_parameters(line_segments, line_segment_capture_location, N + 1)

        for i in range(N + 1):
            next_idx = min(i + 1, N)

            if not assigned_any_reference:
                ref_i = current_location[0:3]
            else:
                if np.all(ref_xyz[i] == 0.0) and i > 0:
                    ref_xyz[i] = ref_xyz[i - 1]
                    end_condition = True
                ref_i = ref_xyz[i]

            # yref = [x, y, z, ax, ay, az] — hover reference for controls
            yref = np.array([ref_i[0], ref_i[1], ref_i[2], 0.0, 0.0, 0.0])

            # Rotated Q_xy based on trajectory heading
            diff_vec = ref_xyz[next_idx] - ref_xyz[next_idx - 1]
            ref_yaw_w = calculate_filtered_yaw(
                diff_vec, getattr(self, '_prev_yaw_w', None),
                yaw_lowpass_prev_weight_for_MPC_weights)
            self._prev_yaw_w = ref_yaw_w
            Q_xy_i = get_Q_xy(ref_yaw_w, penalty_long, penalty_lat)

            if i == N:
                W = np.array([
                    Q_xy_i[0, 0] * terminal_weight_multiplier_xy,
                    Q_xy_i[1, 1] * terminal_weight_multiplier_xy,
                    penalty_z * terminal_weight_multiplier_z,
                    penalty_ax, penalty_ay, penalty_az,
                    Q_xy_i[0, 1] * terminal_weight_multiplier_xy,
                    Q_xy_i[1, 0] * terminal_weight_multiplier_xy
                ])
            else:
                W = np.array([
                    Q_xy_i[0, 0], Q_xy_i[1, 1], penalty_z,
                    penalty_ax, penalty_ay, penalty_az,
                    Q_xy_i[0, 1], Q_xy_i[1, 0]
                ])

            p_values = np.concatenate([p_obs_nodes[i], yref, W])
            self.solver.set(i, "p", p_values)

            W_return[:, i] = W
            yref_return[:, i] = yref

        return end_condition, yref_return, W_return, ref_xyz

    def solve_and_sim(self, current_location, velocity):
        print('Position MPC: Solve and Sim')

        self.zeta_0[0] = current_location[0]
        self.zeta_0[1] = current_location[1]
        self.zeta_0[2] = current_location[2]
        self.zeta_0[3] = velocity[0]
        self.zeta_0[4] = velocity[1]
        self.zeta_0[5] = velocity[2]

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
