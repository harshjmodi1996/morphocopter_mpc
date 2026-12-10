"""
Simplified yaw + joint dynamics for MPC2 (Attitude/Joint).

States:  [psi, r, J, Jdot]       (4 states — yaw, yaw rate, joint angle, joint rate)
Controls: [tau_psi, T_J]          (2 controls — yaw torque, joint torque)

Assumes small roll/pitch so that psidot ≈ r (body yaw rate).
I_yaw = Izz_u + Izz_l (constant — does not depend on J for rotation about the vertical axis).
"""

import casadi as ca
from common import Izz_u, Izz_l

I_yaw = Izz_u + Izz_l  # Total yaw inertia

# State variables
psi = ca.MX.sym('psi')       # yaw angle
r = ca.MX.sym('r')           # yaw rate
J = ca.MX.sym('J')           # joint angle
Jdot = ca.MX.sym('Jdot')     # joint angular velocity

state_att = ca.vertcat(psi, r, J, Jdot)

# Control variables
tau_psi = ca.MX.sym('tau_psi')  # yaw torque
T_J = ca.MX.sym('T_J')          # joint torque

control_att = ca.vertcat(tau_psi, T_J)

# Dynamics
psi_dot = r
r_dot = tau_psi / I_yaw
J_dot = Jdot
J_ddot = T_J / Izz_u

dyn_att = ca.vertcat(psi_dot, r_dot, J_dot, J_ddot)

dyn_fn_att = ca.Function('f_att', [state_att, control_att], [dyn_att])
