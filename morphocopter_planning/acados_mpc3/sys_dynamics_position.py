"""
Point-mass double integrator dynamics for MPC1 (Position).

States:  [x, y, z, vx, vy, vz]   (6 states)
Controls: [ax, ay, az]            (3 controls — net accelerations after gravity)

Hover corresponds to u = [0, 0, 0].
"""

import casadi as ca

# State variables
x = ca.MX.sym('x')
y = ca.MX.sym('y')
z = ca.MX.sym('z')
vx = ca.MX.sym('vx')
vy = ca.MX.sym('vy')
vz = ca.MX.sym('vz')

state_pos = ca.vertcat(x, y, z, vx, vy, vz)

# Control variables (net accelerations, gravity already accounted for)
ax = ca.MX.sym('ax')
ay = ca.MX.sym('ay')
az = ca.MX.sym('az')

control_pos = ca.vertcat(ax, ay, az)

# Dynamics: simple double integrator
dyn_pos = ca.vertcat(vx, vy, vz, ax, ay, az)

dyn_fn_pos = ca.Function('f_pos', [state_pos, control_pos], [dyn_pos])
