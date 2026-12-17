"""Furuta pendulum: energy swing-up + LQR balance, simulated on the full nonlinear model.
phi = 0 is upright. Needs numpy, scipy, matplotlib.  Run: python furuta_sim.py
"""
import numpy as np
from scipy.linalg import expm, solve_discrete_are

# ---- plant (from the first-pass CAD, furuta_cad.py; replace with measured values) ----
# Lumped terms: A = arm-side + pendulum inertia about motor axis, D = pendulum about hinge,
# B, C = coupling terms, G = gravity torque. Motor rotor inertia 2.9e-5 kg m^2 is an estimate.
A, B, C, D, G = 0.00012523, 3.1545e-05, 3.4405e-05, 3.1655e-05, 0.0054438
L = 0.0603                                # motor axis to pendulum COM, m
b1, b2 = 5e-4, 2e-5                       # viscous friction (assumed)
g = 9.81

# ---- controller settings ----
dt = 0.002                                # 500 Hz
tau_max = 0.10                            # N m
counts = 16384                            # encoder counts per rev
k_E, kp_arm, kd_arm = 20000.0, 50.0, 5.0   # swing-up gains
catch_angle, catch_rate, drop_angle = 0.25, 6.0, 0.5

def wrap(a):
    return (a + np.pi) % (2*np.pi) - np.pi

def plant(x, tau):
    th, phi, dth, dphi = x
    s, c = np.sin(phi), np.cos(phi)
    M = np.array([[A + B*s*s, -C*c], [-C*c, D]])
    rhs = np.array([
        tau - b1*dth - 2*B*s*c*dth*dphi - C*s*dphi**2,
        -b2*dphi + B*s*c*dth**2 + G*s])
    return np.array([dth, dphi, *np.linalg.solve(M, rhs)])

def rk4(x, tau, h):
    k1 = plant(x, tau); k2 = plant(x + h/2*k1, tau)
    k3 = plant(x + h/2*k2, tau); k4 = plant(x + h*k3, tau)
    return x + h/6*(k1 + 2*k2 + 2*k3 + k4)

def lqr_gain():
    M = np.array([[A, -C], [-C, D]]); Mi = np.linalg.inv(M)
    Ac = np.zeros((4, 4)); Ac[:2, 2:] = np.eye(2)
    Ac[2:, 1] = Mi @ [0, G]
    Ac[2:, 2:] = -Mi @ np.diag([b1, b2])
    Bc = np.zeros(4); Bc[2:] = Mi @ [1, 0]
    Z = np.zeros((5, 5)); Z[:4, :4] = Ac; Z[:4, 4] = Bc
    Zd = expm(Z*dt); Ad, Bd = Zd[:4, :4], Zd[:4, 4:]
    Q = np.diag([1/0.5**2, 1/0.15**2, 1/5**2, 1/5**2])   # Bryson's rule
    R = np.array([[1/0.04**2]])
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad).ravel()
    return K, np.abs(np.linalg.eigvals(Ad - Bd @ K[None, :])).max()

def swingup_torque(est):
    th, phi, dth, dphi = est
    s, c = np.sin(phi), np.cos(phi)
    E = 0.5*D*dphi**2 + G*(c - 1)
    u = -k_E*E*dphi*c - kp_arm*th - kd_arm*dth          # desired arm acceleration
    ddphi = (C*c*u + B*s*c*dth**2 + G*s - b2*dphi)/D    # computed torque
    return ((A + B*s*s)*u - C*c*ddphi + 2*B*s*c*dth*dphi
            + C*s*dphi**2 + b1*dth)

def simulate(T=10.0, x0=(0.0, np.pi - 0.05, 0.0, 0.0), kick_time=6.0, kick=0.03):
    K, _ = lqr_gain()
    q_step = 2*np.pi/counts
    x = np.array(x0, float)
    q_prev = np.round(x[:2]/q_step)*q_step
    w = np.zeros(2)
    balancing = False
    n = int(round(T/dt))
    X, U, Mode = np.zeros((n, 4)), np.zeros(n), np.zeros(n, bool)
    for i in range(n):
        q = np.round(x[:2]/q_step)*q_step                # encoders
        w += dt/(dt + 0.005)*((q - q_prev)/dt - w)       # filtered velocity (5 ms)
        q_prev = q
        est = np.array([q[0], wrap(q[1]), w[0], w[1]])
        if not balancing and abs(est[1]) < catch_angle and abs(est[3]) < catch_rate:
            balancing = True
        elif balancing and abs(est[1]) > drop_angle:
            balancing = False
        tau = -K @ est if balancing else swingup_torque(est)
        tau = float(np.clip(tau, -tau_max, tau_max))
        X[i], U[i], Mode[i] = x, tau, balancing
        d = kick if kick_time <= i*dt < kick_time + 0.05 else 0.0   # disturbance
        for _ in range(4):
            x = rk4(x, tau + d, dt/4)
    return np.arange(n)*dt, X, U, Mode

if __name__ == "__main__":
    import matplotlib.pyplot as plt
    t, X, U, Mode = simulate()
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(7, 7))
    ax[0].plot(t, np.degrees(wrap(X[:, 1]))); ax[0].set_ylabel("pendulum (deg)")
    ax[1].plot(t, np.degrees(X[:, 0])); ax[1].set_ylabel("arm (deg)")
    ax[2].plot(t, U); ax[2].set_ylabel("torque (N m)"); ax[2].set_xlabel("time (s)")
    plt.tight_layout(); plt.show()
