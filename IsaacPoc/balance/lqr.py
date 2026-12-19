"""Controleur LQR de reference (sans Isaac : numpy + scipy seulement).

Modele lineaire du pendule a roues (x = position, p = tangage, tau = couple total roues) :
  (M + Iw/r^2 + m) x'' + m l p''          = tau / r
  m l x''          + (Ib + m l^2) p'' - m g l p = -tau
"""

from __future__ import annotations

import numpy as np
import scipy.linalg


def lqr_gains(dt, r=0.05, m=1.1, l=0.12, Ib=5.61e-3, Mw=0.2, Iw=2.5e-4, g=9.81):
    """Gains K pour l'etat [v, p, p'] et la commande tau (couple total) : tau = -K s.

    LQR DISCRET au pas de la politique dt : le couple est tenu constant pendant dt
    (bloqueur d'ordre 0). Un LQR continu perd beaucoup a 50 Hz (|v| 0.26 m/s au lieu de ~0).
    """
    a11, a12 = Mw + Iw / r**2 + m, m * l
    a21, a22 = m * l, Ib + m * l**2
    Minv = np.linalg.inv(np.array([[a11, a12], [a21, a22]]))
    # [x'', p''] = Minv @ ([0, m g l] p + [1/r, -1] tau)
    G = Minv @ np.array([0.0, m * g * l])
    B2 = Minv @ np.array([1.0 / r, -1.0])
    A = np.array([[0, G[0], 0], [0, 0, 1], [0, G[1], 0]])
    B = np.array([[B2[0]], [0], [B2[1]]])
    Q = np.diag([2.0, 10.0, 0.1])  # v, p, p'
    R = np.array([[1.0]])
    # Discretisation exacte : exp([[A, B], [0, 0]] dt) = [[Ad, Bd], [0, I]]
    n = A.shape[0]
    M = scipy.linalg.expm(np.block([[A, B], [np.zeros((1, n + 1))]]) * dt)
    Ad, Bd = M[:n, :n], M[:n, n:]
    Qd, Rd = Q * dt, R * dt
    P = scipy.linalg.solve_discrete_are(Ad, Bd, Qd, Rd)
    return np.linalg.solve(Rd + Bd.T @ P @ Bd, Bd.T @ P @ Ad).ravel()


K_YAW = 0.5  # virage : amortir la vitesse de lacet (en unites d'action par rad/s)


def lqr_actions(obs, K, max_torque):
    """obs = [p, p', v, lacet] (tenseur torch N x 4) → actions [avance, virage] N x 2."""
    import torch

    state = torch.stack([obs[:, 2], obs[:, 0], obs[:, 1]], dim=1)  # [v, p, p']
    tau = -(state * K).sum(dim=1)  # couple total sur les 2 roues
    forward = (tau / 2) / max_torque
    turn = -K_YAW * obs[:, 3]
    return torch.stack([forward, turn], dim=1)
