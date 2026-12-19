"""Controleur classique (LQR) dans l'environnement RL : l'env est-il sain ?

Usage (depuis la racine du depot) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/lqr_test.py           # evaluation chiffree
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/lqr_test.py --gui

Meme environnement, memes observations [tangage, vitesse de tangage, vitesse, lacet],
meme espace d'action [avance, virage] que la politique RL. Si ce controleur lineaire tient
le robot immobile, la tache est faisable et un echec du RL vient de l'apprentissage ;
sinon, c'est l'environnement qu'il faut corriger.

Modele lineaire du pendule a roues (x = position, p = tangage, tau = couple total roues) :
  (M + Iw/r^2 + m) x'' + m l p''          = tau / r
  m l x''          + (Ib + m l^2) p'' - m g l p = -tau
"""

import argparse
import math
import os
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true")
parser.add_argument("--num_envs", type=int, default=None)
parser.add_argument("--duration", type=float, default=20.0)
args = parser.parse_args()
app = AppLauncher(headless=not args.gui).app

POC_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, POC_DIR)

import numpy as np  # noqa: E402
import scipy.linalg  # noqa: E402
import torch  # noqa: E402

from balance.env import BalanceEnv  # noqa: E402
from balance.env_cfg import BalanceEnvCfg  # noqa: E402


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


def main() -> int:
    cfg = BalanceEnvCfg()
    cfg.scene.num_envs = args.num_envs or (16 if args.gui else 1024)
    cfg.episode_length_s = args.duration + 1.0
    env = BalanceEnv(cfg)
    K = torch.tensor(lqr_gains(env.step_dt), device=env.device, dtype=torch.float32)
    print(f"[INFO] LQR discret a {1 / env.step_dt:.0f} Hz, gains (v, p, p') : {K.tolist()}")
    k_yaw = 0.5  # virage : amortir la vitesse de lacet

    n, dev = env.num_envs, env.device
    steps = int(args.duration / env.step_dt)
    settle = int(1.0 / env.step_dt)
    obs, _ = env.reset()
    fell = torch.zeros(n, dtype=torch.bool, device=dev)
    sums = torch.zeros(3, n, device=dev)
    with torch.inference_mode():
        for i in range(steps):
            o = obs["policy"]  # [p, p', v, lacet]
            state = torch.stack([o[:, 2], o[:, 0], o[:, 1]], dim=1)  # [v, p, p']
            tau = -(state * K).sum(dim=1)  # couple total sur les 2 roues
            forward = (tau / 2) / cfg.max_torque
            turn = -k_yaw * o[:, 3]  # en unites d'action (x max_turn_torque)
            actions = torch.stack([forward, turn], dim=1)
            obs, _, term, trunc, _ = env.step(actions)
            fell |= term
            if i >= settle:
                p, _, v, yr = env._state()
                sums += torch.stack([p.abs(), v.abs(), yr.abs()])
        drift = (env.robot.data.root_pos_w[:, :2] - env.scene.env_origins[:, :2]).norm(dim=1)
    ok = ~fell
    k = max(int(ok.sum()), 1) * (steps - settle)
    print(f"\n=== LQR : {n} robots, {args.duration:.0f} s")
    print(f"  debout       : {ok.float().mean().item() * 100:.1f} %")
    print(f"  |tangage|    : {math.degrees(sums[0][ok].sum().item() / k):.2f} deg")
    print(f"  |vitesse|    : {sums[1][ok].sum().item() / k:.3f} m/s")
    print(f"  |lacet|      : {sums[2][ok].sum().item() / k:.3f} rad/s")
    print(f"  derive max   : {drift[ok].max().item() if ok.any() else float('nan'):.3f} m", flush=True)
    if args.gui:
        while app.is_running():
            env.step(torch.zeros(n, 2, device=dev))
    return 0


if __name__ == "__main__":
    code = main()
    os._exit(code)
