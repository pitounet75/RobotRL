"""Controleur classique (LQR) dans l'environnement RL : l'env est-il sain ?

Usage (depuis la racine du depot) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/lqr_test.py           # evaluation chiffree
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/lqr_test.py --gui

Meme environnement, memes observations [tangage, vitesse de tangage, vitesse, lacet],
meme espace d'action [avance, virage] que la politique RL. Si ce controleur lineaire tient
le robot immobile, la tache est faisable et un echec du RL vient de l'apprentissage ;
sinon, c'est l'environnement qu'il faut corriger.

Le controleur lui-meme est dans balance/lqr.py.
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

import torch  # noqa: E402

from balance.env import BalanceEnv  # noqa: E402
from balance.lqr import lqr_actions, lqr_gains  # noqa: E402
from balance.env_cfg import BalanceEnvCfg  # noqa: E402


def main() -> int:
    cfg = BalanceEnvCfg()
    cfg.scene.num_envs = args.num_envs or (16 if args.gui else 1024)
    cfg.episode_length_s = args.duration + 1.0
    env = BalanceEnv(cfg)
    K = torch.tensor(lqr_gains(env.step_dt), device=env.device, dtype=torch.float32)
    print(f"[INFO] LQR discret a {1 / env.step_dt:.0f} Hz, gains (v, p, p') : {K.tolist()}")

    n, dev = env.num_envs, env.device
    steps = int(args.duration / env.step_dt)
    settle = int(1.0 / env.step_dt)
    obs, _ = env.reset()
    fell = torch.zeros(n, dtype=torch.bool, device=dev)
    sums = torch.zeros(3, n, device=dev)
    with torch.inference_mode():
        for i in range(steps):
            actions = lqr_actions(obs["policy"], K, cfg.max_torque)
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
