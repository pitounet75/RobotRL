"""Evalue (ou montre) la derniere politique entrainee.

Usage (depuis la racine du depot) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/play.py              # evaluation chiffree, sans fenetre
    H:\\isaac_env_v5\\python.exe IsaacPoc/play.py --gui        # regarder 16 robots
    H:\\isaac_env_v5\\python.exe IsaacPoc/play.py --run 2026-12-19_10-00-00 --checkpoint model_150.pt

Critere de reussite (sans fenetre) : 1024 robots, 20 s chacun, depart incline au hasard
(meme plage qu'a l'entrainement), politique sans bruit d'exploration :
  - >= 95 % des robots tiennent les 20 s ;
  - apres la premiere seconde : tangage moyen < 2 deg, vitesse moyenne < 0.1 m/s,
    rotation moyenne < 0.2 rad/s (sans ces deux-la, "tenir en tournant en rond" passait) ;
  - derive < 1 m a la fin (reference : le LQR de tools/lqr_test.py derive de ~0.6 m,
    le temps de freiner depuis une vitesse initiale jusqu'a 1 m/s).
"""

import argparse
import glob
import os
import re
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true")
parser.add_argument("--num_envs", type=int, default=None, help="defaut : 1024 sans fenetre, 16 avec")
parser.add_argument("--run", type=str, default=None, help="dossier de l'essai (defaut : le plus recent)")
parser.add_argument("--checkpoint", type=str, default=None, help="fichier model_*.pt (defaut : le dernier)")
parser.add_argument("--duration", type=float, default=20.0, help="duree de l'evaluation [s]")
args = parser.parse_args()
app = AppLauncher(headless=not args.gui).app

POC_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, POC_DIR)

import math  # noqa: E402

import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

from balance import overrides  # noqa: E402
from balance.agent_cfg import BalancePPOCfg  # noqa: E402
from balance.env import BalanceEnv  # noqa: E402
from balance.env_cfg import BalanceEnvCfg  # noqa: E402


def find_checkpoint(agent_cfg: BalancePPOCfg) -> str:
    root = os.path.join(POC_DIR, "logs", "rsl_rl", agent_cfg.experiment_name)
    runs = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d))) if os.path.isdir(root) else []
    if not runs:
        raise SystemExit(f"Aucun essai dans {root} : lancer d'abord IsaacPoc/train.py")
    run = args.run or runs[-1]
    if args.checkpoint:
        return os.path.join(root, run, args.checkpoint)
    models = glob.glob(os.path.join(root, run, "model_*.pt"))
    return max(models, key=lambda p: int(re.findall(r"model_(\d+)\.pt", p)[0]))


def main() -> int:
    env_cfg = BalanceEnvCfg()
    agent_cfg = BalancePPOCfg()
    ckpt = find_checkpoint(agent_cfg)
    # Memes reglages qu'a l'entrainement (surcharges --set de train.py).
    overrides.apply(env_cfg, agent_cfg, overrides.load(os.path.dirname(ckpt)))
    env_cfg.scene.num_envs = args.num_envs or (16 if args.gui else 1024)
    env_cfg.scene.env_spacing = 1.0
    env_cfg.episode_length_s = args.duration + 1.0  # pas de fin d'episode pendant l'evaluation
    env_cfg.sim.device = agent_cfg.device

    raw_env = BalanceEnv(env_cfg)
    env = RslRlVecEnvWrapper(raw_env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    print(f"[INFO] Politique : {ckpt}")
    runner.load(ckpt)
    policy = runner.get_inference_policy(device=agent_cfg.device)  # moyenne, sans bruit

    n = raw_env.num_envs
    steps = int(args.duration / raw_env.step_dt)
    settle = int(1.0 / raw_env.step_dt)
    dev = raw_env.device

    while True:
        env.reset()
        obs = env.get_observations()
        fell = torch.zeros(n, dtype=torch.bool, device=dev)
        abs_pitch_sum = torch.zeros(n, device=dev)
        abs_vel_sum = torch.zeros(n, device=dev)
        abs_yaw_sum = torch.zeros(n, device=dev)
        peak_torque = torch.zeros(n, device=dev)
        with torch.inference_mode():
            for i in range(steps):
                actions = policy(obs)
                obs, _, dones, extras = env.step(actions)
                fell |= dones.bool() & ~extras["time_outs"].bool()
                pitch, _, lin_vel, yaw_rate = raw_env._state()
                if i >= settle:
                    abs_pitch_sum += pitch.abs()
                    abs_vel_sum += lin_vel.abs()
                    abs_yaw_sum += yaw_rate.abs()
                peak_torque = torch.maximum(peak_torque, raw_env.torques.abs().max(dim=1).values)
            drift = (raw_env.robot.data.root_pos_w[:, :2] - raw_env.scene.env_origins[:, :2]).norm(dim=1)

        ok = ~fell
        k = max(int(ok.sum()), 1)
        survival = ok.float().mean().item() * 100
        mean_pitch = math.degrees((abs_pitch_sum[ok].sum() / (k * (steps - settle))).item()) if ok.any() else float("nan")
        mean_vel = (abs_vel_sum[ok].sum() / (k * (steps - settle))).item() if ok.any() else float("nan")
        mean_yaw = (abs_yaw_sum[ok].sum() / (k * (steps - settle))).item() if ok.any() else float("nan")
        max_drift = drift[ok].max().item() if ok.any() else float("nan")
        med_drift = drift[ok].median().item() if ok.any() else float("nan")
        far = (drift[ok] > 1.0).float().mean().item() * 100 if ok.any() else float("nan")

        print(f"\n=== Evaluation : {n} robots, {args.duration:.0f} s, depart incline jusqu'a "
              f"{math.degrees(env_cfg.init_pitch_range):.0f} deg")
        print(f"  robots debout a la fin  : {survival:6.1f} %   (objectif >= 95 %)")
        print(f"  tangage moyen |p|       : {mean_pitch:6.2f} deg (objectif < 2 deg, apres 1 s)")
        print(f"  vitesse moyenne |v|     : {mean_vel:6.3f} m/s (objectif < 0.1 m/s)")
        print(f"  rotation moyenne |lacet|: {mean_yaw:6.3f} rad/s (objectif < 0.2 rad/s)")
        print(f"  derive mediane / max    : {med_drift:6.3f} / {max_drift:.3f} m (objectif max < 1 m)"
              f"  — {far:.1f} % des robots a plus de 1 m")
        print(f"  couple max utilise      : {peak_torque.max().item():6.3f} N.m (limite {env_cfg.max_torque})")
        passed = survival >= 95 and mean_pitch < 2 and mean_vel < 0.1 and mean_yaw < 0.2 and max_drift < 1.0
        print("RESULTAT :", "REUSSI" if passed else "PAS ENCORE", flush=True)

        if not args.gui or not app.is_running():
            return 0 if passed else 1


if __name__ == "__main__":
    code = main()
    os._exit(code)
