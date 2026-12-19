"""Entraine la politique d'equilibrage avec rsl_rl (PPO).

Usage (depuis la racine du depot) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/train.py
    H:\\isaac_env_v5\\python.exe IsaacPoc/train.py --max_iterations 100 --num_envs 2048 --run_name essai_bruit
    H:\\isaac_env_v5\\python.exe IsaacPoc/train.py --run_name bruit_fort --set agent.policy.init_noise_std=1.0

Suivre l'entrainement dans un autre terminal :
    H:\\isaac_env_v5\\python.exe -m tensorboard.main --logdir IsaacPoc/logs/rsl_rl

Volontairement plus court que scripts/reinforcement_learning/rsl_rl/train.py d'Isaac Lab :
pas d'enregistrement gym ni de hydra, on construit l'env et le runner a la main.
"""

import argparse
import os
import sys
from datetime import datetime

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=None, help="nombre de robots en parallele (defaut 4096)")
parser.add_argument("--max_iterations", type=int, default=None, help="iterations PPO (defaut 300)")
parser.add_argument("--seed", type=int, default=None)
parser.add_argument("--run_name", type=str, default="", help="suffixe du dossier de log, pour retrouver l'essai")
parser.add_argument("--gui", action="store_true", help="afficher la simulation (beaucoup plus lent)")
parser.add_argument("--set", nargs="*", default=[], metavar="CLE=VALEUR",
                    help="surcharger un reglage, ex. decimation=4 agent.algorithm.gamma=0.99")
args = parser.parse_args()
app = AppLauncher(headless=not args.gui).app

# Les imports Isaac Lab ne sont possibles qu'apres le lancement de l'application.
POC_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, POC_DIR)

import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab.utils.io import dump_yaml  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

from balance import overrides  # noqa: E402
from balance.agent_cfg import BalancePPOCfg  # noqa: E402
from balance.env import BalanceEnv  # noqa: E402
from balance.env_cfg import BalanceEnvCfg  # noqa: E402

torch.backends.cuda.matmul.allow_tf32 = True


def main() -> None:
    env_cfg = BalanceEnvCfg()
    agent_cfg = BalancePPOCfg()
    if args.num_envs is not None:
        env_cfg.scene.num_envs = args.num_envs
    if args.max_iterations is not None:
        agent_cfg.max_iterations = args.max_iterations
    if args.seed is not None:
        agent_cfg.seed = args.seed
    agent_cfg.run_name = args.run_name
    over = overrides.from_cli(env_cfg, agent_cfg, args.set)
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = agent_cfg.device

    log_dir = datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + (f"_{args.run_name}" if args.run_name else "")
    log_dir = os.path.join(POC_DIR, "logs", "rsl_rl", agent_cfg.experiment_name, log_dir)
    print(f"[INFO] Logs : {log_dir}")

    env = RslRlVecEnvWrapper(BalanceEnv(env_cfg), clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)

    # Garder une copie des reglages avec chaque essai : indispensable pour comparer.
    dump_yaml(os.path.join(log_dir, "params", "env.yaml"), env_cfg)
    dump_yaml(os.path.join(log_dir, "params", "agent.yaml"), agent_cfg)
    overrides.save(log_dir, over)

    # init_at_random_ep_len : chaque robot commence a un instant different de son episode,
    # sinon les 4096 robots finissent tous en meme temps et les donnees sont correlees.
    runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
    print(f"\n[OK] Entrainement termine. Evaluer avec : IsaacPoc/play.py\n", flush=True)


if __name__ == "__main__":
    main()
    # app.close() bloque souvent sous Windows : on sort directement.
    os._exit(0)
