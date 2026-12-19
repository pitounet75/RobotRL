"""Visualise une politique (ou le LQR) SANS le rendu d'Isaac Sim : video MP4 + image.

Utile quand la fenetre d'Isaac Sim ne s'ouvre pas (rendu RTX qui plante) : la physique
tourne sans fenetre, on enregistre l'etat des robots, puis matplotlib dessine.

Usage (depuis la racine du depot) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/viz.py                                   # dernier essai
    H:\\isaac_env_v5\\python.exe IsaacPoc/viz.py --run 2026-12-19_15-52-06_F_50hz --checkpoint model_250.pt
    H:\\isaac_env_v5\\python.exe IsaacPoc/viz.py --lqr                             # le LQR, pour comparer

Produit dans IsaacPoc/logs/viz/ : <nom>.mp4 (animation) et <nom>.png (courbes).
Chaque robot part d'un etat aleatoire (penche, lance, en rotation), comme dans play.py.
"""

import argparse
import glob
import os
import re
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--run", type=str, default=None, help="dossier de l'essai (defaut : le plus recent)")
parser.add_argument("--checkpoint", type=str, default=None, help="fichier model_*.pt (defaut : le dernier)")
parser.add_argument("--lqr", action="store_true", help="visualiser le LQR au lieu d'une politique")
parser.add_argument("--num_robots", type=int, default=6)
parser.add_argument("--duration", type=float, default=8.0, help="[s]")
parser.add_argument("--seed", type=int, default=0, help="change les etats de depart")
args = parser.parse_args()
app = AppLauncher(headless=True).app

POC_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, POC_DIR)

import math  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from balance import overrides  # noqa: E402
from balance.agent_cfg import BalancePPOCfg  # noqa: E402
from balance.env import BalanceEnv  # noqa: E402
from balance.env_cfg import BalanceEnvCfg  # noqa: E402
from balance.lqr import lqr_actions, lqr_gains  # noqa: E402
from isaaclab.utils.math import euler_xyz_from_quat  # noqa: E402


def find_checkpoint(agent_cfg) -> str:
    root = os.path.join(POC_DIR, "logs", "rsl_rl", agent_cfg.experiment_name)
    runs = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d))) if os.path.isdir(root) else []
    if not runs:
        raise SystemExit(f"Aucun essai dans {root} : lancer d'abord IsaacPoc/train.py")
    run = args.run or runs[-1]
    if args.checkpoint:
        return os.path.join(root, run, args.checkpoint)
    models = glob.glob(os.path.join(root, run, "model_*.pt"))
    return max(models, key=lambda p: int(re.findall(r"model_(\d+)\.pt", p)[0]))


def simulate():
    env_cfg, agent_cfg = BalanceEnvCfg(), BalancePPOCfg()
    ckpt = None
    if not args.lqr:
        ckpt = find_checkpoint(agent_cfg)
        overrides.apply(env_cfg, agent_cfg, overrides.load(os.path.dirname(ckpt)))
    env_cfg.scene.num_envs = args.num_robots
    env_cfg.episode_length_s = args.duration + 1.0
    env_cfg.sim.device = agent_cfg.device
    env_cfg.seed = args.seed
    raw = BalanceEnv(env_cfg)

    if args.lqr:
        K = torch.tensor(lqr_gains(raw.step_dt), device=raw.device, dtype=torch.float32)
        policy = lambda o: lqr_actions(o["policy"], K, env_cfg.max_torque)  # noqa: E731
        env, name = raw, "lqr"
        obs, _ = raw.reset()
    else:
        from rsl_rl.runners import OnPolicyRunner

        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

        env = RslRlVecEnvWrapper(raw, clip_actions=agent_cfg.clip_actions)
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
        runner.load(ckpt)
        policy = runner.get_inference_policy(device=agent_cfg.device)
        run_name = os.path.basename(os.path.dirname(ckpt))
        name = f"{run_name}_{os.path.splitext(os.path.basename(ckpt))[0]}"
        print(f"[INFO] Politique : {ckpt}")
        env.reset()
        obs = env.get_observations()

    keys = ("t", "x", "y", "heading", "s", "pitch", "v", "yaw_rate", "wheel", "tau", "fell")
    rec = {k: [] for k in keys}
    s = torch.zeros(raw.num_envs, device=raw.device)  # distance parcourue le long du cap (odometrie)
    fell = torch.zeros(raw.num_envs, dtype=torch.bool, device=raw.device)
    steps = int(args.duration / raw.step_dt)
    with torch.inference_mode():
        for i in range(steps):
            actions = policy(obs)
            out = env.step(actions)
            obs = out[0]
            if args.lqr:
                fell |= out[2]
            else:
                fell |= out[2].bool() & ~out[3]["time_outs"].bool()
            pitch, _, v, yaw_rate = raw._state()
            s += v * raw.step_dt
            d = raw.robot.data
            pos = d.root_pos_w[:, :2] - raw.scene.env_origins[:, :2]
            _, _, heading = euler_xyz_from_quat(d.root_quat_w)
            for k, val in (
                ("t", torch.full_like(v, (i + 1) * raw.step_dt)), ("x", pos[:, 0]), ("y", pos[:, 1]),
                ("heading", heading), ("s", s), ("pitch", pitch), ("v", v), ("yaw_rate", yaw_rate),
                ("wheel", d.joint_pos[:, raw._wheel_ids].mean(dim=1)), ("tau", raw.torques.mean(dim=1)),
                ("fell", fell.float()),
            ):
                rec[k].append(val.clone().cpu().numpy())
    return {k: np.stack(v_, axis=1) for k, v_ in rec.items()}, name, raw.step_dt, env_cfg


def draw(rec, name, dt, cfg):
    import imageio_ffmpeg
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.animation as animation
    import matplotlib.pyplot as plt

    plt.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()
    out_dir = os.path.join(POC_DIR, "logs", "viz")
    os.makedirs(out_dir, exist_ok=True)
    n, T = rec["pitch"].shape
    r, body_w, body_h = cfg.wheel_radius, 0.06, 0.24
    colors = plt.cm.tab10(np.arange(n) % 10)
    label = "LQR" if name == "lqr" else f"PPO — {name}"

    # ---------------- image recapitulative ----------------
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    t = rec["t"][0]
    for k in range(n):
        ax[0, 0].plot(t, np.degrees(rec["pitch"][k]), color=colors[k], lw=1)
        ax[0, 1].plot(t, rec["v"][k], color=colors[k], lw=1)
        ax[1, 0].plot(t, rec["yaw_rate"][k], color=colors[k], lw=1)
        ax[1, 1].plot(rec["x"][k], rec["y"][k], color=colors[k], lw=1)
        ax[1, 1].plot(rec["x"][k, 0], rec["y"][k, 0], "o", color=colors[k], ms=4)
    for a, title in zip(ax.flat, ("tangage [deg]", "vitesse d'avance [m/s]", "vitesse de lacet [rad/s]",
                                  "trajectoire vue de dessus [m] (o = depart)")):
        a.set_title(title)
        a.grid(alpha=0.3)
    for a in (ax[0, 0], ax[0, 1], ax[1, 0]):
        a.set_xlabel("t [s]")
    ax[1, 1].set_aspect("equal", adjustable="datalim")
    fig.suptitle(f"{label} — {n} robots, departs aleatoires")
    fig.tight_layout()
    png = os.path.join(out_dir, f"{name}.png")
    fig.savefig(png, dpi=110)
    plt.close(fig)

    # ---------------- animation ----------------
    fps = 25
    stride = max(1, round(1 / (fps * dt)))
    frames = range(0, T, stride)
    cols = 3
    rows = math.ceil(n / cols)
    fig = plt.figure(figsize=(13, 2.3 * rows + 3.6), layout="constrained")
    gs = fig.add_gridspec(rows + 1, cols, height_ratios=[1] * rows + [1.5])
    side_axes = [fig.add_subplot(gs[k // cols, k % cols]) for k in range(n)]
    top = fig.add_subplot(gs[rows, :2])
    curve = fig.add_subplot(gs[rows, 2])

    body_patches, wheel_patches, spokes, texts = [], [], [], []
    for k, a in enumerate(side_axes):
        a.set_xlim(-0.6, 0.6)
        a.set_ylim(-0.02, 0.44)  # la place du haut sert au texte
        a.set_aspect("equal")
        a.axhline(0, color="0.4", lw=1)
        a.set_xticks([])
        a.set_yticks([])
        body = plt.Polygon(np.zeros((4, 2)), closed=True, fc=colors[k], ec="k", alpha=0.85)
        wheel = plt.Circle((0, r), r, fc="0.2", ec="k")
        a.add_patch(body)
        a.add_patch(wheel)
        (spoke,) = a.plot([], [], color="w", lw=2)
        txt = a.text(0.02, 0.95, "", transform=a.transAxes, va="top", fontsize=8, family="monospace")
        body_patches.append(body)
        wheel_patches.append(wheel)
        spokes.append(spoke)
        texts.append(txt)
    lim = max(0.5, np.abs(np.concatenate([rec["x"], rec["y"]])).max() + 0.15)
    top.set_xlim(-lim, lim)
    top.set_ylim(-lim * 0.45, lim * 0.45)
    top.set_aspect("equal", adjustable="box")
    top.set_title("vue de dessus (fleche = cap)", fontsize=9)
    top.grid(alpha=0.3)
    trails = [top.plot([], [], color=colors[k], lw=1)[0] for k in range(n)]
    arrows = [top.plot([], [], color=colors[k], lw=2.5)[0] for k in range(n)]
    curve.set_xlim(0, rec["t"][0, -1])
    pmax = max(2.0, np.degrees(np.abs(rec["pitch"])).max() * 1.1)
    curve.set_ylim(-pmax, pmax)
    curve.set_title("tangage [deg]", fontsize=9)
    curve.grid(alpha=0.3)
    plines = [curve.plot([], [], color=colors[k], lw=1)[0] for k in range(n)]
    clock = fig.suptitle("")

    def corners(p, s0):
        pts = np.array([[-body_w / 2, 0], [body_w / 2, 0], [body_w / 2, body_h], [-body_w / 2, body_h]])
        c, sn = math.cos(p), math.sin(p)
        # p > 0 : le haut penche vers +x
        return np.stack([pts[:, 0] * c + pts[:, 1] * sn + s0, -pts[:, 0] * sn + pts[:, 1] * c + r], axis=1)

    def update(fi):
        i = frames[fi]
        for k in range(n):
            # La vue de cote suit le robot : on affiche sa position relative a sa moyenne.
            s0 = rec["s"][k, i]
            view = np.clip(s0, -0.5, 0.5)
            body_patches[k].set_xy(corners(rec["pitch"][k, i], view))
            wheel_patches[k].center = (view, r)
            a = -rec["wheel"][k, i]
            spokes[k].set_data([view, view + r * 0.9 * math.cos(a)], [r, r + r * 0.9 * math.sin(a)])
            status = "TOMBE" if rec["fell"][k, i] else ""
            texts[k].set_text(f"p={math.degrees(rec['pitch'][k, i]):+5.1f}°  v={rec['v'][k, i]:+.2f} m/s\n"
                              f"lacet={rec['yaw_rate'][k, i]:+.2f} rad/s  odo={s0:+.2f} m {status}")
            trails[k].set_data(rec["x"][k, : i + 1], rec["y"][k, : i + 1])
            h = rec["heading"][k, i]
            x, y = rec["x"][k, i], rec["y"][k, i]
            arrows[k].set_data([x, x + 0.12 * math.cos(h)], [y, y + 0.12 * math.sin(h)])
            plines[k].set_data(rec["t"][k, : i + 1], np.degrees(rec["pitch"][k, : i + 1]))
        clock.set_text(f"{label}    t = {rec['t'][0, i]:4.1f} s")
        return []

    anim = animation.FuncAnimation(fig, update, frames=len(frames), interval=1000 / fps, blit=False)
    mp4 = os.path.join(out_dir, f"{name}.mp4")
    anim.save(mp4, fps=fps, dpi=90, writer="ffmpeg")
    plt.close(fig)
    return mp4, png


def main() -> int:
    rec, name, dt, cfg = simulate()
    mp4, png = draw(rec, name, dt, cfg)
    fell = rec["fell"][:, -1].sum()
    print(f"\n[OK] Video : {mp4}\n[OK] Image : {png}\n     {int(fell)}/{rec['fell'].shape[0]} robots tombes", flush=True)
    return 0


if __name__ == "__main__":
    code = main()
    os._exit(code)
