"""Convertit l'URDF en USD avec le convertisseur d'Isaac Lab (sans interface).

Usage (depuis la racine du depot, avec l'environnement Isaac) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/convert_urdf.py

Produit IsaacPoc/robot/usd/balancer.usd. Si la conversion passe, Isaac Lab
saura charger le robot pendant l'entrainement. Ouvrir le .usd dans Isaac Sim
(File > Open) permet de l'inspecter visuellement et de voir les collisions
(Show by type > Physics > Colliders).
"""

import os

from isaaclab.app import AppLauncher

app = AppLauncher(headless=True).app

from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_DIR = os.path.join(os.path.dirname(HERE), "robot")

cfg = UrdfConverterCfg(
    asset_path=os.path.join(ROBOT_DIR, "balancer.urdf"),
    usd_dir=os.path.join(ROBOT_DIR, "usd"),
    usd_file_name="balancer.usd",
    fix_base=False,            # robot libre (pas fixe au monde)
    merge_fixed_joints=False,
    force_usd_conversion=True,
    joint_drive=UrdfConverterCfg.JointDriveCfg(
        # Pilotage en couple pur : raideur et amortissement nuls.
        gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0),
        target_type="none",
    ),
)
converter = UrdfConverter(cfg)
print(f"\n[OK] USD genere : {converter.usd_path}\n", flush=True)

# app.close() bloque souvent sous Windows : on sort directement.
os._exit(0)
