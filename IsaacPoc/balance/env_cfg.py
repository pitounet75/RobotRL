"""Configuration de l'environnement d'equilibrage.

Tous les boutons a tourner sont ici. Chaque valeur est commentee avec
l'effet attendu, pour pouvoir experimenter une chose a la fois.
"""

from __future__ import annotations

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.envs import DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass

URDF_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot", "balancer.urdf")

WHEEL_RADIUS = 0.05  # [m] doit correspondre a l'URDF
MAX_TORQUE = 1.0  # [N.m] par roue, doit correspondre a <limit effort> de l'URDF

ROBOT_CFG = ArticulationCfg(
    prim_path="/World/envs/env_.*/Robot",
    spawn=sim_utils.UrdfFileCfg(
        asset_path=URDF_PATH,
        fix_base=False,
        merge_fixed_joints=False,
        joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
            # Pilotage en couple pur : pas de ressort ni d'amortisseur dans l'articulation.
            gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0),
            target_type="none",
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=4,
            solver_velocity_iteration_count=1,
        ),
    ),
    # Essieu a la hauteur du rayon de roue : les spheres touchent le sol quel que soit l'angle.
    init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, WHEEL_RADIUS + 0.001)),
    actuators={
        "wheels": ImplicitActuatorCfg(
            joint_names_expr=[".*_wheel_joint"],
            effort_limit_sim=MAX_TORQUE,
            velocity_limit_sim=60.0,
            stiffness=0.0,
            damping=0.0,
        )
    },
)


@configclass
class BalanceEnvCfg(DirectRLEnvCfg):
    # ---------------- temps ----------------
    # Physique a 400 Hz, politique a 400/decimation = 200 Hz.
    # Le robot tombe avec tau ~ 83 ms : il faut >= 120 Hz de controle.
    sim: SimulationCfg = SimulationCfg(dt=1 / 400, render_interval=2)
    decimation = 2
    episode_length_s = 20.0  # = duree de l'evaluation : en 10 s, "partir en accelerant doucement" passait

    # ---------------- espaces ----------------
    # obs = [tangage, vitesse de tangage, vitesse d'avance, vitesse de lacet]
    observation_space = 4
    # actions = [avance, virage], dans [-1, 1].
    #   couple gauche = avance * max_torque - virage * max_turn_torque
    #   couple droite = avance * max_torque + virage * max_turn_torque
    # Lecon du run "bounded" : avec une action par roue, le bruit d'exploration (independant
    # sur chaque roue) fait tourner le robot en permanence, et PPO a fini par apprendre a
    # pirouetter. Separer avance et virage rend "ne pas tourner" trivial : virage = 0.
    action_space = 2
    max_turn_torque = 0.2  # [N.m] part maximale du couple consacree au virage
    state_space = 0

    # ---------------- scene ----------------
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=4096, env_spacing=1.0, replicate_physics=True, clone_in_fabric=True
    )
    robot_cfg: ArticulationCfg = ROBOT_CFG
    wheel_radius = WHEEL_RADIUS
    max_torque = MAX_TORQUE

    # ---------------- reset ----------------
    init_pitch_range = 0.25  # [rad] tangage initial tire dans [-x, +x] (~14 deg)
    init_pitch_rate_range = 0.5  # [rad/s] vitesse de tangage initiale tiree dans [-x, +x]
    # [m/s] vitesse d'avance initiale tiree dans [-x, +x]. Lecon du run "fwd_turn" : en partant
    # toujours a l'arret, la politique ne voyait presque jamais "je roule, il faut freiner".
    init_lin_vel_range = 1.0

    # ---------------- fin d'episode ----------------
    max_pitch = 0.8  # [rad] au-dela (~46 deg), on considere le robot tombe

    # ---------------- recompense ----------------
    # Recompense par pas de politique (200 par seconde).
    #
    # Lecon du premier essai (run "baseline") : des penalites quadratiques NON BORNEES
    # (-0.5 v^2...) depassaient le bonus "vivant" a grande vitesse → recompense par pas
    # negative, et PPO s'est fige dans "tenir en reculant a 2 m/s en tournant en rond".
    #
    # Ici, chaque terme de style est BORNE et POSITIF : poids * exp(-(x / sigma)^2),
    # qui vaut `poids` quand x = 0 et ~0 quand |x| >> sigma. Un pas vivant rapporte donc
    # toujours entre ~1 et 3.5 : tomber coute toujours, et l'immobilite paie des le debut.
    # sigma = l'ecart "tolere" : a x = sigma, le terme vaut 37 % de son maximum.
    rew_alive = 1.0
    rew_upright = 1.0  # rester vertical
    sigma_pitch = 0.2  # [rad] ~11 deg
    rew_still = 1.5  # rester sur place
    sigma_lin_vel = 0.5  # [m/s]
    rew_no_spin = 1.0  # ne pas tourner sur soi-meme
    sigma_yaw_rate = 0.7  # [rad/s]
    rew_torque = -0.02  # x somme(couple^2), au plus -0.04 : economiser les moteurs
