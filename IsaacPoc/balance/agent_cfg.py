"""Reglages PPO de rsl_rl pour la tache d'equilibrage.

Quantites utiles pour lire ces reglages :
  - une iteration = num_steps_per_env pas x num_envs robots collectes, puis
    num_learning_epochs passes d'apprentissage sur ces donnees, en num_mini_batches morceaux ;
  - avec 4096 robots et 24 pas : ~98 000 transitions par iteration ;
  - a 50 Hz, 24 pas = 0.48 s de vie par robot et par iteration.
"""

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg


@configclass
class BalancePPOCfg(RslRlOnPolicyRunnerCfg):
    experiment_name = "isaacpoc_balance"
    run_name = ""
    seed = 42
    device = "cuda:0"

    num_steps_per_env = 24
    max_iterations = 300
    save_interval = 50

    # Le reseau "policy" (acteur) et le "critic" voient les memes observations.
    obs_groups = {"policy": ["policy"], "critic": ["policy"]}
    clip_actions = None  # l'environnement borne deja les actions a [-1, 1]

    policy = RslRlPpoActorCriticCfg(
        # Bruit d'exploration initial (ecart-type, en unites d'action) : 0.3 → +/-0.3 N.m.
        # L'ancien essai avait 1.0 avec une echelle de 3 N.m : le bruit seul faisait tomber.
        init_noise_std=0.3,
        # Normalisation automatique des observations (moyenne/ecart-type glissants) :
        # le reseau voit des entrees de meme ordre de grandeur.
        actor_obs_normalization=True,
        critic_obs_normalization=True,
        actor_hidden_dims=[64, 64],
        critic_hidden_dims=[64, 64],
        activation="elu",
    )

    algorithm = RslRlPpoAlgorithmCfg(
        num_learning_epochs=5,
        num_mini_batches=4,
        # Pas d'apprentissage FIXE. Avec "adaptive" (1e-3, desired_kl=0.01), quand le bruit
        # d'exploration tombe tres bas (~0.04), le pas remontait et une mise a jour brutale
        # cassait la politique (runs dt_scaled, friction_fixed : 74 % debout a l'iteration 200).
        learning_rate=3e-4,
        schedule="fixed",
        desired_kl=0.01,  # ignore en "fixed", garde pour essayer --set agent.algorithm.schedule='adaptive' 
        # gamma : a 50 Hz, 1/(1-0.98) = 50 pas = 1 s d'horizon. Une chute dure ~0.3-0.5 s,
        # la politique "voit" donc venir la chute assez tot pour l'eviter.
        gamma=0.98,
        lam=0.95,
        entropy_coef=0.01,  # bonus d'exploration : freine l'effondrement du bruit
        clip_param=0.2,
        max_grad_norm=1.0,
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
    )
