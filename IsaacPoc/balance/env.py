"""Environnement d'equilibrage (Isaac Lab, style Direct).

Ordre d'appel a chaque pas de politique (DirectRLEnv.step) :
  _pre_physics_step(actions)            une fois
  _apply_action()                       `decimation` fois, avec un pas physique a chaque fois
  _get_dones()                          → tombe ? temps ecoule ?
  _get_rewards()                        → recompense du pas
  _reset_idx(envs termines)             → remise a zero de ceux qui sont tombes
  _get_observations()                   → ce que la politique verra au pas suivant
"""

from __future__ import annotations

from collections.abc import Sequence

import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.envs import DirectRLEnv
from isaaclab.sim.spawners.from_files import spawn_ground_plane
from isaaclab.utils.math import sample_uniform

from .env_cfg import BalanceEnvCfg


class BalanceEnv(DirectRLEnv):
    cfg: BalanceEnvCfg

    def __init__(self, cfg: BalanceEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self._wheel_ids, _ = self.robot.find_joints([".*_wheel_joint"])
        self.actions = torch.zeros(self.num_envs, 2, device=self.device)
        self.torques = torch.zeros(self.num_envs, 2, device=self.device)
        # Somme de chaque terme de recompense sur l'episode → courbes TensorBoard separees.
        self._episode_sums = {
            k: torch.zeros(self.num_envs, device=self.device)
            for k in ("alive", "upright", "still", "no_spin", "yaw_quad", "torque")
        }

    # ------------------------------------------------------------------ scene
    def _setup_scene(self) -> None:
        self.robot = Articulation(self.cfg.robot_cfg)
        spawn_ground_plane(prim_path="/World/ground", cfg=self.cfg.ground_cfg)
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[])
        self.scene.articulations["robot"] = self.robot
        light = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light.func("/World/Light", light)

    # ------------------------------------------------------------------ etat
    def _state(self) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """Grandeurs mesurables sur un vrai robot, dans le repere du robot.

        - tangage : depuis la gravite vue par le robot (comme un accelerometre).
          g_b = (sin p, 0, -cos p) pour un tangage p autour de y → p = atan2(g_x, -g_z).
          p > 0 : le haut du robot penche vers l'avant (+x).
        - vitesse de tangage / lacet : gyroscope (vitesse angulaire, repere robot).
        - vitesse d'avance : encodeurs + gyroscope. La vitesse d'une roue mesuree par
          l'encodeur est RELATIVE au corps ; au sol v = r * (w_roue + vitesse_tangage).
        """
        d = self.robot.data
        g = d.projected_gravity_b
        pitch = torch.atan2(g[:, 0], -g[:, 2])
        pitch_rate = d.root_ang_vel_b[:, 1]
        yaw_rate = d.root_ang_vel_b[:, 2]
        wheel_vel = d.joint_vel[:, self._wheel_ids].mean(dim=1)
        lin_vel = self.cfg.wheel_radius * (wheel_vel + pitch_rate)
        return pitch, pitch_rate, lin_vel, yaw_rate

    # ------------------------------------------------------------------ actions
    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        # Le journal n'est rempli que les pas ou des robots sont remis a zero : on l'efface
        # sinon rsl_rl re-enregistre l'ancienne valeur a chaque pas (courbes "figees").
        self.extras.pop("log", None)
        self.actions = actions.clamp(-1.0, 1.0)
        forward = self.actions[:, 0] * self.cfg.max_torque
        turn = self.actions[:, 1] * self.cfg.max_turn_torque
        # Ordre des roues = ordre de self._wheel_ids (gauche puis droite, cf. find_joints).
        self.torques = torch.stack([forward - turn, forward + turn], dim=1).clamp(
            -self.cfg.max_torque, self.cfg.max_torque
        )

    def _apply_action(self) -> None:
        self.robot.set_joint_effort_target(self.torques, joint_ids=self._wheel_ids)

    # ------------------------------------------------------------------ observations
    def _get_observations(self) -> dict:
        pitch, pitch_rate, lin_vel, yaw_rate = self._state()
        obs = torch.stack([pitch, pitch_rate, lin_vel, yaw_rate], dim=-1)
        return {"policy": obs}

    # ------------------------------------------------------------------ recompense
    def _get_rewards(self) -> torch.Tensor:
        pitch, _, lin_vel, yaw_rate = self._state()
        alive = 1.0 - self.reset_terminated.float()  # rien le pas ou il tombe
        c = self.cfg
        # Termes bornes : poids * exp(-(x/sigma)^2), nuls le pas ou le robot tombe.
        terms = {
            "alive": c.rew_alive * alive,
            "upright": c.rew_upright * torch.exp(-((pitch / c.sigma_pitch) ** 2)) * alive,
            "still": c.rew_still * torch.exp(-((lin_vel / c.sigma_lin_vel) ** 2)) * alive,
            "no_spin": c.rew_no_spin * torch.exp(-((yaw_rate / c.sigma_yaw_rate) ** 2)) * alive,
            "yaw_quad": c.rew_yaw_quad * yaw_rate**2,
            "torque": c.rew_torque * (self.torques**2).sum(dim=1),
        }
        # x dt : la recompense devient "par seconde" au lieu de "par pas" (convention Isaac Lab).
        # Lecon des runs v_200hz / v_100hz : sans ce facteur, a 200 Hz la valeur estimee par le
        # critique montait vers ~900, sa perte (~600) ecrasait celle de l'acteur (~0.005), et
        # comme rsl_rl coupe la norme du gradient des DEUX reseaux ensemble (max_grad_norm),
        # l'acteur n'apprenait plus que le gros signal "ne pas tomber", jamais "rester immobile".
        dt = self.step_dt
        for k, v in terms.items():
            self._episode_sums[k] += v * dt
        return torch.stack(list(terms.values())).sum(dim=0) * dt

    # ------------------------------------------------------------------ fin d'episode
    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        pitch, _, _, _ = self._state()
        fell = pitch.abs() > self.cfg.max_pitch
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return fell, time_out

    # ------------------------------------------------------------------ reset
    def _reset_idx(self, env_ids: Sequence[int] | None) -> None:
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        # Journal : moyenne par seconde de chaque terme sur les episodes qui se terminent.
        log = {}
        for k, s in self._episode_sums.items():
            log[f"Episode_Reward/{k}"] = s[env_ids].mean() / self.max_episode_length_s
            s[env_ids] = 0.0
        log["Episode_Termination/fell"] = self.reset_terminated[env_ids].float().sum()
        log["Episode_Termination/time_out"] = self.reset_time_outs[env_ids].float().sum()
        self.extras["log"] = log

        super()._reset_idx(env_ids)
        n = len(env_ids)

        # Pose : a l'origine de l'environnement, incline d'un tangage aleatoire autour de y.
        pitch0 = sample_uniform(-self.cfg.init_pitch_range, self.cfg.init_pitch_range, (n,), self.device)
        root = self.robot.data.default_root_state[env_ids].clone()
        root[:, :3] += self.scene.env_origins[env_ids]
        root[:, 3:7] = torch.stack(
            [torch.cos(pitch0 / 2), torch.zeros_like(pitch0), torch.sin(pitch0 / 2), torch.zeros_like(pitch0)], dim=-1
        )
        # Vitesses : avance v le long de x (le robot n'a pas encore tourne), tangage w_p.
        v0 = sample_uniform(-self.cfg.init_lin_vel_range, self.cfg.init_lin_vel_range, (n,), self.device)
        w_p0 = sample_uniform(-self.cfg.init_pitch_rate_range, self.cfg.init_pitch_rate_range, (n,), self.device)
        yaw0 = sample_uniform(-self.cfg.init_yaw_rate_range, self.cfg.init_yaw_rate_range, (n,), self.device)
        root[:, 7:13] = 0.0
        root[:, 7] = v0
        root[:, 11] = w_p0
        root[:, 12] = yaw0
        self.robot.write_root_pose_to_sim(root[:, :7], env_ids)
        # "link" : vitesse de l'origine de base_link (l'essieu), pas du centre de masse.
        self.robot.write_root_link_velocity_to_sim(root[:, 7:], env_ids)

        # Roues coherentes avec le roulement sans glissement : chaque roue avance a
        # v -/+ lacet * demi-voie (gauche = +y), et w_roue = v_roue / r - w_p.
        joint_pos = self.robot.data.default_joint_pos[env_ids]
        d, r = self.cfg.wheel_half_track, self.cfg.wheel_radius
        joint_vel = torch.stack([(v0 - yaw0 * d) / r - w_p0, (v0 + yaw0 * d) / r - w_p0], dim=1)
        self.robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)

        self.actions[env_ids] = 0.0
        self.torques[env_ids] = 0.0
