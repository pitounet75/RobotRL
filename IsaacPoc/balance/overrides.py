"""Surcharges de reglages en ligne de commande : --set cle=valeur.

    --set decimation=4 rew_still=2.0            → reglages de l'environnement (env_cfg.py)
    --set agent.algorithm.gamma=0.99            → reglages PPO (agent_cfg.py)
    --set agent.policy.init_noise_std=1.0

Les surcharges sont enregistrees dans <essai>/params/overrides.json ;
play.py les relit pour evaluer avec exactement les memes reglages.
"""

from __future__ import annotations

import ast
import json
import os


def _parse(items: list[str]) -> dict[str, object]:
    out = {}
    for item in items:
        key, _, raw = item.partition("=")
        if not _:
            raise SystemExit(f"--set attend cle=valeur, recu : {item!r}")
        try:
            out[key.strip()] = ast.literal_eval(raw)
        except (ValueError, SyntaxError):
            out[key.strip()] = raw  # chaine brute (ex. activation=tanh)
    return out


def apply(env_cfg, agent_cfg, overrides: dict[str, object]) -> None:
    for key, value in overrides.items():
        target, path = (agent_cfg, key.split(".")[1:]) if key.startswith("agent.") else (env_cfg, key.split("."))
        obj = target
        for p in path[:-1]:
            obj = getattr(obj, p)
        if not hasattr(obj, path[-1]):
            raise SystemExit(f"--set : reglage inconnu {key!r}")
        setattr(obj, path[-1], value)
        print(f"[INFO] Surcharge : {key} = {value!r}")


def from_cli(env_cfg, agent_cfg, items: list[str]) -> dict[str, object]:
    overrides = _parse(items)
    apply(env_cfg, agent_cfg, overrides)
    return overrides


def save(log_dir: str, overrides: dict[str, object]) -> None:
    os.makedirs(os.path.join(log_dir, "params"), exist_ok=True)
    with open(os.path.join(log_dir, "params", "overrides.json"), "w", encoding="utf-8") as f:
        json.dump(overrides, f, indent=2)


def load(run_dir: str) -> dict[str, object]:
    path = os.path.join(run_dir, "params", "overrides.json")
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)
