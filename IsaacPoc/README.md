# IsaacPoc — robot d'équilibrage simplifié (Isaac Lab + rsl_rl)

Preuve de concept pour apprendre à sentir `rsl_rl` sur un robot volontairement
simple, avant de modéliser le vrai robot.

Environnement : `H:\isaac_env_v5` (Isaac Sim 5.1, Isaac Lab 0.54.3, rsl_rl 3.1.2).
Toutes les commandes se lancent depuis la racine du dépôt.

## Le robot — `robot/balancer.urdf`

| Pièce | Forme | Masse |
|---|---|---|
| `base_link` (corps) | boîte 6 × 14 × 24 cm, centre 12 cm au-dessus de l'essieu | 1,1 kg |
| `left_wheel`, `right_wheel` | visuel cylindre r = 5 cm, **collision sphère** r = 5 cm | 0,1 kg |

- Origine de `base_link` = axe des roues. x = avant, y = gauche, z = haut.
- Articulations `left_wheel_joint` / `right_wheel_joint`, axe +y, couple max 1 N·m.
  Couple positif ⇒ le robot avance vers +x.

## Analyser l'URDF

| Outil | Ce qu'il apporte | Commande |
|---|---|---|
| `tools/inspect_urdf.py` | arbre, masses, inerties valides, CdM, temps de chute, couple dispo. Sans dépendance. | `H:\isaac_env_v5\python.exe IsaacPoc/tools/inspect_urdf.py IsaacPoc/robot/balancer.urdf` |
| `tools/drop_test.py` | charge le robot **dans Isaac** et vérifie : masses PhysX, hauteur au sol, chute libre vs théorie, sens du couple. | `H:\isaac_env_v5\python.exe IsaacPoc/tools/drop_test.py` (ajouter `--gui` pour regarder) |
| `tools/convert_urdf.py` | génère `robot/usd/balancer.usd` à ouvrir dans Isaac Sim (*File > Open*, puis *Show by type > Physics > Colliders* pour voir les sphères). | `H:\isaac_env_v5\python.exe IsaacPoc/tools/convert_urdf.py` |
| Extension VS Code **URDF Visualizer** | aperçu 3D direct dans l'éditeur, rechargé à chaque sauvegarde. | via le marketplace VS Code |
| Visionneuse web **urdf-loaders** (gkjohnson.github.io/urdf-loaders) | glisser-déposer l'URDF pour le voir et bouger les articulations. | navigateur |

Résultat de référence (`drop_test.py`) : masse 1,300 kg, essieu à 0,050 m,
τ de chute mesuré ≈ 88 ms pour ≈ 83 ms théorique (roues libres), couple +0,3 N·m ⇒ +x.

## Entraîner et évaluer

| Fichier | Rôle |
|---|---|
| `balance/env_cfg.py` | **tous les boutons** : fréquences, couple, plages de départ, poids de récompense |
| `balance/env.py` | observations, récompense, chute, remise à zéro (une méthode chacune) |
| `balance/agent_cfg.py` | réglages PPO de `rsl_rl` (bruit d'exploration, normalisation, gamma…) |
| `train.py` | entraîne ; un dossier par essai dans `logs/rsl_rl/isaacpoc_balance/` avec les réglages copiés dans `params/` |
| `play.py` | évalue le dernier modèle (critère chiffré) ou le montre avec `--gui` |

```
H:\isaac_env_v5\python.exe IsaacPoc/train.py --run_name baseline
H:\isaac_env_v5\python.exe -m tensorboard.main --logdir IsaacPoc/logs/rsl_rl
H:\isaac_env_v5\python.exe IsaacPoc/play.py
H:\isaac_env_v5\python.exe IsaacPoc/play.py --gui
```

**Critère de réussite** (`play.py`) : 1024 robots, 20 s, départ incliné jusqu'à 14°,
politique sans bruit → ≥ 95 % debout, tangage moyen < 2°, dérive < 0,5 m.

**Quoi regarder dans TensorBoard :**
- `Train/mean_episode_length` : monte jusqu'au plafond (≈ 2000 pas = 10 s) quand le robot ne tombe plus.
  C'est la première courbe à surveiller.
- `Episode_Termination/fell` : nombre de chutes par itération, doit tomber vers 0.
- `Episode_Reward/*` : un terme par courbe. Si une pénalité devient plus grande que `alive`,
  la politique peut préférer tomber vite plutôt que de payer la pénalité : c'est le piège classique.
- `Policy/mean_noise_std` : le bruit d'exploration, qui doit baisser doucement. S'il monte, PPO ne trouve pas de direction.
- `Loss/learning_rate` : avec `schedule="adaptive"`, il baisse si les mises à jour sont trop brutales.

**Expériences pour sentir `rsl_rl`** (une à la fois, avec `--run_name` pour comparer) :
1. `init_noise_std = 1.0` dans `agent_cfg.py` → reproduit en partie l'ancien échec.
2. `actor_obs_normalization = False` → voir l'effet de la normalisation.
3. `gamma = 0.95` → horizon de 0,1 s : la politique voit la chute trop tard.
4. `rew_pitch = -50` → une pénalité qui écrase le bonus `alive`.
5. `decimation = 8` (politique à 50 Hz, sous les 120 Hz conseillés).

## À noter

- Isaac Sim bloque souvent à `app.close()` sous Windows : les scripts sortent avec `os._exit`.
- `τ ≈ 83 ms` ⇒ contrôler à **≥ 120 Hz** (≈ 10 pas par τ). L'ancien essai tournait à 120 Hz pile.
- Couple max 1 N·m par roue ≈ 30 m/s² d'accélération possible : largement assez,
  et c'est un bouton à garder en tête pour le bruit d'exploration de PPO.
