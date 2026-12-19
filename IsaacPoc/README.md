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
- Articulations `left_wheel_joint` / `right_wheel_joint`, axe +y, couple max **0,3 N·m**
  (sous la limite de patinage μ·N·r = 1,0 × 6,4 N × 0,05 m = 0,32 N·m). Couple positif ⇒ +x.
- Sol : frottement 1,0 (défini dans `balance/env_cfg.py`, `GROUND_CFG`).

## Analyser l'URDF

| Outil | Ce qu'il apporte | Commande |
|---|---|---|
| `tools/inspect_urdf.py` | arbre, masses, inerties valides, CdM, temps de chute, couple dispo. Sans dépendance. | `H:\isaac_env_v5\python.exe IsaacPoc/tools/inspect_urdf.py IsaacPoc/robot/balancer.urdf` |
| `tools/drop_test.py` | charge le robot **dans Isaac** et vérifie : masses PhysX, hauteur au sol, chute libre vs théorie, sens du couple, **absence de patinage**. | `H:\isaac_env_v5\python.exe IsaacPoc/tools/drop_test.py` (ajouter `--gui` pour regarder) |
| `tools/convert_urdf.py` | génère `robot/usd/balancer.usd` à ouvrir dans Isaac Sim (*File > Open*, puis *Show by type > Physics > Colliders* pour voir les sphères). | `H:\isaac_env_v5\python.exe IsaacPoc/tools/convert_urdf.py` |
| Extension VS Code **URDF Visualizer** | aperçu 3D direct dans l'éditeur, rechargé à chaque sauvegarde. | via le marketplace VS Code |
| Visionneuse web **urdf-loaders** (gkjohnson.github.io/urdf-loaders) | glisser-déposer l'URDF pour le voir et bouger les articulations. | navigateur |

Résultat de référence (`drop_test.py`) : masse 1,300 kg, essieu à 0,050 m,
τ de chute mesuré ≈ 88 ms pour ≈ 83 ms théorique (roues libres), couple +0,1 N·m ⇒ +x
sans patinage (0,93 m/s par les roues, 0,86 m/s réels).

## Entraîner et évaluer

| Fichier | Rôle |
|---|---|
| `balance/env_cfg.py` | **tous les boutons** : fréquences, couple, sol, plages de départ, récompense |
| `balance/env.py` | observations, récompense, chute, remise à zéro (une méthode chacune) |
| `balance/agent_cfg.py` | réglages PPO de `rsl_rl` (bruit d'exploration, normalisation, gamma…) |
| `train.py` | entraîne ; un dossier par essai dans `logs/rsl_rl/isaacpoc_balance/`, réglages copiés dans `params/` |
| `play.py` | évalue un modèle (critère chiffré) ou le montre avec `--gui` ; relit les `--set` de l'essai |
| `tools/lqr_test.py` | **contrôleur classique dans le même environnement** : si lui échoue, l'env est cassé |
| `viz.py` | **visualise sans le rendu d'Isaac** : vidéo MP4 + courbes dans `logs/viz/` (politique ou `--lqr`) |

```
H:\isaac_env_v5\python.exe IsaacPoc/tools/lqr_test.py                    # l'env est-il sain ?
H:\isaac_env_v5\python.exe IsaacPoc/train.py --run_name mon_essai
H:\isaac_env_v5\python.exe IsaacPoc/train.py --run_name bruit --set agent.policy.init_noise_std=1.0
H:\isaac_env_v5\python.exe -m tensorboard.main --logdir IsaacPoc/logs/rsl_rl
H:\isaac_env_v5\python.exe IsaacPoc/play.py                               # dernier essai, dernier modèle
H:\isaac_env_v5\python.exe IsaacPoc/play.py --run <dossier> --checkpoint model_250.pt --gui
H:\isaac_env_v5\python.exe IsaacPoc/viz.py --run <dossier> --checkpoint model_250.pt   # → logs/viz/*.mp4
H:\isaac_env_v5\python.exe IsaacPoc/viz.py --lqr
```

`--set` accepte n'importe quel réglage : `decimation=4`, `rew_still=2.0`,
`agent.algorithm.gamma=0.99`, `"agent.algorithm.schedule='adaptive'"`…

**Le contrat** : observations `[tangage, vitesse de tangage, vitesse d'avance, vitesse de lacet]`
(mesurables sur un vrai robot : accéléro, gyro, encodeurs) ; actions `[avance, virage]` ;
politique à 50 Hz ; récompense = vivant + vertical + immobile + sans rotation (bornés)
− lacet² − couple², le tout × dt.

**Critère de réussite** (`play.py`) : 1024 robots, 20 s, départ aléatoire (tangage ±14°,
vitesse ±1 m/s, lacet ±3 rad/s), politique sans bruit → ≥ 95 % debout ; après 1 s : tangage
moyen < 2°, vitesse moyenne < 0,1 m/s, rotation < 0,2 rad/s ; dérive max < 1 m.

## Résultats

| Contrôleur | Debout | Vitesse moy. | Rotation moy. | Dérive médiane / max |
|---|---|---|---|---|
| LQR discret 50 Hz (`tools/lqr_test.py`) | 100 % | 0,001 m/s | 0,000 rad/s | — / 0,64 m |
| PPO, réglages par défaut, `model_250` (run `F_50hz`) | 95,8 % | 0,013 m/s | 0,034 rad/s | 0,53 / 1,32 m (11 % > 1 m) |
| PPO, même run, `model_299` | 90,3 % | 0,029 m/s | 0,023 rad/s | 0,66 / 1,79 m |

Ce que montre `viz.py` (`logs/viz/*.png`) : lancé à 1 m/s, **le LQR se penche en arrière
jusqu'à −12° et s'arrête en ~1 s** ; la politique PPO ne se penche qu'à ~−5° et met ~3 s, d'où
la dérive. Suspect : le bonus « vertical » (σ = 0,2 rad ≈ 11°) pénalise justement l'inclinaison
qui sert à freiner. Il lui reste aussi un lacet résiduel constant de ~0,04 rad/s.

Le robot appris **tient debout et quasi immobile**, mais pas encore aussi bien que le LQR, et
il se dégrade en fin d'entraînement : le bruit d'exploration (`Policy/mean_noise_std`) s'effondre
à 0,01 dès l'itération 150, la politique n'explore plus. C'est le prochain chantier (voir plus bas).

## Les leçons (dans l'ordre où on les a payées)

1. **Le sol patinait.** Couple 1 N·m par roue, frottement par défaut 0,5 → la roue patine dès
   0,16 N·m. Ni PPO ni un LQR ne pouvaient tenir le robot sur place ; les politiques apprenaient
   à rouler ou pirouetter. Trouvé en faisant tourner **un LQR dans l'env** : à faire en premier.
2. **Récompense × dt.** Sans ce facteur, à 200 Hz la valeur du critique montait vers ~900, sa
   perte (~600) écrasait celle de l'acteur (~0,005), et `rsl_rl` coupe la norme du gradient des
   deux réseaux **ensemble** (`max_grad_norm`) : l'acteur n'apprenait que « ne pas tomber ».
3. **Termes bornés.** Des pénalités quadratiques non bornées dépassaient le bonus « vivant » →
   récompense par pas négative, politique figée. Mais un terme borné est **plat** loin de 0 :
   ajouter une petite pénalité quadratique là où il faut un rappel de loin (lacet).
4. **Montrer les situations à corriger.** Départs avec vitesse et rotation aléatoires, sinon la
   politique ne voit jamais « je roule, il faut freiner » ou « je tourne, il faut arrêter ».
5. **Actions avance/virage** plutôt qu'une par roue : le bruit indépendant sur chaque roue fait
   tourner le robot en permanence.
6. **50 Hz plutôt que 200 Hz.** À 200 Hz un pas ne change presque rien ; vitesse moyenne apprise
   0,19 → 0,05 → 0,013 m/s à 200 / 100 / 50 Hz.
7. **Pas d'apprentissage fixe** (3e-4) : en `adaptive`, la politique s'effondrait quand le bruit
   devenait très faible.
8. **Évaluer avec un critère qui couvre ce qu'on veut**, et sans bruit : « 100 % debout » cachait
   un robot qui reculait à 2 m/s en tournant en rond.
9. `root_lin_vel_b` d'Isaac Lab = vitesse du **centre de masse**, pas de l'essieu
   (`root_link_lin_vel_b`) : 12 cm d'écart, énorme quand le corps bascule.

**Quoi regarder dans TensorBoard :**
- `Train/mean_episode_length` : monte au plafond (1000 pas = 20 s à 50 Hz) quand le robot ne tombe plus.
- `Episode_Termination/fell` : chutes par itération, doit tomber vers 0.
- `Episode_Reward/*` : un terme par courbe, en « par seconde » (le maximum = le poids du terme).
- `Policy/mean_noise_std` : le bruit d'exploration ; s'il tombe vers 0,01, la politique n'explore plus.
- `Loss/value_function` vs `Loss/surrogate` : si la première est des milliers de fois plus grande,
  revoir l'échelle des récompenses (leçon 2).

**Expériences pour sentir `rsl_rl`** (une à la fois, avec `--run_name` pour comparer) :
1. Garder le bruit vivant : `--set agent.algorithm.entropy_coef=0.03` ou
   `"agent.policy.noise_std_type='log'"` → la dégradation de fin disparaît-elle ?
2. `--set agent.policy.init_noise_std=1.0` → reproduit en partie l'ancien échec.
3. `--set agent.policy.actor_obs_normalization=False agent.policy.critic_obs_normalization=False`.
4. `--set decimation=2 agent.algorithm.gamma=0.995 agent.num_steps_per_env=48` → retour à 200 Hz.
5. `--set rew_yaw_quad=0.0` → la pirouette revient-elle ?
6. `--set FRICTION=…` ne marche pas (constante de module) : changer `FRICTION` dans
   `env_cfg.py` à 0,5 et relancer `tools/lqr_test.py` pour voir le patinage casser même le LQR.

## À noter

- **La fenêtre d'Isaac Sim (`--gui`) plante sur cette machine** (segfault dans `rtx.scenedb.plugin.dll`
  au premier rendu, même sur une scène vide ; pilote 610.88). Tout ce qui tourne sans fenêtre
  marche. En attendant, `viz.py` produit une vidéo sans le rendu RTX. Pistes : vider le cache de
  shaders de Kit, ou installer le pilote recommandé pour Isaac Sim 5.1.

- Isaac Sim bloque souvent à `app.close()` sous Windows : les scripts sortent avec `os._exit`.
- Deux entraînements en parallèle sur une RTX 3070 vont ~2,5× plus lentement au total qu'en série.
- Un entraînement de 300 itérations à 50 Hz prend ~8 min (4096 robots).
