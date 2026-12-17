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

## À noter

- Isaac Sim bloque souvent à `app.close()` sous Windows : les scripts sortent avec `os._exit`.
- `τ ≈ 83 ms` ⇒ contrôler à **≥ 120 Hz** (≈ 10 pas par τ). L'ancien essai tournait à 120 Hz pile.
- Couple max 1 N·m par roue ≈ 30 m/s² d'accélération possible : largement assez,
  et c'est un bouton à garder en tête pour le bruit d'exploration de PPO.
