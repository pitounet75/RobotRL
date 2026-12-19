"""Verifie un URDF de robot d'equilibrage deux roues, sans dependance externe.

Usage :
    python IsaacPoc/tools/inspect_urdf.py IsaacPoc/robot/balancer.urdf

Affiche l'arbre liens/articulations, la masse totale, le centre de masse
au-dessus de l'essieu, verifie les inerties, et donne quelques grandeurs
physiques utiles pour l'equilibre (temps de chute, couple de maintien).
Code de sortie 1 si une erreur bloquante est trouvee.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET

G = 9.81


def vec(text: str | None, default=(0.0, 0.0, 0.0)) -> tuple[float, ...]:
    return tuple(float(v) for v in text.split()) if text else default


def main(path: str) -> int:
    root = ET.parse(path).getroot()
    errors: list[str] = []
    warnings: list[str] = []

    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    roots = [n for n in links if n not in children]

    print(f"Robot : {root.get('name')}   ({len(links)} liens, {len(joints)} articulations)")
    if len(roots) != 1:
        errors.append(f"il faut exactement un lien racine, trouve : {roots}")
    base = roots[0] if roots else next(iter(links))

    # ---------- arbre ----------
    print("\nArbre :")
    print(f"  {base}")
    for j in joints:
        lim = j.find("limit")
        axis = vec(j.find("axis").get("xyz")) if j.find("axis") is not None else None
        org = vec(j.find("origin").get("xyz")) if j.find("origin") is not None else (0, 0, 0)
        info = f"type={j.get('type')} axe={axis} pos={org}"
        if lim is not None:
            info += f" couple_max={lim.get('effort')} N.m vit_max={lim.get('velocity')} rad/s"
        print(f"   └─ [{j.get('name')}] → {j.find('child').get('link')}   {info}")
        if j.get("type") in ("revolute", "continuous", "prismatic") and lim is None:
            warnings.append(f"{j.get('name')} : pas de <limit>, Isaac utilisera des valeurs par defaut")

    # ---------- masses et inerties ----------
    print("\nMasses et inerties :")
    total_m = 0.0
    com_sum = [0.0, 0.0, 0.0]
    joint_pos = {j.find("child").get("link"): vec(j.find("origin").get("xyz")) for j in joints}
    body_iyy_about_axle = 0.0
    for name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            errors.append(f"{name} : pas de <inertial> (PhysX donnera une masse par defaut)")
            continue
        m = float(inertial.find("mass").get("value"))
        o = vec(inertial.find("origin").get("xyz")) if inertial.find("origin") is not None else (0, 0, 0)
        I = inertial.find("inertia")
        ixx, iyy, izz = (float(I.get(k)) for k in ("ixx", "iyy", "izz"))
        p = [a + b for a, b in zip(joint_pos.get(name, (0, 0, 0)), o)]  # repere base (pas de rotation)
        total_m += m
        for k in range(3):
            com_sum[k] += m * p[k]
        print(f"  {name:12s} m={m:.3f} kg  CdM(base)=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})"
              f"  I=({ixx:.2e},{iyy:.2e},{izz:.2e})")
        if m <= 0 or min(ixx, iyy, izz) <= 0:
            errors.append(f"{name} : masse ou inertie <= 0")
        # inegalite triangulaire : sinon inertie physiquement impossible
        if ixx + iyy < izz or iyy + izz < ixx or ixx + izz < iyy:
            errors.append(f"{name} : inertie impossible (inegalite triangulaire violee)")
        if name == base:
            body_iyy_about_axle = iyy + m * (p[0] ** 2 + p[2] ** 2)

    com = [c / total_m for c in com_sum]

    # ---------- roues ----------
    wheel_r = None
    for name, link in links.items():
        if name == base:
            continue
        geo = link.find("collision/geometry")
        if geo is None:
            errors.append(f"{name} : pas de collision, la roue traversera le sol")
            continue
        shape = geo[0]
        r = shape.get("radius")
        print(f"  {name:12s} collision = {shape.tag}" + (f" r={r}" if r else ""))
        if shape.tag == "mesh":
            warnings.append(f"{name} : collision en maillage → enveloppe convexe a facettes")
        if r:
            wheel_r = float(r)

    # ---------- grandeurs utiles pour l'equilibre ----------
    print("\nGrandeurs pour l'equilibre :")
    print(f"  masse totale              : {total_m:.3f} kg")
    print(f"  CdM au-dessus de l'essieu : {com[2]:.4f} m   (decalage avant x={com[0]:+.4f}, lateral y={com[1]:+.4f})")
    if abs(com[1]) > 1e-4:
        warnings.append("CdM decale lateralement : le robot tirera d'un cote")
    if wheel_r:
        print(f"  rayon de roue             : {wheel_r:.3f} m   → CdM a {com[2] + wheel_r:.4f} m du sol")
    l = com[2]
    m_body = float(links[base].find("inertial/mass").get("value"))
    if l > 0 and body_iyy_about_axle > 0:
        # pendule inverse lineaire : theta'' = (m g l / J) theta → constante de temps
        tau_locked = math.sqrt(body_iyy_about_axle / (m_body * G * l))
        # Roues libres : le corps qui tombe repousse les roues en arriere, ce qui
        # accelere la chute. J_eff = J_axe - (m_b l)^2 / (M + sum(I_roue / r^2)).
        l_b = float(links[base].find("inertial/origin").get("xyz").split()[2])
        tau = tau_locked
        if wheel_r:
            iw = sum(float(links[n].find("inertial/inertia").get("iyy")) for n in links if n != base)
            j_eff = body_iyy_about_axle - (m_body * l_b) ** 2 / (total_m + iw / wheel_r**2)
            tau = math.sqrt(j_eff / (m_body * G * l_b))
        print(f"  constante de chute τ      : {tau * 1000:.0f} ms roues libres, {tau_locked * 1000:.0f} ms roues bloquees")
        print("                              (sans controle, l'angle est multiplie par e≈2.7 toutes les τ)")
        print(f"  → frequence de controle conseillee ≥ {10 / tau:.0f} Hz (≈10 pas par τ)")
        efforts = [float(j.find("limit").get("effort")) for j in joints if j.find("limit") is not None]
        if efforts:
            hold = m_body * G * l
            s = sum(efforts) / hold
            ang = "n'importe quel angle" if s >= 1 else f"{math.degrees(math.asin(s)):.0f}°"
            print(f"  couple total dispo        : {sum(efforts):.2f} N.m  vs gravite a 90° : {hold:.2f} N.m"
                  f"  → maintien statique jusqu'a {ang}")
            if wheel_r:
                print(f"  poussee max au sol        : {sum(efforts) / wheel_r:.1f} N  ≈ {sum(efforts) / wheel_r / total_m:.1f} m/s² d'acceleration")
                n_wheels = len(efforts)
                for mu in (0.5, 1.0):
                    slip = mu * total_m * G / n_wheels * wheel_r
                    print(f"  couple max avant patinage : {slip:.3f} N.m par roue avec frottement mu={mu}")
                if max(efforts) > total_m * G / len(efforts) * wheel_r:
                    warnings.append("couple max > limite de patinage meme avec mu=1 : les roues patineront")

    print()
    for w in warnings:
        print(f"ATTENTION : {w}")
    for e in errors:
        print(f"ERREUR    : {e}")
    if not warnings and not errors:
        print("OK : aucune anomalie detectee.")
    return 1 if errors else 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
