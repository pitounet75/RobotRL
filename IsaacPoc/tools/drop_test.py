"""Test de chute : charge le robot dans Isaac, le lache sans controle, mesure.

Usage (depuis la racine du depot) :
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/drop_test.py            # sans fenetre
    H:\\isaac_env_v5\\python.exe IsaacPoc/tools/drop_test.py --gui      # pour regarder

Verifie sans RL que le modele physique se comporte comme prevu :
  1. Isaac charge l'URDF (noms d'articulations, masses vues par PhysX).
  2. Pose sur le sol : l'essieu doit etre a ~0.05 m (rayon de roue).
  3. Lache incline de 0.02 rad, couple nul : l'angle doit croitre
     a peu pres comme exp(t / tau), tau ~ 140 ms (cf. inspect_urdf.py).
  4. Couple positif sur les deux roues : le robot doit partir vers +x, sans patiner
     (vitesse deduite des roues = vitesse reelle).
"""

import argparse
import math
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true")
args = parser.parse_args()
app = AppLauncher(headless=not args.gui).app

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.actuators import ImplicitActuatorCfg  # noqa: E402
from isaaclab.assets import Articulation, ArticulationCfg  # noqa: E402
from isaaclab.utils.math import euler_xyz_from_quat  # noqa: E402

URDF = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot", "balancer.urdf")
DT = 1 / 200


def robot_cfg() -> ArticulationCfg:
    return ArticulationCfg(
        prim_path="/World/Robot",
        spawn=sim_utils.UrdfFileCfg(
            asset_path=URDF,
            fix_base=False,
            merge_fixed_joints=False,
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0),
                target_type="none",
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False),
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.05)),
        actuators={"wheels": ImplicitActuatorCfg(joint_names_expr=[".*_wheel_joint"],
                                                 effort_limit_sim=0.3, stiffness=0.0, damping=0.0)},
    )


def pitch_of(robot: Articulation) -> float:
    _, p, _ = euler_xyz_from_quat(robot.data.root_quat_w)
    p = p.item()
    return p - 2 * math.pi if p > math.pi else p


def place(robot: Articulation, pitch: float) -> None:
    st = robot.data.default_root_state.clone()
    st[:, 3:7] = torch.tensor([[math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0]], device=st.device)
    robot.write_root_state_to_sim(st)
    robot.write_joint_state_to_sim(robot.data.default_joint_pos, robot.data.default_joint_vel)
    robot.reset()


def main() -> int:
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=DT, device="cuda:0"))
    ground = sim_utils.GroundPlaneCfg(physics_material=sim_utils.RigidBodyMaterialCfg(
        static_friction=1.0, dynamic_friction=1.0, friction_combine_mode="max"))
    ground.func("/World/ground", ground)
    sim_utils.DomeLightCfg(intensity=2000.0).func("/World/light", sim_utils.DomeLightCfg(intensity=2000.0))
    robot = Articulation(robot_cfg())
    sim.reset()
    ok = True

    def step(n: int, torque: float = 0.0):
        for _ in range(n):
            robot.set_joint_effort_target(torch.full((1, robot.num_joints), torque, device=sim.device))
            robot.write_data_to_sim()
            sim.step(render=args.gui)
            robot.update(DT)

    # 1. chargement
    print("\n=== 1. Chargement")
    print(f"  articulations : {robot.joint_names}")
    print(f"  liens         : {robot.body_names}")
    masses = robot.root_physx_view.get_masses()[0].tolist()
    print(f"  masses PhysX  : {[round(m, 3) for m in masses]}  total={sum(masses):.3f} kg")
    if abs(sum(masses) - 1.3) > 0.01:
        print("  ECHEC : masse totale differente de l'URDF (1.3 kg)")
        ok = False

    # 2. pose au sol (robot tenu droit artificiellement : on le remet droit a chaque pas)
    print("\n=== 2. Hauteur de l'essieu au repos")
    for _ in range(100):
        place(robot, 0.0) if _ == 0 else None
        step(1)
    z = robot.data.root_pos_w[0, 2].item()
    print(f"  essieu a z={z:.4f} m (attendu ~0.050)")
    if abs(z - 0.05) > 0.005:
        print("  ECHEC : les roues ne reposent pas correctement sur le sol")
        ok = False

    # 3. chute libre
    print("\n=== 3. Chute sans controle depuis 0.02 rad")
    place(robot, 0.02)
    t_hist, p_hist = [], []
    for i in range(int(1.5 / DT)):
        step(1)
        p = pitch_of(robot)
        t_hist.append((i + 1) * DT)
        p_hist.append(p)
        if abs(p) > 1.2:
            break
    for t_mark in (0.1, 0.2, 0.3, 0.4, 0.5):
        idx = min(range(len(t_hist)), key=lambda k: abs(t_hist[k] - t_mark))
        print(f"  t={t_hist[idx]:.2f}s  pitch={math.degrees(p_hist[idx]):+7.2f}°")
    # tau estime entre 3° et 30° (zone ~lineaire, roues libres)
    try:
        i1 = next(k for k, p in enumerate(p_hist) if abs(p) > math.radians(3))
        i2 = next(k for k, p in enumerate(p_hist) if abs(p) > math.radians(30))
        tau = (t_hist[i2] - t_hist[i1]) / math.log(abs(p_hist[i2] / p_hist[i1]))
        print(f"  tau mesure ≈ {tau * 1000:.0f} ms (theorie roues libres ~83 ms, cf. inspect_urdf.py ;"
              " un peu plus lent car au-dela de 10° la chute n'est plus lineaire)")
        if not 0.05 < tau < 0.25:
            print("  ECHEC : vitesse de chute incoherente")
            ok = False
    except StopIteration:
        print("  ECHEC : le robot n'est pas tombe")
        ok = False

    # 4. sens du couple
    print("\n=== 4. Couple +0.1 N.m sur les deux roues pendant 0.1 s (sens et patinage)")
    place(robot, 0.0)
    x0 = robot.data.root_pos_w[0, 0].item()
    step(int(0.1 / DT), torque=0.1)  # court : mesurer avant que le robot ne bascule
    dx = robot.data.root_pos_w[0, 0].item() - x0
    wv = robot.data.joint_vel[0].tolist()
    print(f"  deplacement x = {dx:+.3f} m, vitesses roues = {[round(w, 1) for w in wv]} rad/s, pitch = {math.degrees(pitch_of(robot)):+.1f}°")
    if dx <= 0:
        print("  ECHEC : couple positif ne fait pas avancer vers +x")
        ok = False
    # Sans patinage, la vitesse au sol = r * (w_roue + w_tangage) = vitesse reelle du robot.
    v_wheels = 0.05 * (sum(wv) / 2 + robot.data.root_ang_vel_b[0, 1].item())
    # root_link = repere de base_link = l'essieu. (root_lin_vel_b serait le centre de masse,
    # 12 cm plus haut : quand le corps bascule, il recule par rapport a l'essieu.)
    v_true = robot.data.root_link_lin_vel_b[0, 0].item()
    print(f"  vitesse par les roues = {v_wheels:+.3f} m/s, vitesse reelle = {v_true:+.3f} m/s")
    if abs(v_wheels - v_true) > 0.05 + 0.1 * abs(v_true):
        print("  ECHEC : les roues PATINENT (couple trop fort pour le frottement)")
        ok = False

    print("\nRESULTAT :", "OK" if ok else "ECHEC", flush=True)
    if args.gui:
        while app.is_running():
            sim.step()
    return 0 if ok else 1


if __name__ == "__main__":
    code = main()
    # app.close() bloque souvent sous Windows : on sort directement.
    os._exit(code)
