"""
capacity_map_creator.py
=======================
Calcule la carte de capacité du FR3 (accessibilité + manipulabilité)
pour chaque voxel de l'espace de travail en frame fr3_link0.

Résultats sauvegardés dans results/voxels_Z_<z>.pkl
Lancer avec : ros2 run fr3_rail_carte capacity_map_creator
"""

import numpy as np
import os
import pickle

from roboticstoolbox import DHRobot, RevoluteDH
from spatialmath import SE3


# ── Modèle cinématique FR3 ────────────────────────────────────────────────────
a     = [0, 0, 0, 0.0825, -0.0825, 0, 0.088]
alpha = [0, -np.pi/2, np.pi/2, np.pi/2, -np.pi/2, np.pi/2, np.pi/2]
d     = [0.333, 0, 0.316, 0, 0.384, 0, 0]

links = [RevoluteDH(d=d[i], a=a[i], alpha=alpha[i]) for i in range(7)]
panda = DHRobot(links, name="FR3")

tool_length = 0.20   # longueur sonde (m)
panda.tool  = SE3(0, 0, tool_length)
reach_max   = panda.reach + tool_length

# ── Orientations (spirale Fibonacci) ─────────────────────────────────────────
gamma_angles = np.deg2rad([0, 90, 180, 270])
N_ORIENT     = 200


def fibonacci_sphere(n):
    points = []
    phi = (1 + np.sqrt(5)) / 2
    for i in range(n):
        z     = 1 - 2 * i / (n - 1)
        theta = 2 * np.pi * i / phi
        r     = np.sqrt(max(0.0, 1 - z**2))
        points.append(np.array([r * np.cos(theta), r * np.sin(theta), z]))
    return points


def rotation_from_z(direction):
    z   = direction / np.linalg.norm(direction)
    ref = np.array([1, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1, 0])
    y   = np.cross(z, ref); y /= np.linalg.norm(y)
    return np.column_stack((np.cross(y, z), y, z))


def euler_from_R(R):
    return (
        np.arctan2(-R[1, 2], R[2, 2]),
        np.arcsin(R[0, 2]),
        np.arctan2(-R[0, 1], R[0, 0]),
    )


directions  = fibonacci_sphere(N_ORIENT)
euler_angles = [euler_from_R(rotation_from_z(d)) for d in directions]
euler_angles.sort(key=lambda a: abs(a[0]) + abs(a[1]) + abs(a[2]))

# ── Grille de voxels ──────────────────────────────────────────────────────────
X_vals = np.arange(0, 0.4 + 0.1,  0.1)
Y_vals = np.arange(-1, 1 + 0.05, 0.05)
Z_vals = np.array([0.05, 0.15, 0.25])


def main():
    results_dir = os.path.join(os.path.dirname(__file__), '..', '..', 'results')
    os.makedirs(results_dir, exist_ok=True)

    for z in Z_vals:
        print(f"\n=== Z = {z:.2f} ===")
        voxels_data = []

        for x in X_vals:
            for y in Y_vals:
                voxel = np.array([x, y, z])

                if np.linalg.norm(voxel) > reach_max:
                    voxels_data.append({"voxel": voxel, "acc": 0.0, "manip_avg": 0.0})
                    continue

                reachable = 0
                manips    = []
                p_target  = SE3(*voxel)
                q_prev    = np.zeros(7)

                for ax, ay, az in euler_angles:
                    R_base = SE3.Rx(ax) * SE3.Ry(ay) * SE3.Rz(az)
                    for gamma in gamma_angles:
                        sol = panda.ikine_LM(
                            p_target * R_base * SE3.Rz(gamma),
                            q0=q_prev, mask=[1, 1, 1, 1, 1, 1])
                        if sol.success:
                            q_prev = sol.q
                            reachable += 1
                            s = np.linalg.svd(panda.jacob0(sol.q), compute_uv=False)
                            manips.append(np.prod(s))

                total = len(euler_angles) * len(gamma_angles)
                voxels_data.append({
                    "voxel":     voxel,
                    "acc":       100 * reachable / total if total > 0 else 0.0,
                    "manip_avg": np.mean(manips) if manips else 0.0,
                })

        filename = os.path.join(results_dir, f"voxels_Z_{z:.2f}.pkl")
        with open(filename, "wb") as f:
            pickle.dump(voxels_data, f)
        print(f"Sauvegardé → {filename}")


if __name__ == "__main__":
    main()
