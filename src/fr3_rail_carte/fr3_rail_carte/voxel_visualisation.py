"""
voxel_visualisation.py
======================
Visualisation 3D de la carte de capacité du FR3.

Produit 3 figures :
  1. Accessibilité 3D (% orientations IK réussies par voxel)
  2. Manipulabilité 3D (qualité du mouvement)
  3. Workspace utile (voxels avec accessibilité > seuil)

Usage :
    ros2 run fr3_rail_carte voxel_visualisation
"""

import pickle
import numpy as np
import matplotlib.pyplot as plt
import os

from ament_index_python.packages import get_package_share_directory

Z_VALUES = [0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30]
ACC_THRESH = 20.0   # seuil accessibilité pour le workspace utile (%)


def _load_map():
    try:
        results_dir = os.path.join(
            get_package_share_directory('fr3_rail_carte'), 'results')
    except Exception:
        results_dir = os.path.join(os.path.dirname(__file__), '..', '..', 'results')

    all_data = []
    for z in Z_VALUES:
        path = os.path.join(results_dir, f"voxels_Z_{z:.2f}.pkl")
        with open(path, "rb") as f:
            data = pickle.load(f)
            all_data.extend(data)
        print(f"Strate Z={z:.2f} : {len(data)} voxels")
    print(f"Total : {len(all_data)} voxels\n")
    return all_data


def main():
    all_data = _load_map()

    X     = np.array([v["voxel"][0]    for v in all_data])
    Y     = np.array([v["voxel"][1]    for v in all_data])
    Z     = np.array([v["voxel"][2]    for v in all_data])
    Acc   = np.array([v["acc"]         for v in all_data])
    Manip = np.array([v["manip_avg"]   for v in all_data])

    mask_y = (Y >= -1.0) & (Y <= 1.0)
    X, Y, Z, Acc, Manip = X[mask_y], Y[mask_y], Z[mask_y], Acc[mask_y], Manip[mask_y]

    # Figure 1 — Accessibilité
    fig = plt.figure(figsize=(8, 7))
    ax  = fig.add_subplot(111, projection='3d')
    sc  = ax.scatter(X, Y, Z, c=Acc, cmap='viridis', s=8)
    fig.colorbar(sc, ax=ax, label='Accessibilité (%)', shrink=0.6)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)'); ax.set_zlabel('Z (m)')
    ax.set_title('Accessibilité 3D — frame fr3_link0', fontweight='bold')

    # Figure 2 — Manipulabilité
    fig = plt.figure(figsize=(8, 7))
    ax  = fig.add_subplot(111, projection='3d')
    sc  = ax.scatter(X, Y, Z, c=Manip, cmap='plasma', s=8)
    fig.colorbar(sc, ax=ax, label='Manipulabilité moyenne', shrink=0.6)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)'); ax.set_zlabel('Z (m)')
    ax.set_title('Manipulabilité 3D — frame fr3_link0', fontweight='bold')

    # Figure 3 — Workspace utile
    mask_ws = Acc > ACC_THRESH
    fig = plt.figure(figsize=(8, 7))
    ax  = fig.add_subplot(111, projection='3d')
    ax.scatter(X[mask_ws], Y[mask_ws], Z[mask_ws], s=6, color='steelblue', alpha=0.6)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)'); ax.set_zlabel('Z (m)')
    ax.set_title(f'Workspace utile (accessibilité ≥ {ACC_THRESH:.0f} %)', fontweight='bold')

    plt.show()


if __name__ == "__main__":
    main()
