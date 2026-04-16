"""
optimal_rail_finder.py
======================
Détermine la position rail optimale pour atteindre une cible donnée
en maximisant la manipulabilité du FR3.

Usage :
    ros2 run fr3_rail_carte optimal_rail_finder
    → modifier TARGET_WORLD en bas du fichier

Visualisation (3 figures) :
  1. Manipulabilité + accessibilité vs position rail (courbes)
  2. Schéma vue de dessus : rail + robot + cible
  3. Schéma 3D : cible + espace de travail coloré par manipulabilité
"""

import pickle
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from mpl_toolkits.mplot3d import Axes3D   # noqa: F401
import os

from ament_index_python.packages import get_package_share_directory

# ── Chargement de la carte ────────────────────────────────────────────────────
Z_VALUES = [0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30]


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
            all_data.extend(pickle.load(f))
    print(f"Carte chargée : {len(all_data)} voxels")
    return (
        np.array([v["voxel"]     for v in all_data]),
        np.array([v["manip_avg"] for v in all_data]),
        np.array([v["acc"]       for v in all_data]),
    )


# ── Géométrie URDF ────────────────────────────────────────────────────────────
Y_OFFSET_BASE = -0.85   # position y de fr3_link0 quand rail_pos = 0
Z_OFFSET      =  1.04   # hauteur de fr3_link0 dans world

RAIL_MIN  = 0.0
RAIL_MAX  = 1.7
RAIL_STEP = 0.05


def world_to_robot(target_world, rail_pos):
    x_w, y_w, z_w = target_world
    return np.array([x_w,
                     y_w - (Y_OFFSET_BASE + rail_pos),
                     z_w - Z_OFFSET])


def query_map(voxel_positions, manip_values, acc_values, target_robot):
    dists = np.linalg.norm(voxel_positions - target_robot, axis=1)
    idx   = np.argmin(dists)
    return manip_values[idx], acc_values[idx], dists[idx]


def find_optimal_rail(target_world, voxel_positions, manip_values, acc_values):
    candidates = np.arange(RAIL_MIN, RAIL_MAX + RAIL_STEP, RAIL_STEP)
    results = []
    for rp in candidates:
        tr = world_to_robot(target_world, rp)
        m, a, d = query_map(voxel_positions, manip_values, acc_values, tr)
        results.append({"rail_pos": rp, "manip": m, "acc": a,
                        "dist": d, "target_robot": tr})

    results.sort(key=lambda r: r["manip"], reverse=True)
    best = results[0]

    print(f"\nCible (world)  : {target_world}")
    print(f"Rail optimal   : {best['rail_pos']:.2f} m  "
          f"(manip={best['manip']:.4f}, acc={best['acc']:.1f}%)")
    print(f"\nCommande :")
    print(f"  ros2 launch fr3_rail_bringup cic_simulation.launch.py")
    print(f"  # puis positionner rail à {best['rail_pos']:.2f} m")

    return best, results


# ── Figure 1 : courbes manipulabilité + accessibilité ────────────────────────
def plot_curves(results, target_world, best_rail):
    sorted_r = sorted(results, key=lambda r: r["rail_pos"])
    rail_pos = [r["rail_pos"] for r in sorted_r]
    manip    = [r["manip"]    for r in sorted_r]
    acc      = [r["acc"]      for r in sorted_r]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    fig.suptitle(
        f"Sélection position rail — cible world "
        f"({target_world[0]:.2f}, {target_world[1]:.2f}, {target_world[2]:.2f}) m",
        fontsize=13, fontweight='bold')

    ax1.plot(rail_pos, manip, color='royalblue', linewidth=2, marker='o', markersize=3)
    ax1.axvline(best_rail, color='crimson', linewidth=2, linestyle='--',
                label=f'Optimal : {best_rail:.2f} m')
    ax1.fill_between(rail_pos, manip, alpha=0.15, color='royalblue')
    ax1.set_ylabel('Manipulabilité', fontsize=11)
    ax1.legend(fontsize=10)
    ax1.grid(True, alpha=0.4)

    ax2.plot(rail_pos, acc, color='seagreen', linewidth=2, marker='o', markersize=3)
    ax2.axvline(best_rail, color='crimson', linewidth=2, linestyle='--')
    ax2.fill_between(rail_pos, acc, alpha=0.15, color='seagreen')
    ax2.set_ylabel('Accessibilité (%)', fontsize=11)
    ax2.set_xlabel('Position rail (m)', fontsize=11)
    ax2.set_ylim(0, 105)
    ax2.grid(True, alpha=0.4)

    plt.tight_layout()


# ── Figure 2 : vue de dessus (schéma scène) ───────────────────────────────────
def plot_top_view(results, target_world, best_rail):
    sorted_r = sorted(results, key=lambda r: r["rail_pos"])
    rail_pos = np.array([r["rail_pos"] for r in sorted_r])
    manip    = np.array([r["manip"]    for r in sorted_r])
    # Normaliser la manipulabilité pour la couleur
    m_norm = (manip - manip.min()) / (manip.max() - manip.min() + 1e-9)

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.set_title('Vue de dessus — sélection position rail (PercuCob)', fontsize=12, fontweight='bold')

    # Table (rectangle gris)
    table = plt.Rectangle((-0.2, -0.85), 0.4, 1.7, color='#d0c8b0', zorder=1, label='Table')
    ax.add_patch(table)

    # Rail (ligne bleue)
    ax.plot([0, 0], [0, 1.7], color='steelblue', linewidth=6, zorder=2, label='Rail', solid_capstyle='round')

    # Positions candidates — couleur = manipulabilité
    sc = ax.scatter([0] * len(rail_pos), rail_pos,
                    c=m_norm, cmap='RdYlGn', s=80, zorder=3,
                    vmin=0, vmax=1, edgecolors='gray', linewidths=0.5)
    plt.colorbar(sc, ax=ax, label='Manipulabilité (normalisée)', shrink=0.7)

    # Position optimale
    ax.scatter([0], [best_rail], color='crimson', s=200, zorder=5,
               marker='*', label=f'Optimal : y = {best_rail:.2f} m')
    ax.annotate(f'Rail = {best_rail:.2f} m',
                xy=(0, best_rail), xytext=(0.15, best_rail),
                fontsize=9, color='crimson',
                arrowprops=dict(arrowstyle='->', color='crimson', lw=1.5))

    # Cible (frame world, projection XY)
    tx, ty = target_world[0], target_world[1]
    ax.scatter([tx], [ty], color='darkorange', s=150, zorder=5,
               marker='X', label=f'Cible ({tx:.2f}, {ty:.2f})')
    ax.annotate(f'Cible\n({tx:.2f}, {ty:.2f})',
                xy=(tx, ty), xytext=(tx + 0.1, ty + 0.08),
                fontsize=8, color='darkorange')

    # Base robot à la position optimale
    base_y = Y_OFFSET_BASE + best_rail
    ax.scatter([0], [base_y], color='steelblue', s=120, zorder=4,
               marker='s', label=f'Base robot (y = {base_y:.2f} m)')

    ax.set_xlabel('X world (m)', fontsize=11)
    ax.set_ylabel('Y world (m)', fontsize=11)
    ax.set_xlim(-0.5, 0.7)
    ax.set_ylim(-1.1, 1.9)
    ax.set_aspect('equal')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()


# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    TARGET_WORLD = (0.0, 0.40, 1.25)   # cible en frame world (x, y, z)

    voxel_positions, manip_values, acc_values = _load_map()
    best, results = find_optimal_rail(
        TARGET_WORLD, voxel_positions, manip_values, acc_values)

    plot_curves(results, TARGET_WORLD, best["rail_pos"])
    plot_top_view(results, TARGET_WORLD, best["rail_pos"])
    plt.show()


if __name__ == "__main__":
    main()
