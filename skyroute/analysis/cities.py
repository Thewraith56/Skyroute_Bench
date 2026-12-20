"""City figures: 3D view of procedurally generated cities (optionally with paths), top-down plan view,
and the target vs realised statistics of every map."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from ..config import all_map_specs  # noqa: E402
from ..world.city import generate_city  # noqa: E402

DEFAULT_IDS = ["d0.2_h30_cv0.0_s0", "d0.4_h60_cv0.5_s0", "d0.6_h60_cv0.0_s0", "d0.6_h60_cv1.0_s0"]


def _box_faces(b):
    x0, y0, z0, x1, y1, z1 = b
    c = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    return [c[[0, 1, 2, 3]], c[[4, 5, 6, 7]], c[[0, 1, 5, 4]],
            c[[1, 2, 6, 5]], c[[2, 3, 7, 6]], c[[3, 0, 4, 7]]]


def draw_city(ax, city, ceiling: float, paths=None, title: str = "", building_alpha: float = 1.0):
    """Draw buildings coloured by height; `paths` is a list of (label, (k,3) array, colour)."""
    hs = city.boxes[:, 5] if len(city.boxes) else np.array([1.0])
    norm = plt.Normalize(vmin=0, vmax=max(150.0, float(hs.max())))
    cmap = plt.get_cmap("Greys")
    faces, colours = [], []
    for b in city.boxes:
        col = cmap(0.25 + 0.6 * norm(b[5]))
        col = (col[0], col[1], col[2], building_alpha)
        for f in _box_faces(b):
            faces.append(f)
            colours.append(col)
    if faces:
        pc = Poly3DCollection(faces, facecolors=colours, edgecolors=(0, 0, 0, 0.25), linewidths=0.2,
                              zorder=1)
        ax.add_collection3d(pc)
    if paths:
        ax.computed_zorder = False   # draw paths on top of the buildings
        for label, p, colour in paths:
            p = np.asarray(p)
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color=colour, lw=2.0, label=label, zorder=10)
            ax.scatter(p[[0, -1], 0], p[[0, -1], 1], p[[0, -1], 2], color=colour, s=18, zorder=11)
        ax.legend(loc="upper left", fontsize=7)
    s = city.size_xy
    ax.set_xlim(0, s)
    ax.set_ylim(0, s)
    ax.set_zlim(0, max(ceiling, float(hs.max())))
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_box_aspect((1, 1, 0.5))
    ax.view_init(elev=32, azim=-60)
    ax.set_title(title, fontsize=9)


def stats_line(city) -> str:
    st = city.stats
    return ("%-20s target d=%.2f h=%5.1f cv=%.2f | realised d=%.3f (lots %.3f) h=%6.2f cv=%.3f "
            "above_ceil=%.3f street=%.1f n=%d" % (
                city.map_id, city.density, city.mean_h, city.cv,
                st["realised_density"], st["frac_lots_built"], st["realised_mean_h"],
                st["realised_cv"], st["frac_above_ceiling"], st["mean_street_w"],
                int(st["n_buildings"])))


def print_all_stats(cfg):
    import pandas as pd
    rows = []
    for d, h, cv, s in all_map_specs(cfg):
        c = generate_city(d, h, cv, s, cfg)
        r = {"map_id": c.map_id, "density": d, "mean_h": h, "cv": cv, "seed": s}
        r.update(c.stats)
        rows.append(r)
    df = pd.DataFrame(rows)
    g = df.groupby(["density", "mean_h", "cv"]).agg(
        realised_density=("realised_density", "mean"),
        frac_lots_built=("frac_lots_built", "mean"),
        realised_mean_h=("realised_mean_h", "mean"),
        realised_cv=("realised_cv", "mean"),
        realised_cv_eff=("realised_cv_eff", "mean"),
        frac_above_ceiling=("frac_above_ceiling", "mean"),
        n_buildings=("n_buildings", "mean"),
        height_target_met=("height_target_met", "sum"),
    ).reset_index()
    pd.set_option("display.width", 200)
    print("Mean over %d seeds per city type (%d maps total):" % (cfg.sweep.seeds_per_type, len(df)))
    print(g.round(3).to_string(index=False))
    print("\nRealised CV range per target CV level:")
    r = df.groupby("cv").agg(cv_min=("realised_cv", "min"), cv_max=("realised_cv", "max"),
                             cv_eff_min=("realised_cv_eff", "min"),
                             cv_eff_max=("realised_cv_eff", "max"),
                             mean_err_max_pct=("realised_mean_h", lambda s: 0.0),
                             target_met=("height_target_met", "sum"), maps=("map_id", "size"))
    r["mean_err_max_pct"] = df.assign(e=(df.realised_mean_h / df.mean_h - 1).abs() * 100).groupby("cv").e.max()
    print(r.round(3).to_string())
    bad = df[~df.height_target_met]
    if len(bad):
        print("\nFLAGGED (no attempt met the tolerance; closest draw kept):")
        print(bad[["map_id", "n_buildings", "realised_mean_h", "realised_cv", "height_fit_err"]]
              .round(3).to_string(index=False))
    return df


def draw_plan(ax, city, paths=None, title: str = "", bounds=None):
    """Top-down view: building footprints shaded by height, paths on top."""
    from matplotlib.patches import Rectangle
    hs = city.boxes[:, 5] if len(city.boxes) else np.array([1.0])
    norm = plt.Normalize(vmin=0, vmax=max(150.0, float(hs.max())))
    cmap = plt.get_cmap("Greys")
    for b in city.boxes:
        ax.add_patch(Rectangle((b[0], b[1]), b[3] - b[0], b[4] - b[1],
                               facecolor=cmap(0.25 + 0.6 * norm(b[5])), edgecolor="white", lw=0.5))
        ax.text((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, "%.0f" % b[5], ha="center", va="center",
                fontsize=6, color="white", clip_on=True)
    if paths:
        for label, p, colour in paths:
            p = np.asarray(p)
            ax.plot(p[:, 0], p[:, 1], color=colour, lw=2, label=label, zorder=10)
            ax.plot(p[0, 0], p[0, 1], "o", color=colour, ms=6, zorder=11)
            ax.plot(p[-1, 0], p[-1, 1], "s", color=colour, ms=6, zorder=11)
    if bounds is None:
        bounds = (0, city.size_xy, 0, city.size_xy)
    ax.set_xlim(bounds[0], bounds[1])
    ax.set_ylim(bounds[2], bounds[3])
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title, fontsize=9)
