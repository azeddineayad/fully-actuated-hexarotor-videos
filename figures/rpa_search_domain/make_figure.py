"""Conceptual set diagram: feasible trajectories, RPA search domain, optimum vs. RPA result.

Produces a journal-ready vector figure (PDF, EPS, SVG) and a 600 dpi PNG, sized for a
single column (3.5 in wide) with 8 pt Times-style (STIX) text, so that it can be inserted
with \\includegraphics[width=\\columnwidth]{rpa_search_domain.pdf} without rescaling the text.

Run:  python3 make_figure.py
"""
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
import numpy as np
from matplotlib.patches import FancyBboxPatch, Polygon
from scipy.interpolate import splev, splprep

OUT = Path(__file__).resolve().parent

# ----------------------------------------------------------------------------- style
mpl.rcParams.update({
    "font.family": "serif",
    "font.serif": ["STIXGeneral", "Times New Roman", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "font.size": 8,
    "pdf.fonttype": 42,  # embed TrueType fonts (required by most publishers)
    "ps.fonttype": 42,
    "svg.fonttype": "none",
    "savefig.dpi": 600,
})

# Colour-blind-safe palette; regions are also told apart by line style (solid / dashed),
# so the figure stays readable when printed in grey scale.
FEAS_FILL, FEAS_EDGE, FEAS_TEXT = "#5B8FC9", "#1F4E8C", "#173F73"
RPA_FILL, RPA_EDGE, RPA_TEXT = "#E0785F", "#B23A22", "#8E2A16"
UNIV_FILL, UNIV_EDGE, UNIV_TEXT = "#F3F3F1", "#8A8A8A", "#4D4D4D"
ALPHA = 0.38            # strength of the region tints (pre-blended: no transparency in the files)
RPA_BEST = "#1B7837"   # best trajectory found by RPA
OPTIMUM = "#D7191C"    # optimal trajectory


def tint(base, color, a=None):
    """Opaque colour equal to `color` laid over `base` with opacity `a`."""
    a = ALPHA if a is None else a
    b, c = np.array(mpl.colors.to_rgb(base)), np.array(mpl.colors.to_rgb(color))
    return tuple((1 - a) * b + a * c)


FEAS_ONLY = tint(UNIV_FILL, FEAS_FILL)
RPA_ONLY = tint(UNIV_FILL, RPA_FILL)
BOTH = tint(FEAS_ONLY, RPA_FILL)


# ----------------------------------------------------------------------------- geometry
def to_xy(px):
    """Sketch coordinates (pixels, y down) -> figure coordinates (y up)."""
    p = np.asarray(px, float)
    return np.column_stack((p[:, 0] / 100.0 - 0.9, (1400.0 - p[:, 1]) / 100.0))


def smooth_closed(px, n=600, s=0.0):
    """Smooth periodic cubic spline through the control points."""
    xy = to_xy(px)
    xy = np.vstack((xy, xy[:1]))
    tck, _ = splprep([xy[:, 0], xy[:, 1]], s=s, per=True)
    x, y = splev(np.linspace(0, 1, n), tck)
    return np.column_stack((x, y))


FEASIBLE = smooth_closed([
    (330, 130), (520, 100), (800, 95), (1000, 108), (1130, 165), (1230, 275),
    (1310, 425), (1370, 595), (1420, 785), (1448, 965), (1438, 1135), (1385, 1255),
    (1295, 1315), (1205, 1308), (1145, 1240), (1132, 1135), (1150, 1035), (1155, 930),
    (1120, 825), (1050, 762), (960, 748), (865, 775), (785, 845), (705, 945),
    (620, 1040), (530, 1095), (430, 1105), (320, 1058), (232, 958), (188, 800),
    (188, 600), (212, 405), (262, 228),
])

RPA_DOMAIN = smooth_closed([
    (1000, 462), (1150, 482), (1265, 535), (1335, 615), (1370, 720), (1378, 845),
    (1350, 960), (1285, 1040), (1200, 1074), (1100, 1090), (980, 1115), (850, 1162),
    (700, 1230), (560, 1283), (420, 1300), (305, 1265), (248, 1172), (262, 1060),
    (332, 960), (432, 840), (552, 710), (682, 590), (822, 502),
])

P_RPA = to_xy([(1212, 1030)])[0]   # best trajectory obtained by RPA
P_OPT = to_xy([(1262, 1250)])[0]   # best (optimal) trajectory

UNIV = (0.0, 0.0, 19.6, 13.85)     # x0, y0, width, height of the trajectory space


# ----------------------------------------------------------------------------- drawing
def halo(lw=2.2, color="white"):
    return [pe.withStroke(linewidth=lw, foreground=color)]


def main():
    x0, y0, w, h = UNIV
    fig_w = 3.5
    fig = plt.figure(figsize=(fig_w, fig_w * h / w))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(x0 - 0.06, x0 + w + 0.06)
    ax.set_ylim(y0 - 0.06, y0 + h + 0.06)
    ax.set_aspect("equal")
    ax.axis("off")

    # Space of all trajectories
    ax.add_patch(FancyBboxPatch((x0, y0), w, h, boxstyle="round,pad=0,rounding_size=0.6",
                                fc=UNIV_FILL, ec=UNIV_EDGE, lw=0.6, zorder=0))

    # Feasible set (solid outline) and RPA search domain (dashed outline)
    # (opaque pre-blended fills + clipping instead of alpha, so that EPS renders identically)
    ax.add_patch(Polygon(FEASIBLE, closed=True, fc=FEAS_ONLY, ec="none", zorder=1))
    rpa = ax.add_patch(Polygon(RPA_DOMAIN, closed=True, fc=RPA_ONLY, ec="none", zorder=1.5))
    both = ax.add_patch(Polygon(FEASIBLE, closed=True, fc=BOTH, ec="none", zorder=2))
    both.set_clip_path(rpa)
    ax.add_patch(Polygon(FEASIBLE, closed=True, fill=False, ec=FEAS_EDGE, lw=0.9, zorder=3))
    ax.add_patch(Polygon(RPA_DOMAIN, closed=True, fill=False, ec=RPA_EDGE, lw=0.9,
                         ls=(0, (4.0, 1.8)), zorder=3))

    # Region labels
    ax.text(5.55, 11.25, "Feasible trajectories", color=FEAS_TEXT, fontsize=9,
            ha="center", va="center", zorder=5)
    ax.text(7.95, 7.05, "RPA search domain", color=RPA_TEXT, fontsize=9,
            ha="center", va="center", zorder=5)
    ax.text(x0 + w - 0.45, y0 + h - 0.45, "Space of all trajectories", color=UNIV_TEXT,
            fontsize=8, style="italic", ha="right", va="top", zorder=5)

    # Points
    ax.plot(*P_RPA, "o", ms=5.2, mfc=RPA_BEST, mec="white", mew=0.7, zorder=6)
    ax.plot(*P_OPT, marker="*", ms=9.0, mfc=OPTIMUM, mec="white", mew=0.6, zorder=6)

    arrow = dict(arrowstyle="-", color="#333333", lw=0.55, shrinkA=1.0, shrinkB=3.5)
    ax.annotate("Best trajectory\nfound by RPA", xy=P_RPA, xytext=(14.35, P_RPA[1]),
                ha="left", va="center", linespacing=1.05, color="#1A1A1A",
                arrowprops=arrow, zorder=7)
    ax.annotate("Optimal trajectory", xy=P_OPT, xytext=(14.35, P_OPT[1]),
                ha="left", va="center", color="#1A1A1A",
                arrowprops=dict(arrow, shrinkB=5.0), zorder=7)

    stem = OUT / "rpa_search_domain"
    for ext in ("pdf", "eps", "svg", "png"):
        fig.savefig(f"{stem}.{ext}", bbox_inches="tight", pad_inches=0.01,
                    transparent=False, facecolor="white")
    plt.close(fig)
    print("written:", ", ".join(f"{stem.name}.{e}" for e in ("pdf", "eps", "svg", "png")))


if __name__ == "__main__":
    main()
