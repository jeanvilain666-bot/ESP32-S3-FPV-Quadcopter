"""
Engineering Blueprint PDF Generator for hardware/freecad/Drone.FCStd
Uses FreeCAD's OpenCASCADE TechDraw HLR (Hidden Line Removal) kernel to project
exact CAD geometry from Drone.FCStd into a multi-sheet vector A3 PDF with
complete millimeter measurements, tolerances, hole callouts, and BOM/GPIO tables.

Usage:
  freecadcmd hardware/freecad/generate_blueprints_pdf.py

Output:
  - hardware/freecad/Drone_Blueprints.pdf
"""

try:
    import FreeCAD as App
    import Part
    import TechDraw
except ImportError:
    import os
    import sys
    _freecad_bin = os.environ.get("FREECAD_BIN", "")
    if _freecad_bin and os.path.isdir(_freecad_bin) and _freecad_bin not in sys.path:
        sys.path.insert(0, _freecad_bin)
    import FreeCAD as App
    import Part
    import TechDraw

import math
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
FCSTD_PATH = os.path.join(SCRIPT_DIR, "Drone.FCStd")
OUT_PDF = os.path.join(SCRIPT_DIR, "Drone_Blueprints.pdf")
PREVIEW_DIR = os.path.join(SCRIPT_DIR, "_bp_previews")

# Blueprint theme colors (crisp dark-ink on clean engineering white paper)
INK = "#111827"
INK_SOFT = "#374151"
INK_HIDDEN = "#9CA3AF"
DIM_COL = "#0369A1"      # Engineering blueprint cobalt blue for dimensions
CENTER_COL = "#DC2626"   # Red centerlines / datum axes
FILL_CARBON = "#E5E7EB"
BORDER_COL = "#1F2937"
TITLE_BG = "#F8FAFC"


# ---------------------------------------------------------------------------
# FreeCAD HLR Projection Helpers
# ---------------------------------------------------------------------------

def rotate_shape_for_view(shape, view):
    """Rotate 3D shape so projecting along +Z produces intuitive upright 2D XY plot coords."""
    sh = shape.copy()
    if view == "top":
        return sh
    elif view == "side":
        # Look from -Y toward +Y: X_plot = X_3d, Y_plot = Z_3d
        sh.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), -90.0)
        return sh
    elif view == "front":
        # Look from +X toward -X: X_plot = Y_3d, Y_plot = Z_3d
        sh.rotate(App.Vector(0, 0, 0), App.Vector(0, 0, 1), -90.0)
        sh.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), -90.0)
        return sh
    elif view == "iso":
        sh.rotate(App.Vector(0, 0, 0), App.Vector(0, 0, 1), -42.0)
        sh.rotate(App.Vector(0, 0, 0), App.Vector(1, 0, 0), -58.0)
        return sh
    return sh


def _edges_to_segments(compound, deflection=0.08):
    segs = []
    if compound is None:
        return segs
    for edge in compound.Edges:
        try:
            pts = edge.discretize(Deflection=deflection)
            if len(pts) >= 2:
                xs = [p.x for p in pts]
                ys = [p.y for p in pts]
                segs.append((xs, ys))
        except Exception:
            pass
    return segs


def draw_hlr(ax, shapes, view="top", show_hidden=True, deflection=0.06,
             lw_hard=0.85, lw_smooth=0.45, lw_hidden=0.40,
             dx=0.0, dy=0.0, mirror_x=False):
    """Project FreeCAD shapes with TechDraw HLR and plot onto matplotlib Axes."""
    comp = Part.makeCompound(shapes) if isinstance(shapes, (list, tuple)) else shapes
    rot_sh = rotate_shape_for_view(comp, view)
    res = TechDraw.projectEx(rot_sh, App.Vector(0, 0, 1))
    # res indices: 0=VisHard, 1=VisSmooth, 2=VisSeam, 3=VisOutline, 5=HidHard
    if show_hidden:
        for xs, ys in _edges_to_segments(res[5], deflection):
            px = [(-x if mirror_x else x) + dx for x in xs]
            py = [y + dy for y in ys]
            ax.plot(px, py, color=INK_HIDDEN, lw=lw_hidden, ls=(0, (3, 2.5)), zorder=2)

    for idx, lw, col in ((1, lw_smooth, INK_SOFT), (2, lw_smooth, INK_SOFT),
                         (3, lw_hard, INK), (0, lw_hard, INK)):
        for xs, ys in _edges_to_segments(res[idx], deflection):
            px = [(-x if mirror_x else x) + dx for x in xs]
            py = [y + dy for y in ys]
            ax.plot(px, py, color=col, lw=lw, solid_capstyle="round", zorder=4 if idx == 0 else 3)


# ---------------------------------------------------------------------------
# Engineering Dimension & Annotation Primitives
# ---------------------------------------------------------------------------

def dim_h(ax, x1, x2, y_ref1, y_ref2, y_dim, text=None, fontsize=7.0, text_dy=1.6, ext_over=1.8):
    """Horizontal linear dimension with extension lines, arrows, and centered label."""
    if x2 < x1:
        x1, x2 = x2, x1
        y_ref1, y_ref2 = y_ref2, y_ref1
    val = abs(x2 - x1)
    lbl = text if text is not None else f"{val:.2f}"
    for x, y_ref in ((x1, y_ref1), (x2, y_ref2)):
        sgn = 1.0 if y_dim >= y_ref else -1.0
        ax.plot([x, x], [y_ref + sgn * 0.8, y_dim + sgn * ext_over], color=DIM_COL, lw=0.55, zorder=6)
    ax.annotate("", xy=(x2, y_dim), xytext=(x1, y_dim),
                arrowprops=dict(arrowstyle="<->", color=DIM_COL, lw=0.75, shrinkA=0, shrinkB=0, mutation_scale=8),
                zorder=7)
    va = "bottom" if text_dy >= 0 else "top"
    ax.text(0.5 * (x1 + x2), y_dim + text_dy, lbl, color=DIM_COL, fontsize=fontsize,
            fontweight="bold", ha="center", va=va,
            bbox=dict(boxstyle="square,pad=0.12", fc="white", ec="none", alpha=0.85), zorder=8)


def dim_v(ax, y1, y2, x_ref1, x_ref2, x_dim, text=None, fontsize=7.0, text_dx=1.8, ext_over=1.8, rot=90):
    """Vertical linear dimension with extension lines, arrows, and label."""
    if y2 < y1:
        y1, y2 = y2, y1
        x_ref1, x_ref2 = x_ref2, x_ref1
    val = abs(y2 - y1)
    lbl = text if text is not None else f"{val:.2f}"
    for y, x_ref in ((y1, x_ref1), (y2, x_ref2)):
        sgn = 1.0 if x_dim >= x_ref else -1.0
        ax.plot([x_ref + sgn * 0.8, x_dim + sgn * ext_over], [y, y], color=DIM_COL, lw=0.55, zorder=6)
    ax.annotate("", xy=(x_dim, y2), xytext=(x_dim, y1),
                arrowprops=dict(arrowstyle="<->", color=DIM_COL, lw=0.75, shrinkA=0, shrinkB=0, mutation_scale=8),
                zorder=7)
    ha = "left" if text_dx > 0 else "right"
    if rot == 90:
        ha = "center"
    ax.text(x_dim + text_dx, 0.5 * (y1 + y2), lbl, color=DIM_COL, fontsize=fontsize,
            fontweight="bold", ha=ha, va="center", rotation=rot,
            bbox=dict(boxstyle="square,pad=0.12", fc="white", ec="none", alpha=0.85), zorder=8)


def callout(ax, xy_target, xy_text, text, fontsize=6.8, color=DIM_COL, ha="left"):
    """Leader line callout pointing to a feature."""
    ax.annotate(
        text,
        xy=xy_target,
        xytext=xy_text,
        ha=ha,
        va="center",
        fontsize=fontsize,
        fontweight="bold",
        color=color,
        bbox=dict(boxstyle="round,pad=0.18", fc="white", ec=color, lw=0.5, alpha=0.92),
        arrowprops=dict(arrowstyle="-|>", color=color, lw=0.7, mutation_scale=7,
                        connectionstyle="angle,angleA=0,angleB=45,rad=2"),
        zorder=9,
    )


def draw_center_cross(ax, cx, cy, r=4.0):
    ax.plot([cx - r, cx + r], [cy, cy], color=CENTER_COL, lw=0.45, ls="-.", zorder=5)
    ax.plot([cx, cx], [cy - r, cy + r], color=CENTER_COL, lw=0.45, ls="-.", zorder=5)


# ---------------------------------------------------------------------------
# A3 Landscape Sheet Frame & Title Block (420 x 297 mm coordinate canvas)
# ---------------------------------------------------------------------------

def create_a3_sheet(sheet_num, total_sheets, sheet_title, doc_code="DRN-35-CAD"):
    """Create an A3 Landscape matplotlib figure in exact mm paper coordinates [0..420, 0..297]."""
    fig = plt.figure(figsize=(420.0 / 25.4, 297.0 / 25.4), dpi=150)
    bg_ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    bg_ax.set_xlim(0, 420)
    bg_ax.set_ylim(0, 297)
    bg_ax.axis("off")

    # Outer trim & inner drawing border (10 mm margin)
    bg_ax.add_patch(Rectangle((10, 10), 400, 277, fill=False, ec=BORDER_COL, lw=1.4))
    bg_ax.add_patch(Rectangle((13, 13), 394, 271, fill=False, ec=BORDER_COL, lw=0.6))

    # Zone ticks (6 cols x 4 rows)
    cols = "ABCDEF"
    for i in range(1, 6):
        x = 13 + i * (394.0 / 6.0)
        bg_ax.plot([x, x], [10, 13], color=BORDER_COL, lw=0.5)
        bg_ax.plot([x, x], [284, 287], color=BORDER_COL, lw=0.5)
    for i, c in enumerate(cols):
        xc = 13 + (i + 0.5) * (394.0 / 6.0)
        bg_ax.text(xc, 11.4, c, fontsize=6.5, ha="center", va="center", color=INK_SOFT, fontweight="bold")
        bg_ax.text(xc, 285.5, c, fontsize=6.5, ha="center", va="center", color=INK_SOFT, fontweight="bold")
    rows = "4321"
    for j in range(1, 4):
        y = 13 + j * (271.0 / 4.0)
        bg_ax.plot([10, 13], [y, y], color=BORDER_COL, lw=0.5)
        bg_ax.plot([407, 410], [y, y], color=BORDER_COL, lw=0.5)
    for j, r in enumerate(rows):
        yc = 13 + (j + 0.5) * (271.0 / 4.0)
        bg_ax.text(11.5, yc, r, fontsize=6.5, ha="center", va="center", color=INK_SOFT, fontweight="bold")
        bg_ax.text(408.5, yc, r, fontsize=6.5, ha="center", va="center", color=INK_SOFT, fontweight="bold")

    # Engineering Title Block at bottom right (X: 277..407 = 130 mm wide, Y: 13..45 = 32 mm tall)
    tx, ty, tw, th = 277, 13, 130, 32
    bg_ax.add_patch(Rectangle((tx, ty), tw, th, fc=TITLE_BG, ec=BORDER_COL, lw=1.1))
    bg_ax.plot([tx, tx + tw], [ty + 11, ty + 11], color=BORDER_COL, lw=0.6)
    bg_ax.plot([tx, tx + tw], [ty + 21, ty + 21], color=BORDER_COL, lw=0.6)
    bg_ax.plot([tx + 55, tx + 55], [ty, ty + 11], color=BORDER_COL, lw=0.6)
    bg_ax.plot([tx + 95, tx + 95], [ty, ty + 11], color=BORDER_COL, lw=0.6)

    bg_ax.text(tx + 3, ty + 26.5, "3.5\" ESP32-S3 FREESTYLE FPV QUADCOPTER",
               fontsize=8.8, fontweight="bold", color=INK, va="center")
    bg_ax.text(tx + 3, ty + 16.0, sheet_title,
               fontsize=8.0, fontweight="bold", color=DIM_COL, va="center")
    bg_ax.text(tx + 3, ty + 6.8, "UNITS: mm | TOL: ±0.10 CNC / ±0.20 TPU",
               fontsize=6.2, color=INK_SOFT, va="center")
    bg_ax.text(tx + 3, ty + 2.8, "SOURCE: hardware/freecad/Drone.FCStd",
               fontsize=6.0, color=INK_SOFT, va="center")
    bg_ax.text(tx + 75, ty + 7.2, "DWG NO:", fontsize=5.8, color=INK_SOFT, ha="center", va="center")
    bg_ax.text(tx + 75, ty + 3.0, doc_code, fontsize=7.0, fontweight="bold", color=INK, ha="center", va="center")
    bg_ax.text(tx + 112.5, ty + 7.2, "SHEET", fontsize=5.8, color=INK_SOFT, ha="center", va="center")
    bg_ax.text(tx + 112.5, ty + 3.0, f"{sheet_num} OF {total_sheets}", fontsize=7.8, fontweight="bold",
               color=INK, ha="center", va="center")

    return fig, bg_ax


def add_view_ax(fig, x_mm, y_mm, w_mm, h_mm, xlim, ylim, title=None):
    """Place a data-equal CAD view axes at exact A3 paper coordinates (mm)."""
    ax = fig.add_axes([x_mm / 420.0, y_mm / 297.0, w_mm / 420.0, h_mm / 297.0])
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_edgecolor("#CBD5E1")
        sp.set_linewidth(0.5)
    if title:
        ax.set_title(title, fontsize=8.2, fontweight="bold", color=INK, pad=5, loc="left")
    return ax


def draw_table(bg_ax, x_mm, y_top_mm, col_widths, headers, rows, row_h=4.6, fontsize=6.2, title=None):
    """Draw a crisp engineering schedule/BOM table onto the A3 canvas."""
    total_w = sum(col_widths)
    cur_y = y_top_mm
    if title:
        bg_ax.text(x_mm, cur_y + 1.5, title, fontsize=7.8, fontweight="bold", color=INK, va="bottom")
    # Header
    cur_y -= row_h
    bg_ax.add_patch(Rectangle((x_mm, cur_y), total_w, row_h, fc="#E2E8F0", ec=BORDER_COL, lw=0.7))
    cx = x_mm
    for w, htxt in zip(col_widths, headers):
        bg_ax.text(cx + 1.5, cur_y + 0.5 * row_h, htxt, fontsize=fontsize, fontweight="bold",
                   color=INK, va="center", ha="left")
        cx += w
    # Rows
    for r_i, row in enumerate(rows):
        cur_y -= row_h
        fc = "#FFFFFF" if r_i % 2 == 0 else "#F8FAFC"
        bg_ax.add_patch(Rectangle((x_mm, cur_y), total_w, row_h, fc=fc, ec="#CBD5E1", lw=0.45))
        cx = x_mm
        for w, val in zip(col_widths, row):
            bg_ax.text(cx + 1.5, cur_y + 0.5 * row_h, str(val), fontsize=fontsize,
                       color=INK_SOFT, va="center", ha="left")
            cx += w
    bg_ax.add_patch(Rectangle((x_mm, cur_y), total_w, (len(rows) + 1) * row_h,
                               fill=False, ec=BORDER_COL, lw=0.7))


# ---------------------------------------------------------------------------
# Sheet Builders
# ---------------------------------------------------------------------------

def build_sheet_1(doc):
    fig, bg = create_a3_sheet(1, 5, "GENERAL ASSEMBLY — ORTHOGRAPHIC, ISOMETRIC & BOM", "DRN-35-GA")
    all_shapes = [o.Shape for o in doc.Objects if o.isDerivedFrom("Part::Feature")]

    # 1. Top Plan View (Left large panel)
    ax_top = add_view_ax(fig, 18, 22, 182, 252, (-128, 128), (-132, 138),
                         "TOP PLAN VIEW (SCALE ~1:1.25 | +X FRONT UP)")
    # Note: rotate_shape_for_view('top') leaves +X right, +Y up. We mirror/rotate or plot directly:
    # Let's keep standard CAD axes: +X (Front) right, +Y (Left) up so coordinates match Drone.FCStd directly!
    ax_top.set_title("TOP PLAN VIEW (+X FRONT RIGHT | +Y LEFT UP)", fontsize=8.2, fontweight="bold", color=INK, pad=5, loc="left")
    ax_top.set_xlim(-126, 136)
    ax_top.set_ylim(-135, 135)
    draw_hlr(ax_top, all_shapes, view="top", show_hidden=False, deflection=0.10, lw_hard=0.65, lw_smooth=0.35)

    # Prop sweep circles & motor center crosses
    motors = [
        ("M1_RR\nCCW", -58.5, -58.5, (-95, -108)),
        ("M2_FR\nCW",   58.5, -58.5, ( 86, -108)),
        ("M3_RL\nCW",  -58.5,  58.5, (-95,  108)),
        ("M4_FL\nCCW",  58.5,  58.5, ( 86,  108)),
    ]
    for lbl, mx, my, tpos in motors:
        draw_center_cross(ax_top, mx, my, r=7.0)
        ax_top.add_patch(Circle((mx, my), 44.5, fill=False, ec=DIM_COL, lw=0.5, ls="--", zorder=5))
        callout(ax_top, (mx, my), tpos, f"{lbl}\n({mx:+.1f}, {my:+.1f})", fontsize=5.8,
                ha="right" if mx < 0 else "left")

    # Centerlines & major assembly dimensions
    ax_top.axhline(0, color=CENTER_COL, lw=0.45, ls="-.", zorder=2)
    ax_top.axvline(0, color=CENTER_COL, lw=0.45, ls="-.", zorder=2)
    dim_h(ax_top, -58.5, 58.5, 58.5, 58.5, 114.0, "117.00 (MOTOR X SPAN)", fontsize=6.6)
    dim_h(ax_top, -85.59, 103.00, -10.0, 0.0, -124.0, "188.59 OVERALL LENGTH", fontsize=6.8, text_dy=-2.0)
    dim_v(ax_top, -58.5, 58.5, 58.5, 58.5, 112.0, "117.00 (MOTOR Y)", fontsize=6.6, text_dx=3.2)
    dim_v(ax_top, -99.73, 99.73, 58.5, 58.5, 126.0, "199.46 OVERALL WIDTH", fontsize=6.8, text_dx=3.2)
    callout(ax_top, (58.5 + 44.5 * 0.707, 58.5 + 44.5 * 0.707), (18, 124),
            "4x PROP SWEEP Ø89.00 (3.5\")", fontsize=6.2, ha="center")
    # Diagonal wheelbase line
    ax_top.plot([-58.5, 58.5], [-58.5, 58.5], color=DIM_COL, lw=0.55, ls=":", zorder=5)
    ax_top.text(4.0, -7.0, "Ø165.46\nWHEELBASE", fontsize=6.0, fontweight="bold", color=DIM_COL,
                ha="left", va="top", bbox=dict(fc="white", ec="none", pad=0.1, alpha=0.85), zorder=8)

    # 2. Side Elevation (Top-Right)
    ax_side = add_view_ax(fig, 206, 178, 198, 96, (-110, 122), (-10, 96),
                          "SIDE ELEVATION (-Y LOOKING +Y | +X FRONT RIGHT)")
    draw_hlr(ax_side, all_shapes, view="side", show_hidden=False, deflection=0.10, lw_hard=0.65, lw_smooth=0.35)
    ax_side.axhline(0, color=INK_SOFT, lw=0.6, ls="-", zorder=2)
    dim_v(ax_side, 0.0, 79.67, -63.0, -63.0, -96.0, "79.67 MAX H", fontsize=6.4, text_dx=-3.0)
    dim_v(ax_side, 10.0, 34.5, 36.0, 36.0, 106.0, "24.50 PLATES", fontsize=6.0, text_dx=3.0)
    dim_v(ax_side, 0.0, 23.8, 58.5, 58.5, 116.5, "23.80 PROP", fontsize=6.0, text_dx=3.0)
    dim_v(ax_side, 34.5, 58.75, -6.0, -6.0, -84.0, "24.25 LIPO", fontsize=6.0, text_dx=-3.0)
    callout(ax_side, (57.0, 29.0), (72.0, 56.0), "20.0° FPV CAM\nUPTILT", fontsize=6.0, ha="left")
    callout(ax_side, (-56.0, 53.5), (-82.0, 74.0), "VTX ANT\n20.6° AFT", fontsize=6.0, ha="center")
    callout(ax_side, (58.5, 4.0), (72.0, -5.0), "Z=0.00 TPU SKID BASE", fontsize=5.8, ha="left")

    # 3. Isometric View (Middle-Right)
    ax_iso = add_view_ax(fig, 206, 86, 100, 86, (-125, 125), (-95, 110),
                         "ISOMETRIC VIEW")
    draw_hlr(ax_iso, all_shapes, view="iso", show_hidden=False, deflection=0.14, lw_hard=0.55, lw_smooth=0.28)

    # 4. Front Elevation (Middle-Far-Right)
    ax_front = add_view_ax(fig, 310, 86, 94, 86, (-115, 115), (-12, 92),
                           "FRONT ELEVATION (+X)")
    draw_hlr(ax_front, all_shapes, view="front", show_hidden=False, deflection=0.12, lw_hard=0.60, lw_smooth=0.30)
    dim_h(ax_front, -58.5, 58.5, 0.0, 0.0, -8.0, "117.00", fontsize=5.8, text_dy=-1.4)
    dim_v(ax_front, 0.0, 79.67, 0.0, 0.0, 102.0, "79.67", fontsize=5.8, text_dx=2.6)

    # 5. Sub-Assembly BOM Table (Bottom-Right above Title Block)
    bom_headers = ["GROUP", "SUB-ASSEMBLY", "PARTS", "KEY MATERIALS & SPECS"]
    bom_rows = [
        ["01", "Airframe & Skids", "44", "3K Carbon (2.8/3.6/2.0mm), 7075 Alu, TPU 95A"],
        ["02", "Electronics Stack", "36", "30x30 4-in-1 ESC, ESP32-S3 FC, 20x20 M3"],
        ["03", "FPV Cam & Ant.", "17", "Caddx Ratel 2 (20°), 5.8G Lollipop, ELRS Dipole"],
        ["04", "4S Power System", "11", "4S 850mAh LiPo (64x28x21.5), XT30, JST-XH"],
        ["05", "1404 Propulsion", "48", "4x 1404 Motors, 4x 3.5\" Tri-Blade Airfoil Props"],
        ["ALL", "Complete Quad", "156", "172.37 cm³ solid | 188.6 x 199.5 x 79.7 mm"],
    ]
    draw_table(bg, 206, 78, [13, 33, 13, 68], bom_headers, bom_rows, row_h=4.6, fontsize=5.6,
               title="BILL OF MATERIALS / SUB-ASSEMBLY SUMMARY")

    return fig


def build_sheet_2(doc):
    fig, bg = create_a3_sheet(2, 5, "CNC CARBON FIBER PLATES — BOTTOM, TOP & BRACE", "DRN-35-CF-PLATES")

    # 1. Bottom Plate (Top-Left large 2:1 scale view)
    bp = doc.getObject("BottomPlate").Shape
    ax_bp = add_view_ax(fig, 18, 132, 222, 142, (-76, 76), (-42, 42),
                        "BOTTOM PLATE (2.8 mm 3K CARBON FIBER | 0.4 mm EDGE FILLET | QTY 1)")
    draw_hlr(ax_bp, bp, view="top", show_hidden=False, deflection=0.03, lw_hard=0.95, lw_smooth=0.45)
    ax_bp.axhline(0, color=CENTER_COL, lw=0.45, ls="-.")
    ax_bp.axvline(0, color=CENTER_COL, lw=0.45, ls="-.")

    # Standoff & stack center crosses + exact dimensions
    for sx, sy in ((36, 14), (36, -14), (-4, 15), (-4, -15), (-42, 13), (-42, -13)):
        draw_center_cross(ax_bp, sx, sy, r=2.6)
    for sx, sy in ((-10, -10), (-10, 10), (10, -10), (10, 10)):
        draw_center_cross(ax_bp, sx, sy, r=2.8)

    dim_h(ax_bp, -52.0, 52.0, -13.0, -14.0, -34.0, "104.00 OVERALL LENGTH", fontsize=6.8, text_dy=-1.6)
    dim_h(ax_bp, -44.0, 44.0, 21.0, 22.0, 29.0, "88.00", fontsize=6.4)
    dim_h(ax_bp, -18.0, 18.0, 22.0, 22.0, 24.5, "36.00", fontsize=6.2)
    dim_h(ax_bp, -12.0, 12.0, -17.0, -17.0, -24.5, "24.00 WAIST", fontsize=6.2, text_dy=-1.6)
    dim_h(ax_bp, -10.0, 10.0, 10.0, 10.0, 14.2, "20.00 STACK", fontsize=5.8, text_dy=-1.3)
    dim_h(ax_bp, -42.0, 36.0, -13.0, -14.0, -29.2, "78.00 STANDOFF SPAN", fontsize=6.0, text_dy=-1.5)

    dim_v(ax_bp, -22.0, 22.0, 44.0, 44.0, 62.0, "44.00 MAX W", fontsize=6.6, text_dx=2.4)
    dim_v(ax_bp, -14.0, 14.0, 52.0, 52.0, 56.0, "28.00", fontsize=6.0, text_dx=2.2)
    dim_v(ax_bp, -21.0, 21.0, -44.0, -44.0, -61.0, "42.00", fontsize=6.2, text_dx=-2.4)
    dim_v(ax_bp, -13.0, 13.0, -52.0, -52.0, -55.5, "26.00", fontsize=6.0, text_dx=-2.2)

    callout(ax_bp, (36.0, 14.0), (49.0, 34.0), "6x Ø2.20 M2 STANDOFF\n(36,±14) (-4,±15) (-42,±13)", fontsize=5.8)
    callout(ax_bp, (-10.0, 10.0), (-48.0, 33.0), "4x Ø3.20 M3 STACK\n20.00 x 20.00 mm", fontsize=5.8, ha="right")

    # 2. Top Plate (Bottom-Left)
    tp = doc.getObject("TopPlate").Shape
    ax_tp = add_view_ax(fig, 18, 22, 222, 102, (-76, 76), (-33, 33),
                        "TOP PLATE (2.0 mm 3K CARBON FIBER | CENTER AT X=-3.00 | QTY 1)")
    draw_hlr(ax_tp, tp, view="top", show_hidden=False, deflection=0.03, lw_hard=0.95, lw_smooth=0.45)
    ax_tp.axhline(0, color=CENTER_COL, lw=0.45, ls="-.")
    ax_tp.axvline(-3.0, color=CENTER_COL, lw=0.45, ls="-.")
    for sx, sy in ((36, 14), (36, -14), (-4, 15), (-4, -15), (-42, 13), (-42, -13)):
        draw_center_cross(ax_tp, sx, sy, r=2.4)

    dim_h(ax_tp, -55.0, 41.0, -12.0, -13.0, -27.5, "96.00 LENGTH (-55.00 TO +41.00)", fontsize=6.4, text_dy=-1.6)
    dim_h(ax_tp, -45.0, 33.0, 19.0, 19.0, 24.5, "78.00", fontsize=6.2)
    dim_v(ax_tp, -19.0, 19.0, 33.0, 33.0, 52.0, "38.00 MAX W", fontsize=6.4, text_dx=2.4)
    dim_v(ax_tp, -13.0, 13.0, 41.0, 41.0, 46.5, "26.00", fontsize=6.0, text_dx=2.2)
    dim_v(ax_tp, -12.0, 12.0, -55.0, -55.0, -61.0, "24.00", fontsize=6.0, text_dx=-2.4)
    callout(ax_tp, (-6.0, 13.5), (-32.0, 26.0), "2x STRAP SLOT 16.00 x 2.40\nAT X=-6.00, Y=±13.50", fontsize=5.8, ha="right")
    callout(ax_tp, (36.0, 14.0), (48.0, 24.0), "6x Ø2.20 M2 BOLT", fontsize=5.8)

    # 3. Center Brace Plate (Top-Right)
    cb = doc.getObject("CenterBracePlate").Shape
    ax_cb = add_view_ax(fig, 250, 152, 154, 122, (-34, 34), (-26, 26),
                        "CENTER BRACE PLATE (2.0 mm CARBON | Z=7.80)")
    draw_hlr(ax_cb, cb, view="top", show_hidden=False, deflection=0.03, lw_hard=0.95, lw_smooth=0.45)
    for sx, sy in ((-10, -10), (-10, 10), (10, -10), (10, 10)):
        draw_center_cross(ax_cb, sx, sy, r=2.5)
    dim_h(ax_cb, -18.0, 18.0, -15.0, -15.0, -20.5, "36.00", fontsize=6.6, text_dy=-1.5)
    dim_h(ax_cb, -10.0, 10.0, 10.0, 10.0, 19.0, "20.00", fontsize=6.2)
    dim_v(ax_cb, -15.0, 15.0, 18.0, 18.0, 23.5, "30.00", fontsize=6.6, text_dx=2.2)
    dim_v(ax_cb, -10.0, 10.0, -10.0, -10.0, -23.0, "20.00", fontsize=6.2, text_dx=-2.2)
    callout(ax_cb, (10.0, 10.0), (19.0, 21.0), "4x Ø3.20 M3", fontsize=6.0)

    # 4. Plate Polygon Vertex Coordinates Schedule (Middle-Right above Title Block)
    coord_headers = ["PLATE", "THK", "EXACT POLYGON VERTICES (LOCAL mm)", "HOLES / SLOTS"]
    coord_rows = [
        ["BottomPlate", "2.8", "(±52,±14), (±44,±22), (±18,±22), (±12,±17)", "6x Ø2.2, 4x Ø3.2"],
        ["(Rear taper)", "2.8", "(-44,±21), (-52,±13); Filleted R0.40 mm", "Z center = 10.00"],
        ["TopPlate", "2.0", "(44,±13), (36,±19), (-42,±19), (-52,±12)", "6x Ø2.2, 2x Slot"],
        ["(Offset X=-3)", "2.0", "Global X=[-55..+41]; Filleted R0.35 mm", "Z center = 34.50"],
        ["CenterBrace", "2.0", "36.00 x 30.00 mm rect; Filleted R0.30 mm", "4x Ø3.2 @ Z=7.80"],
    ]
    draw_table(bg, 250, 140, [24, 10, 82, 38], coord_headers, coord_rows, row_h=5.2, fontsize=5.6,
               title="CNC PLATE GEOMETRY & COORDINATE SCHEDULE")

    return fig


def build_sheet_3(doc):
    fig, bg = create_a3_sheet(3, 5, "CNC CARBON ARMS, MOTOR PATTERN & CAMERA CAGE", "DRN-35-ARMS-CAGE")

    # Build an unrotated Arm solid in local radial coordinates so X = radial distance from quad center!
    arm_len = math.hypot(58.5, 58.5)  # 82.7315 mm
    arm_pts = [
        (10.0, 7.2), (arm_len - 10.0, 5.2),
        (arm_len - 2.0, 10.2), (arm_len + 8.0, 8.5),
        (arm_len + 11.0, 3.8), (arm_len + 11.0, -3.8),
        (arm_len + 8.0, -8.5), (arm_len - 2.0, -10.2),
        (arm_len - 10.0, -5.2), (10.0, -7.2),
    ]
    vecs = [App.Vector(x, y, -1.8) for x, y in arm_pts]
    vecs.append(vecs[0])
    arm_local = Part.Face(Part.makePolygon(vecs)).extrude(App.Vector(0, 0, 3.6))
    arm_local = arm_local.cut(Part.makeCylinder(2.0, 5.0, App.Vector(arm_len, 0, -2.5)))
    for b_i in range(4):
        ang_b = b_i * (math.pi / 2.0) + math.pi / 4.0
        arm_local = arm_local.cut(Part.makeCylinder(
            1.05, 5.0, App.Vector(arm_len + 4.5 * math.cos(ang_b), 4.5 * math.sin(ang_b), -2.5)
        ))
    arm_local = arm_local.makeFillet(0.4, arm_local.Edges)

    # 1. Top Plan View of Single Arm (Top-Left)
    ax_arm = add_view_ax(fig, 18, 165, 224, 110, (0, 106), (-23, 25),
                         "3.6 mm CNC CARBON ARM (QTY 4 | RADIAL ANGLES ±45°, ±135°)")
    draw_hlr(ax_arm, arm_local, view="top", show_hidden=False, deflection=0.03, lw_hard=0.95, lw_smooth=0.45)
    ax_arm.axhline(0, color=CENTER_COL, lw=0.45, ls="-.")
    draw_center_cross(ax_arm, arm_len, 0.0, r=7.0)

    dim_h(ax_arm, 10.0, arm_len, 0.0, 0.0, 17.5, f"72.73 ROOT-TO-MOTOR ({arm_len:.2f} FROM QUAD CTR)", fontsize=6.2)
    dim_h(ax_arm, 10.0, arm_len + 11.0, -7.2, -3.8, -17.5, "83.73 ARM LENGTH (R10.00 TO R93.73)", fontsize=6.4, text_dy=-1.6)
    dim_v(ax_arm, -7.2, 7.2, 10.0, 10.0, 4.5, "14.40", fontsize=6.0, text_dx=-2.0)
    dim_v(ax_arm, -5.2, 5.2, arm_len - 10.0, arm_len - 10.0, 62.0, "10.40", fontsize=5.8, text_dx=-2.0)
    dim_v(ax_arm, -10.2, 10.2, arm_len - 2.0, arm_len - 2.0, 99.5, "20.40", fontsize=6.0, text_dx=2.2)
    callout(ax_arm, (arm_len, 0.0), (50.0, -14.5), "MOTOR CTR R=82.73\n(±58.50, ±58.50)", fontsize=5.8, ha="right")

    # 2. Side Thickness View of Arm (Middle-Left)
    ax_arm_s = add_view_ax(fig, 18, 120, 224, 38, (0, 106), (-7, 7),
                           "ARM SIDE THICKNESS PROFILE (Z CENTER = 10.00 mm)")
    draw_hlr(ax_arm_s, arm_local, view="side", show_hidden=True, deflection=0.05, lw_hard=0.85, lw_smooth=0.40)
    dim_v(ax_arm_s, -1.8, 1.8, 10.0, 10.0, 4.5, "3.60", fontsize=6.0, text_dx=-2.2)
    callout(ax_arm_s, (arm_len, 1.8), (64.0, 4.8), "4x M2 THRU + Ø4.00 SHAFT", fontsize=5.8, ha="right")

    # 3. Enlarged Motor Mount Bolt Pattern (Bottom-Left)
    ax_pad = add_view_ax(fig, 18, 22, 120, 92, (arm_len - 16, arm_len + 18.5), (-14.5, 14.5),
                         "DETAIL: 1404 MOTOR MOUNT PAD (ENLARGED)")
    draw_hlr(ax_pad, arm_local, view="top", show_hidden=False, deflection=0.02, lw_hard=1.0, lw_smooth=0.5)
    draw_center_cross(ax_pad, arm_len, 0.0, r=10.0)
    ax_pad.add_patch(Circle((arm_len, 0.0), 4.5, fill=False, ec=CENTER_COL, lw=0.6, ls="--", zorder=6))
    callout(ax_pad, (arm_len, 2.0), (arm_len - 14.5, 10.5), "Ø4.00 SHAFT\nCLEARANCE", fontsize=6.0, ha="left")
    callout(ax_pad, (arm_len + 4.5 * math.cos(math.pi / 4), 4.5 * math.sin(math.pi / 4)),
            (arm_len + 6.5, 10.5), "4x Ø2.10 M2\nON Ø9.00 BCD (45°)", fontsize=5.8, ha="left")
    dim_v(ax_pad, -8.5, 8.5, arm_len + 8.0, arm_len + 8.0, arm_len + 12.2, "17.00", fontsize=5.6, text_dx=1.6)
    dim_v(ax_pad, -3.8, 3.8, arm_len + 11.0, arm_len + 11.0, arm_len + 15.6, "7.60", fontsize=5.6, text_dx=1.6)

    # 4. Camera Side Cage Plate (Bottom-Middle)
    cam_plate_sh = doc.getObject("CamSidePlate_R").Shape
    ax_cam = add_view_ax(fig, 144, 22, 98, 92, (19, 58), (2, 40),
                         "CAM SIDE PLATE (1.8 mm CARBON | QTY 2)")
    draw_hlr(ax_cam, cam_plate_sh, view="side", show_hidden=False, deflection=0.03, lw_hard=0.95, lw_smooth=0.45)
    ax_cam.axhline(22.25, color=CENTER_COL, lw=0.45, ls="-.")
    dim_h(ax_cam, 26.0, 52.0, 11.25, 28.25, 4.6, "26.00", fontsize=6.0, text_dy=-1.2)
    dim_h(ax_cam, 26.0, 49.0, 11.25, 12.25, 8.2, "23.00", fontsize=5.8, text_dy=-1.2)
    dim_v(ax_cam, 11.25, 34.25, 26.0, 26.0, 22.0, "23.00", fontsize=6.0, text_dx=-2.0)
    callout(ax_cam, (42.0, 34.25), (38.0, 37.5), "Y=±12.50 mm (25.00 INNER)", fontsize=5.6, ha="center")

    # 5. Standoffs, Collars & Hardware Table (Right panel)
    hw_headers = ["PART NAME", "QTY", "DIMENSIONS (mm)", "MATERIAL / LOCATION"]
    hw_rows = [
        ["Standoff_1..6", "6", "Ø4.80 (8-sided) x 22.50 L", "Red Alu | Z=11.0..33.5"],
        ["StandoffCollar_1..6", "6", "Ø5.60 OD x 2.20 H", "Red Alu | Z=32.10"],
        ["BoltTop / BoltBot", "12", "M2 Hex Cap (Ø3.60 x 1.40)", "Steel | Z=35.9 / Z=8.0"],
        ["StackGrommet_1..4", "4", "Ø4.40 x 16.00 H", "TPU 95A | (±10, ±10)"],
        ["StackNut_1..4", "4", "M3 Hex (Ø3.60 x 1.60)", "Steel | Z=28.00"],
        ["ZipTie_Arm", "8", "2.60 x 13.20 x 6.20", "Nylon | 42% & 68% span"],
        ["Arm_M1..M4", "4", "3.60 Thk | R10..R93.73", "3K Carbon | Z=10.00"],
        ["CamSidePlate_R/L", "2", "1.80 Thk | 26.0 x 23.0", "3K Carbon | Y=±12.50"],
    ]
    draw_table(bg, 250, 272, [38, 12, 52, 52], hw_headers, hw_rows, row_h=5.4, fontsize=5.8,
               title="FRAME HARDWARE, STANDOFFS & FASTENER SCHEDULE")

    # Isometric Arm + Camera Cage Reference (Middle-Right above Title Block)
    ax_ref = add_view_ax(fig, 250, 52, 154, 148, (-105, 105), (-65, 75),
                         "FRAME & CAGE ISOMETRIC REFERENCE")
    frame_objs = [o.Shape for o in doc.Objects if o.Name.startswith(("BottomPlate", "TopPlate", "CenterBrace", "Arm_", "Standoff", "CamSidePlate"))]
    draw_hlr(ax_ref, frame_objs, view="iso", show_hidden=False, deflection=0.12, lw_hard=0.60, lw_smooth=0.30)

    return fig


def build_sheet_4(doc):
    fig, bg = create_a3_sheet(4, 5, "3D-PRINTABLE TPU PARTS, 1404 MOTOR & 3.5\" PROPELLER", "DRN-35-TPU-PROP")

    # 1. TPU Printable Parts Panel (Top-Left)
    ax_tpu = add_view_ax(fig, 18, 168, 186, 106, (-15, 118), (-25, 42),
                         "3D-PRINTABLE TPU 95A PARTS (SIDE / FRONT PROJECTIONS)")
    skid = doc.getObject("Skid_M2_FR").Shape.copy()
    skid.translate(App.Vector(-skid.BoundBox.Center.x, -skid.BoundBox.Center.y, -skid.BoundBox.ZMin))
    cam_t = doc.getObject("CamMount_TPU_Top").Shape.copy()
    cam_t.translate(App.Vector(38 - cam_t.BoundBox.Center.x, -cam_t.BoundBox.Center.y, -cam_t.BoundBox.ZMin))
    ant_m = doc.getObject("RearAntennaMount_TPU").Shape.copy()
    ant_m.translate(App.Vector(82 - ant_m.BoundBox.Center.x, -ant_m.BoundBox.Center.y, -ant_m.BoundBox.ZMin))

    draw_hlr(ax_tpu, [skid, cam_t, ant_m], view="side", show_hidden=False, deflection=0.04, lw_hard=0.90, lw_smooth=0.40)
    dim_h(ax_tpu, -10.6, 10.6, 8.2, 8.2, 14.5, "Ø21.20 TOP", fontsize=6.0)
    dim_h(ax_tpu, -9.2, 9.2, 0.0, 0.0, -7.5, "Ø18.40 BOT", fontsize=6.0, text_dy=-1.4)
    dim_v(ax_tpu, 0.0, 8.2, 10.6, 9.2, 15.0, "8.20", fontsize=5.8, text_dx=2.0)
    ax_tpu.text(0.0, -17.0, "SKID BUMPER (QTY 4)\nR1.0 FILLET | +1.5 RADIAL", fontsize=5.8, fontweight="bold", ha="center", color=INK)

    dim_h(ax_tpu, 29.0, 47.0, 4.2, 4.2, 12.0, "18.00", fontsize=6.0)
    dim_v(ax_tpu, 0.0, 4.2, 47.0, 47.0, 52.0, "4.20", fontsize=5.8, text_dx=1.8)
    ax_tpu.text(38.0, -17.0, "CAM MOUNT TOP (28.0 W)\nBOT: 16.0 x 28.0 x 4.0", fontsize=5.8, fontweight="bold", ha="center", color=INK)

    dim_h(ax_tpu, 75.0, 89.0, 18.0, 18.0, 24.5, "14.00", fontsize=6.0)
    dim_v(ax_tpu, 0.0, 18.0, 89.0, 89.0, 95.0, "18.00", fontsize=6.0, text_dx=2.0)
    ax_tpu.text(82.0, -17.0, "REAR ANT MOUNT\n(26.00 Y WIDTH)", fontsize=5.8, fontweight="bold", ha="center", color=INK)

    # 2. 1404 Brushless Motor Detail (Bottom-Left)
    motor_parts = [o.Shape.copy() for o in doc.Objects if o.Name.startswith("M2_FR_") and "_Prop_" not in o.Name]
    m_comp = Part.makeCompound(motor_parts)
    m_comp.translate(App.Vector(-58.5, 58.5, -11.8))

    ax_mot = add_view_ax(fig, 18, 22, 186, 138, (-18, 60), (-16, 26),
                         "1404 BRUSHLESS MOTOR DETAIL (QTY 4 | MOUNT Z=11.80 mm)")
    draw_hlr(ax_mot, m_comp, view="side", show_hidden=False, deflection=0.03, lw_hard=0.80, lw_smooth=0.35, dx=0.0)
    draw_hlr(ax_mot, m_comp, view="top", show_hidden=False, deflection=0.03, lw_hard=0.75, lw_smooth=0.35, dx=38.0, dy=6.0)
    draw_center_cross(ax_mot, 38.0, 6.0, r=12.0)
    ax_mot.axvline(0.0, color=CENTER_COL, lw=0.45, ls="-.")

    dim_h(ax_mot, -9.7, 9.7, 6.4, 6.4, 17.5, "Ø19.40 BELL OD", fontsize=6.0)
    dim_h(ax_mot, -8.8, 8.8, 0.0, 0.0, -9.0, "Ø17.60 BASE", fontsize=6.0, text_dy=-1.4)
    dim_v(ax_mot, 0.0, 13.2, 3.6, 1.8, 16.5, "13.20 TO SHAFT TOP", fontsize=5.8, text_dx=2.0)
    dim_v(ax_mot, 0.0, 10.5, 9.7, 8.2, 13.5, "10.50 BELL", fontsize=5.6, text_dx=1.8)
    callout(ax_mot, (38.0 + 5.8, 6.0), (49.0, 19.0), "12x COPPER COILS\nON Ø11.60 PCD", fontsize=5.8)
    callout(ax_mot, (0.0, -3.8), (-15.0, -12.5), "4x M2 BOLTS\nØ9.00 BCD", fontsize=5.8, ha="left")

    # 3. 3.5" Tri-Blade Airfoil Propeller Top & Side (Top-Right)
    prop_parts = [o.Shape.copy() for o in doc.Objects if o.Name.startswith("M2_FR_Prop_")]
    p_comp = Part.makeCompound(prop_parts)
    p_comp.translate(App.Vector(-58.5, 58.5, -23.8))

    ax_prop = add_view_ax(fig, 210, 128, 194, 146, (-54, 54), (-52, 54),
                          "3.5\" AIRFOIL TRI-BLADE PROPELLER (2x CW, 2x CCW)")
    draw_hlr(ax_prop, p_comp, view="top", show_hidden=False, deflection=0.05, lw_hard=0.85, lw_smooth=0.40)
    draw_center_cross(ax_prop, 0.0, 0.0, r=48.0)
    ax_prop.add_patch(Circle((0, 0), 44.5, fill=False, ec=DIM_COL, lw=0.5, ls="--"))
    dim_h(ax_prop, 0.0, 44.5, 0.0, 0.0, -45.0, "R44.50 (Ø89.00 / 3.504\")", fontsize=6.4, text_dy=-1.5)
    callout(ax_prop, (5.6, 0.0), (22.0, 38.0), "HUB Ø11.20 x 5.20 H\nHEX NUT Ø5.60->Ø3.60", fontsize=5.8)

    # 4. Propeller Airfoil Station Table (Bottom-Right above Title Block)
    prop_headers = ["r/R", "RADIUS", "CHORD", "THICK", "PITCH", "SWEEP Y", "Z OFF"]
    prop_rows = [
        ["0.11", "4.90 mm", "5.40", "2.20", "30.0°", "0.00", "0.00"],
        ["0.24", "10.68 mm", "8.80", "1.60", "26.0°", "+0.80", "+0.20"],
        ["0.42", "18.69 mm", "11.80", "1.30", "21.5°", "+1.40", "+0.40"],
        ["0.62", "27.59 mm", "12.60", "1.10", "17.5°", "+1.20", "+0.50"],
        ["0.80", "35.60 mm", "11.00", "0.90", "14.5°", "-0.40", "+0.50"],
        ["0.93", "41.39 mm", "7.80", "0.70", "12.5°", "-2.20", "+0.30"],
        ["1.00", "44.50 mm", "3.60", "0.50", "11.0°", "-3.40", "+0.10"],
    ]
    draw_table(bg, 210, 118, [16, 26, 20, 20, 20, 24, 22], prop_headers, prop_rows, row_h=4.6, fontsize=5.8,
               title="PROPELLER BLADE LOFTING SCHEDULE (7 RADIAL STATIONS)")

    return fig


def build_sheet_5(doc):
    fig, bg = create_a3_sheet(5, 5, "ELECTRONICS STACK, CAMERA, POWER & WIRING", "DRN-35-ELEC-PWR")

    # 1. Center Electronics + Camera + Battery Side Section/Elevation (Top-Left)
    elec_cam_pwr = [
        o.Shape for o in doc.Objects
        if o.isDerivedFrom("Part::Feature") and (
            o.Name.startswith(("ESC_", "FC_", "ESP32", "IMU_", "LED_", "RearLED",
                               "Cam", "VTX_", "ELRS_", "RearAnt", "LiPo_", "BatteryStrap", "XT30", "Balance", "BatLead", "EscPigtail"))
        )
    ]
    ax_sys_s = add_view_ax(fig, 18, 162, 218, 112, (-86, 72), (6, 80),
                           "AVIONICS, CAMERA & POWER SIDE ELEVATION (CENTERLINE X-Z)")
    draw_hlr(ax_sys_s, elec_cam_pwr, view="side", show_hidden=False, deflection=0.06, lw_hard=0.80, lw_smooth=0.35)
    ax_sys_s.axhline(10.0, color=CENTER_COL, lw=0.4, ls="-.")
    ax_sys_s.axhline(34.5, color=CENTER_COL, lw=0.4, ls="-.")

    dim_h(ax_sys_s, -38.0, 26.0, 48.0, 48.0, 64.5, "64.00 LiPo 4S 850mAh", fontsize=6.2)
    dim_v(ax_sys_s, 37.25, 58.75, 26.0, 26.0, 34.0, "21.50", fontsize=6.0, text_dx=2.0)
    dim_v(ax_sys_s, 14.8, 22.2, 0.0, 0.0, 62.0, "7.40 ESC-FC", fontsize=5.8, text_dx=2.2)
    callout(ax_sys_s, (41.0, 23.0), (49.0, 48.0), "CAM PIVOT (41.0, 23.0)\n20.0° TILT | 16x19x19", fontsize=5.8)
    callout(ax_sys_s, (-26.0, 17.3), (-55.0, 12.0), "CAP Ø8.40 x 12.50\nAT X=-26.00", fontsize=5.8, ha="right")
    callout(ax_sys_s, (-63.0, 15.0), (-82.0, 28.0), "ELRS DIPOLE\nØ3.20 x 64.00", fontsize=5.8, ha="left")
    callout(ax_sys_s, (-6.0, 48.0), (-42.0, 73.5), "4S LiPo CENTER (-6.0, 0, 48.0)", fontsize=5.8, ha="right")

    # 2. ESC & FC Top Layout Overlay (Bottom-Left)
    stack_top = [o.Shape for o in doc.Objects if o.Name.startswith(("ESC_4in1", "ESC_MOSFET", "ESC_Solder", "ESC_Cap", "FC_ESP32", "ESP32_", "IMU_", "FC_USB", "FC_Header", "LED_FC"))]
    ax_stk = add_view_ax(fig, 18, 22, 218, 132, (-43, 42), (-27, 29),
                         "ELECTRONICS STACK PLAN VIEW (ESC 30x30 + ESP32-S3 FC 38x26)")
    draw_hlr(ax_stk, stack_top, view="top", show_hidden=True, deflection=0.04, lw_hard=0.85, lw_smooth=0.40)
    for sx, sy in ((-10, -10), (-10, 10), (10, -10), (10, 10)):
        draw_center_cross(ax_stk, sx, sy, r=2.4)
    dim_h(ax_stk, -17.0, 21.0, 13.0, 13.0, 20.5, "38.00 FC LENGTH (CTR X=+2.00)", fontsize=6.0)
    dim_h(ax_stk, -15.0, 15.0, -15.0, -15.0, -21.5, "30.00 ESC SQUARE", fontsize=6.0, text_dy=-1.4)
    dim_v(ax_stk, -13.0, 13.0, 21.0, 21.0, 26.5, "26.00 FC W", fontsize=5.8, text_dx=2.0)
    dim_v(ax_stk, -15.0, 15.0, -15.0, -15.0, -22.0, "30.00 ESC", fontsize=5.8, text_dx=-2.0)
    callout(ax_stk, (-6.0, 0.0), (-40.0, 18.5), "ESP32-S3 RF CAN\n16.0 x 14.0 x 2.6", fontsize=5.6, ha="left")
    callout(ax_stk, (9.0, 0.0), (24.0, 16.0), "ICM-42688-P\n4.2 x 4.2 mm", fontsize=5.6, ha="left")
    callout(ax_stk, (4.0, 11.5), (16.0, 25.5), "USB-C (7.6x9.0x3.2)", fontsize=5.6, ha="left")

    # 3. Electronics & Power Component Dimensions Table (Top-Right)
    elec_headers = ["COMPONENT", "SIZE (X x Y x Z mm)", "CENTER (X, Y, Z mm)"]
    elec_rows = [
        ["ESC_4in1_PCB", "30.0 x 30.0 x 2.0", "(0.0, 0.0, 14.8)"],
        ["ESC_CapBody", "12.5 L x Ø8.40", "(-26.0, 0.0, 17.3)"],
        ["FC_ESP32S3_PCB", "38.0 x 26.0 x 1.8", "(+2.0, 0.0, 22.2)"],
        ["ESP32_RF_Can", "16.0 x 14.0 x 2.6", "(-6.0, 0.0, 24.2)"],
        ["IMU_ICM42688", "4.2 x 4.2 x 1.0", "(+9.0, 0.0, 23.5)"],
        ["CamHousing (20°)", "16.0 x 19.0 x 19.0", "(+41.0, 0.0, 23.0)"],
        ["LiPo_4S_850", "64.0 x 28.0 x 21.5", "(-6.0, 0.0, 48.0)"],
        ["XT30_Plug", "11.5 x 5.6 x 10.5", "(-42.0, -12.0, 41.5)"],
        ["RearLED_Bar", "3.0 x 22.0 x 3.2", "(-52.0, 0.0, 16.5)"],
        ["ELRS_Dipole", "Ø3.20 x 64.0 Y-span", "(-63.0, -6.0, 25.0)"],
    ]
    draw_table(bg, 244, 272, [44, 54, 62], elec_headers, elec_rows, row_h=5.2, fontsize=5.8,
               title="AVIONICS, CAMERA & POWER COMPONENT SCHEDULE")

    # 4. ESP32-S3 GPIO & Quad-X Motor Mapping Table (Middle-Right)
    gpio_headers = ["SIGNAL / CHANNEL", "ESP32-S3 PIN", "QUAD-X CORNER / NOTES"]
    gpio_rows = [
        ["Motor 1 (M1_RR)", "GPIO 4", "Rear-Right (-58.5, -58.5) CCW"],
        ["Motor 2 (M2_FR)", "GPIO 5", "Front-Right (+58.5, -58.5) CW"],
        ["Motor 3 (M3_RL)", "GPIO 6", "Rear-Left (-58.5, +58.5) CW"],
        ["Motor 4 (M4_FL)", "GPIO 7", "Front-Left (+58.5, +58.5) CCW"],
        ["IMU ICM-42688 SPI", "12/13/11/10", "SCK / MISO / MOSI / CS (3.3V)"],
        ["IMU MPU6050 I2C", "GPIO 8 / 9", "SDA / SCL (3.3V alternate)"],
        ["ELRS CRSF UART", "GPIO 18 / 17", "RX / TX @ 420000 baud"],
        ["VBAT ADC Sense", "GPIO 1", "100k / 10k divider (max 3.3V)"],
    ]
    draw_table(bg, 244, 152, [44, 34, 82], gpio_headers, gpio_rows, row_h=5.2, fontsize=5.8,
               title="ESP32-S3 WIRING & QUAD-X MOTOR MAPPING")

    return fig


def main():
    os.makedirs(PREVIEW_DIR, exist_ok=True)
    doc = App.openDocument(FCSTD_PATH)

    builders = [build_sheet_1, build_sheet_2, build_sheet_3, build_sheet_4, build_sheet_5]
    with PdfPages(OUT_PDF) as pdf:
        for idx, fn in enumerate(builders, start=1):
            fig = fn(doc)
            pdf.savefig(fig)
            prev_path = os.path.join(PREVIEW_DIR, f"sheet_{idx}.png")
            fig.savefig(prev_path, dpi=150)
            plt.close(fig)
            print(f"Rendered Sheet {idx}/5 -> {prev_path}")

    print(f"Saved vector blueprint PDF: {OUT_PDF} ({os.path.getsize(OUT_PDF):,} bytes)")


if __name__ == "__main__":
    main()
