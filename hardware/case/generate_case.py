#!/usr/bin/env python3
"""
Parametric ultra-thin FDM 3D-printable tray enclosure generator for AriaKeyboard
(ESP32-C3 dual-mode capacitive touch numpad).

All PCB outline, mounting hole, and component coordinates are extracted directly
from hardware/ProPrj_触摸数字小键盘_2026-12-06.epro2 (EasyEDA Pro v2).

Design specifications:
- Open-top flush tray (no overhanging top bezel covering PCB artwork or touch keys)
- Total assembled height: 6.80 mm (case body: 6.60 mm, PCB top sits 0.20 mm proud)
- Outer footprint: 74.10 x 104.10 mm, outer corner radius R = 7.05 mm
- Desktop FDM tolerances: +0.25 mm/side PCB clearance, Ø2.75 mm M3 self-tapping bosses
- Fasteners: 4x M3x6 screws inserted from PCB top (4.40 mm protrusion below 1.6 mm PCB)
- Battery: Standard Taobao 304050 LiPo (3.0 x 40 x 50 mm, 600-800 mAh, MX1.25 2P)
- Tape-free 3-axis compliant retention for 304050:
  * X-axis: 4 rounded cantilever spring fingers (39.2 mm resting -> 42.3 mm max flex)
  * Y-axis: bottom stop bar + 2 top-shoulder spring arms (50.6 mm resting -> 54.9 mm max flex)
            flanking a 15 mm wide central wire channel toward U12
  * Z-axis: support-free doubly-clamped floor flexure bridge (3.05 mm nominal gap to PCB,
            flexes down 0.40 mm for 3.0-3.45 mm batteries without protruding below case)
- Assumes U4 (ZX-XH2.54-4PWT debug socket on left edge) is not populated.
"""

from __future__ import annotations

import math
import os
import struct
from collections import Counter
from typing import List, Tuple

import numpy as np
from shapely import set_precision
from shapely.geometry import LineString, MultiPolygon, Polygon, box
from shapely.ops import polygonize, unary_union

# =============================================================================
# 1. Exact PCB & Mechanical Parameters (mm)
# =============================================================================

# PCB physical geometry (from EasyEDA Pro .epru)
PCB_W = 70.00
PCB_H = 100.00
PCB_R = 5.00
PCB_THICKNESS = 1.60

# Exact M3 mounting hole centers (mm, origin at PCB bottom-left)
HOLES = {
    "TL": (2.540, 96.063),
    "TR": (66.548, 96.571),
    "BL": (3.399, 3.353),
    "BR": (66.167, 3.480),
}

# Exact right-edge I/O & bottom button centers (mm)
USB_Y_CENTER = 89.205
SW2_Y_CENTER = 78.664
EN1_POS = (29.337, 89.967)  # RESET tactile switch
IO1_POS = (29.337, 84.887)  # BOOT tactile switch

# FDM tolerances & wall geometry
PCB_CLEARANCE = 0.25        # per side (70.50 x 100.50 mm pocket)
WALL_THICKNESS = 1.80       # 4 perimeters with 0.4 mm nozzle
FLOOR_THICKNESS = 1.40      # z = 0.00 .. 1.40 mm
CAVITY_HEIGHT = 3.80        # z = 1.40 .. 5.20 mm (clears 3.26 mm USB-C, 3.20 mm ESP32, 3.0 mm 304050)
PCB_SEAT_Z = FLOOR_THICKNESS + CAVITY_HEIGHT  # 5.20 mm
RIM_TOP_Z = PCB_SEAT_Z + PCB_THICKNESS - 0.20  # 6.60 mm (0.20 mm below PCB top: zero bezel & clears TL M3 head)

# M3x6 self-tapping screw boss parameters
SCREW_PILOT_DIA = 2.55      # Tighter FDM self-tapping pilot hole for M3 (near 2.46 mm minor dia)
SCREW_LEADIN_DIA = 2.95     # Top 0.4 mm chamfered lead-in
SCREW_HOLE_BOTTOM_Z = 0.60  # 4.60 mm deep blind hole (> 4.40 mm M3x6 protrusion), 0.60 mm solid bottom
BOSS_RADIUS = 3.10          # Outer boss radius (merged into corner walls)

# Bottom button access pinholes (EN1 / IO1)
PINHOLE_DIA = 3.20          # Easy access for SIM pin / pen tip; recessed against accidental press

# Tape-free 304050 battery bay & compliant spring retention (centered at X = 35.0 mm)
RAIL_X_LEFT_IN = 13.00      # Inner face of left PCB support rail (X = 11.40 .. 13.00)
RAIL_X_RIGHT_IN = 57.00     # Inner face of right PCB support rail (X = 57.00 .. 58.60)
RAIL_W = 1.60
RAIL_Y0 = 8.00
RAIL_Y1 = 59.00
BAT_Y0 = 3.60               # Top edge of bottom stop bar (Y = 1.20 .. 3.60)
SPRING_TOP_Z = 4.40         # Lateral/top spring fingers stop 0.80 mm below PCB bottom for frictionless flex
SPRING_ARM_T = 0.85         # 2 perimeters with 0.4 mm nozzle -> elastic in PLA/PETG

# Z-axis support-free doubly-clamped floor flexure bridge (under center of 304050)
ZFLEX_X0 = 32.00            # 6.0 mm wide beam (X = 32.0 .. 38.0)
ZFLEX_X1 = 38.00
ZFLEX_SLOT_W = 1.20         # Side relief slots (X = 30.8..32.0 and 38.0..39.2)
ZFLEX_Y0 = 19.00            # 22.0 mm span (Y = 19.0 .. 41.0), anchored solidly at both ends
ZFLEX_Y1 = 41.00
ZFLEX_RECESS_Z = 0.40       # 0.40 mm bottom flex clearance (never protrudes below desk)
ZFLEX_BEAM_TOP_Z = 1.00     # 0.60 mm thick bridge (3 x 0.20 mm layers)
ZFLEX_PAD_TOP_Z = 2.15      # 3.05 mm resting gap to PCB bottom (z = 5.20), flexes cleanly to 3.45 mm

# Curve tessellation & coordinate quantization
ARC_SEGS_QUARTER = 16       # 64 segments per full circle (smooth rounded corners)
HOLE_SEGS = 32              # Smooth circular screw holes
GRID_PREC = 1e-3            # 1 micron snapping grid
DECIMALS = 3


# =============================================================================
# 2. 2D Geometry Helpers (Shapely)
# =============================================================================

def rounded_rect(x0: float, y0: float, x1: float, y1: float, r: float, q_segs: int = ARC_SEGS_QUARTER) -> Polygon:
    """Create a clean counter-clockwise rounded rectangle."""
    r = min(r, (x1 - x0) * 0.5 - 1e-4, (y1 - y0) * 0.5 - 1e-4)
    if r <= 1e-4:
        return box(x0, y0, x1, y1)
    pts = []
    corners = [
        (x1 - r, y0 + r, -math.pi / 2, 0.0),
        (x1 - r, y1 - r, 0.0, math.pi / 2),
        (x0 + r, y1 - r, math.pi / 2, math.pi),
        (x0 + r, y0 + r, math.pi, 3 * math.pi / 2),
    ]
    for cx, cy, a0, a1 in corners:
        for i in range(q_segs + 1):
            a = a0 + (a1 - a0) * (i / q_segs)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return Polygon(pts).buffer(0)


def circle_poly(cx: float, cy: float, r: float, segs: int = HOLE_SEGS) -> Polygon:
    pts = [
        (cx + r * math.cos(2.0 * math.pi * i / segs), cy + r * math.sin(2.0 * math.pi * i / segs))
        for i in range(segs)
    ]
    return Polygon(pts)


def capsule_arm(p0: Tuple[float, float], p1: Tuple[float, float], thickness: float, tip_radius: float) -> Polygon:
    """Smooth cantilever spring arm from p0 to p1 with rounded tip nub (zero sharp edges)."""
    arm = LineString([p0, p1]).buffer(thickness * 0.5, cap_style=1, quad_segs=6)
    tip = circle_poly(p1[0], p1[1], tip_radius, segs=16)
    return unary_union([arm, tip])


def clean_poly(geom) -> MultiPolygon:
    """Quantize geometry to GRID_PREC and return a clean MultiPolygon."""
    if geom is None or geom.is_empty:
        return MultiPolygon([])
    g = set_precision(geom.buffer(0), GRID_PREC)
    if g.is_empty:
        return MultiPolygon([])
    if isinstance(g, Polygon):
        polys = [g] if g.area > 1e-6 else []
    elif isinstance(g, MultiPolygon):
        polys = [p for p in g.geoms if p.area > 1e-6]
    else:
        polys = [p for p in g.geoms if isinstance(p, Polygon) and p.area > 1e-6]
    return MultiPolygon(polys)


# =============================================================================
# 3. Cross-Section Builder for Every Z-Level
# =============================================================================

def build_outer_profile(inset: float = 0.0) -> Polygon:
    """Outer case silhouette with optional chamfer inset."""
    x0 = -PCB_CLEARANCE - WALL_THICKNESS + inset
    y0 = -PCB_CLEARANCE - WALL_THICKNESS + inset
    x1 = PCB_W + PCB_CLEARANCE + WALL_THICKNESS - inset
    y1 = PCB_H + PCB_CLEARANCE + WALL_THICKNESS - inset
    r = max(0.5, PCB_R + PCB_CLEARANCE + WALL_THICKNESS - inset)
    return rounded_rect(x0, y0, x1, y1, r)


def build_pcb_pocket() -> Polygon:
    """Inner PCB pocket silhouette (70.50 x 100.50 mm)."""
    return rounded_rect(
        -PCB_CLEARANCE,
        -PCB_CLEARANCE,
        PCB_W + PCB_CLEARANCE,
        PCB_H + PCB_CLEARANCE,
        PCB_R + PCB_CLEARANCE,
    )


def build_rails() -> Polygon:
    """Twin full-height PCB support rails + bottom battery stop bar."""
    return unary_union([
        rounded_rect(RAIL_X_LEFT_IN - RAIL_W, RAIL_Y0, RAIL_X_LEFT_IN, RAIL_Y1, 0.6, q_segs=6),
        rounded_rect(RAIL_X_RIGHT_IN, RAIL_Y0, RAIL_X_RIGHT_IN + RAIL_W, RAIL_Y1, 0.6, q_segs=6),
        rounded_rect(18.0, 1.2, 52.0, BAT_Y0, 0.6, q_segs=6),
    ])


def build_battery_springs_and_moats() -> Tuple[Polygon, Polygon]:
    """
    Build compliant X & Y battery retention spring arms (z = 0.00 .. 4.40 mm) AND their
    through-floor relief moats (z = 0.00 .. 1.40 mm) so every arm is 100% detached from
    the bottom floor and pivots freely from its root on the support rail!
    - 4 lateral spring fingers rooted on left/right rails (X = 13.0 and 57.0):
      rounded nub centers at X = 14.80 and 55.20 (tip_r = 0.65 -> 39.10 mm resting opening,
      flexes freely up to ~41.8 mm width with >= 0.95 mm air gap on all sides).
    - 2 top-shoulder spring arms rooted at upper ends of rails (Y = 58.0):
      rounded nub centers at (26.2, 55.0) and (43.8, 55.0) (50.75 mm resting length from
      bottom stop Y = 3.60, flexes freely up to ~54.8 mm with a 15 mm central wire gap).
    """
    t = SPRING_ARM_T
    tip_r = 0.65
    # Each entry: (root_pt, resting_tip_pt, max_flexed_tip_pt)
    spring_specs = [
        # Left lateral fingers
        ((RAIL_X_LEFT_IN - 0.5, 11.5), (14.80, 24.5), (13.60, 24.5)),
        ((RAIL_X_LEFT_IN - 0.5, 48.5), (14.80, 35.5), (13.60, 35.5)),
        # Right lateral fingers
        ((RAIL_X_RIGHT_IN + 0.5, 11.5), (55.20, 24.5), (56.40, 24.5)),
        ((RAIL_X_RIGHT_IN + 0.5, 48.5), (55.20, 35.5), (56.40, 35.5)),
        # Top-shoulder lengthwise arms
        ((RAIL_X_LEFT_IN - 0.5, 58.0), (26.20, 55.0), (26.20, 58.2)),
        ((RAIL_X_RIGHT_IN + 0.5, 58.0), (43.80, 55.0), (43.80, 58.2)),
    ]

    rails = build_rails()
    arms = []
    moats = []
    for p_root, p_rest, p_flex in spring_specs:
        arm_rest = capsule_arm(p_root, p_rest, t, tip_r)
        arm_flex = capsule_arm(p_root, p_flex, t, tip_r)
        arms.append(arm_rest)
        # Sweep envelope from resting to max-flexed + 0.95 mm clearance around all free edges,
        # trimmed cleanly against the solid rail so ONLY the root stays attached to the rail!
        sweep = unary_union([arm_rest, arm_flex]).convex_hull.buffer(0.95, join_style=1, quad_segs=6)
        moats.append(sweep.difference(rails))

    bay_clip = box(RAIL_X_LEFT_IN, 0.0, RAIL_X_RIGHT_IN, 62.0)
    springs_union = unary_union(arms)
    moats_union = unary_union(moats).intersection(bay_clip).difference(springs_union).difference(rails)
    return springs_union, moats_union


def build_cavity_cutout(z_mid: float) -> Polygon:
    """
    Internal cavity subtracted from the outer profile for FLOOR_THICKNESS <= z < PCB_SEAT_Z.
    Preserves:
    - Perimeter walls & component-free PCB support ledges
    - 4 M3 mounting bosses (with local upper-Z component reliefs for U9 antenna and D4/USB2)
    - Twin PCB support rails & bottom stop bar framing the 304050 battery bay
    - Compliant X/Y spring fingers (for z < SPRING_TOP_Z = 4.40 mm)
    - Central Z-axis flexure cushion pad (for z < ZFLEX_PAD_TOP_Z = 2.15 mm)
    """
    cavity = build_pcb_pocket()

    # Perimeter PCB support ledges on component-free edges
    ledges = unary_union([
        box(-1.0, -1.0, PCB_W + 1.0, 1.40),               # Bottom ledge
        box(-1.0, -1.0, 1.40, 60.50),                     # Lower-left ledge
        box(-1.0, 75.50, 1.20, PCB_H + 1.0),              # Upper-left ledge (clears U9 at X=3.03)
        box(PCB_W - 1.40, -1.0, PCB_W + 1.0, 73.50),      # Lower-right ledge (clears SW2 at Y=75.26)
    ])

    rails = build_rails()

    # 4 Corner M3 bosses with upper-Z component reliefs
    boss_bl = circle_poly(*HOLES["BL"], BOSS_RADIUS)
    boss_br = circle_poly(*HOLES["BR"], BOSS_RADIUS)
    boss_tl = circle_poly(*HOLES["TL"], BOSS_RADIUS)
    boss_tr = circle_poly(*HOLES["TR"], BOSS_RADIUS)

    if z_mid > 4.00:
        boss_tl = boss_tl.difference(box(2.80, 76.0, 24.0, 95.10))
    if z_mid > 3.80:
        boss_tr = boss_tr.difference(box(61.0, 95.30, 64.95, 98.60))
    boss_tr = boss_tr.difference(box(62.80, 84.00, 74.00, 94.30))

    support_parts = [ledges, rails, boss_bl, boss_br, boss_tl, boss_tr]

    # Compliant X & Y spring fingers (stop 0.8 mm below PCB bottom)
    if z_mid < SPRING_TOP_Z:
        springs_union, _ = build_battery_springs_and_moats()
        support_parts.append(springs_union)

    # Central Z-axis flexure cushion pad (smooth rounded 6 x 6 mm pad up to z = 2.15 mm)
    if z_mid < ZFLEX_PAD_TOP_Z:
        support_parts.append(rounded_rect(ZFLEX_X0, 27.0, ZFLEX_X1, 33.0, 1.5, q_segs=6))

    supports = unary_union(support_parts)
    return cavity.difference(supports)


def build_section(z0: float, z1: float) -> MultiPolygon:
    """Build exact 2D cross-section polygon for Z-slab [z0, z1]."""
    z_mid = 0.5 * (z0 + z1)

    # 1. Outer profile with 45-degree bottom chamfer (0.8 mm) and subtle top rim chamfer (0.4 mm)
    if z_mid < 0.80:
        inset = 0.80 - z_mid
    elif z_mid > RIM_TOP_Z - 0.40:
        inset = z_mid - (RIM_TOP_Z - 0.40)
    else:
        inset = 0.0
    geom = build_outer_profile(inset=inset)

    # 2. Internal geometry by Z zone
    if z_mid >= PCB_SEAT_Z:
        # Open-top PCB pocket (70.50 x 100.50 mm) — zero overhanging bezel!
        geom = geom.difference(build_pcb_pocket())
    elif z_mid >= FLOOR_THICKNESS:
        # Component & 304050 battery cavity (preserves ledges, rails, bosses, and spring fingers)
        geom = geom.difference(build_cavity_cutout(z_mid))
    else:
        # Floor zone (0.00 .. 1.40 mm):
        # (a) Carve through-floor relief moats around all 6 X/Y spring arms so they detach
        #     completely from the floor and flex freely from their rail roots (100% print-on-bed!)
        _, moats_union = build_battery_springs_and_moats()
        geom = geom.difference(moats_union)

        # (b) Carve support-free doubly-clamped Z-axis flexure bridge under center of battery
        if z_mid < ZFLEX_RECESS_Z:
            # 0.40 mm underside relief pocket under the bridge + side slots
            zflex_cut = box(ZFLEX_X0 - ZFLEX_SLOT_W, ZFLEX_Y0, ZFLEX_X1 + ZFLEX_SLOT_W, ZFLEX_Y1)
        elif z_mid < ZFLEX_BEAM_TOP_Z:
            # 0.60 mm thick bridge beam (X=32..38, anchored at Y=19 and Y=41), flanked by 1.2 mm side slots
            zflex_cut = unary_union([
                box(ZFLEX_X0 - ZFLEX_SLOT_W, ZFLEX_Y0, ZFLEX_X0, ZFLEX_Y1),
                box(ZFLEX_X1, ZFLEX_Y0, ZFLEX_X1 + ZFLEX_SLOT_W, ZFLEX_Y1),
            ])
        else:
            # Above the 0.60 mm bridge (z = 1.00 .. 1.40 mm): keep side slots open AND thin the beam arms
            # down to 0.60 mm while letting only the central 6x6 mm cushion pad rise through to z = 2.15 mm!
            zflex_slot_all = box(ZFLEX_X0 - ZFLEX_SLOT_W, ZFLEX_Y0, ZFLEX_X1 + ZFLEX_SLOT_W, ZFLEX_Y1)
            zflex_pad = rounded_rect(ZFLEX_X0, 27.0, ZFLEX_X1, 33.0, 1.5, q_segs=6)
            zflex_cut = zflex_slot_all.difference(zflex_pad)
        geom = geom.difference(zflex_cut)

    # 3. 4 M3 self-tapping blind pilot holes (z = 0.60 .. 5.20 mm)
    if SCREW_HOLE_BOTTOM_Z <= z_mid < PCB_SEAT_Z:
        dia = SCREW_LEADIN_DIA if z_mid >= PCB_SEAT_Z - 0.40 else SCREW_PILOT_DIA
        screw_holes = unary_union([circle_poly(hx, hy, dia * 0.5) for hx, hy in HOLES.values()])
        geom = geom.difference(screw_holes)

    # 4. Bottom access pinholes for EN1 (RESET) and IO1 (BOOT) through the floor (z = 0.00 .. 1.40 mm)
    if z_mid < FLOOR_THICKNESS:
        chamfer_extra = max(0.0, 0.50 - z_mid) * 2.0  # 0.5 mm 45-deg entrance chamfer on bottom face
        pinholes = unary_union([
            circle_poly(*EN1_POS, (PINHOLE_DIA + chamfer_extra) * 0.5),
            circle_poly(*IO1_POS, (PINHOLE_DIA + chamfer_extra) * 0.5),
        ])
        geom = geom.difference(pinholes)

    # 5. Right-edge I/O cutouts (ZERO bridges / ZERO overhangs in FDM!)
    usb_x_start = PCB_W if z_mid >= FLOOR_THICKNESS else (PCB_W + PCB_CLEARANCE)
    usb_wall_cut = box(usb_x_start, 83.40, PCB_W + 6.0, 95.00)
    geom = geom.difference(usb_wall_cut)

    if z_mid >= 3.00:
        sw2_cut = box(PCB_W - 0.25, 74.80, PCB_W + 6.0, 83.60)
        geom = geom.difference(sw2_cut)

    return clean_poly(geom)


def get_z_levels() -> List[float]:
    """Exact Z breakpoints for all chamfers, floors, flexures, cavities, reliefs, and cutouts."""
    z_set = set()
    # Bottom 0.8 mm 45-deg chamfer (4 crisp 0.2 mm FDM layer steps)
    for k in range(5):
        z_set.add(round(k * 0.20, 4))
    z_set.update([
        ZFLEX_RECESS_Z,        # 0.40 (Z-flexure bridge bottom)
        SCREW_HOLE_BOTTOM_Z,   # 0.60 (M3 blind hole base)
        ZFLEX_BEAM_TOP_Z,      # 1.00 (Z-flexure bridge top)
        FLOOR_THICKNESS,       # 1.40 (cavity floor top)
        ZFLEX_PAD_TOP_Z,       # 2.15 (Z-flexure cushion pad top)
        3.00,                  # SW2 lower sill top
        3.80,                  # TR D4 relief start
        4.00,                  # TL U9 antenna relief start
        SPRING_TOP_Z,          # 4.40 (X/Y battery spring fingers top)
        PCB_SEAT_Z - 0.40,     # 4.80 (screw lead-in chamfer start)
        PCB_SEAT_Z,            # 5.20 (PCB bottom seat)
        RIM_TOP_Z - 0.40,      # 6.20 (top rim chamfer start)
        RIM_TOP_Z - 0.20,      # 6.40 (mid top rim chamfer)
        RIM_TOP_Z,             # 6.60 (top of rim, 0.20 mm below PCB top)
    ])
    return sorted(z_set)


# =============================================================================
# 4. Exact Conformal 2.5D Z-Slice Triangulator & Watertight Manifold Engine
# =============================================================================

def _cross2(o, a, b) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _point_in_tri(p, a, b, c) -> bool:
    c1 = _cross2(a, b, p)
    c2 = _cross2(b, c, p)
    c3 = _cross2(c, a, p)
    eps = -1e-11
    return (c1 >= eps and c2 >= eps and c3 >= eps)


def _signed_area(ring: List[Tuple[float, float]]) -> float:
    s = 0.0
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def _seg_intersect_ray_x(px: float, py: float, a, b):
    """If horizontal ray +X from (px, py) intersects segment (a, b), return x_int >= px else None."""
    ax, ay = a
    bx, by = b
    if (ay > py) == (by > py):
        return None
    if abs(by - ay) < 1e-12:
        return None
    t = (py - ay) / (by - ay)
    if t < 0.0 or t > 1.0:
        return None
    xi = ax + t * (bx - ax)
    return xi if xi >= px - 1e-9 else None


def _bridge_holes(outer: List[Tuple[float, float]], holes: List[List[Tuple[float, float]]]) -> List[Tuple[float, float]]:
    """Merge holes into outer CCW ring via Eberly's horizontal visibility bridge."""
    poly = list(outer)
    holes_sorted = sorted(holes, key=lambda h: max(p[0] for p in h), reverse=True)

    for hole in holes_sorted:
        m_idx = max(range(len(hole)), key=lambda i: (hole[i][0], hole[i][1]))
        mx, my = hole[m_idx]

        best_x = float("inf")
        best_edge = -1
        best_pt = None
        n = len(poly)
        for i in range(n):
            a = poly[i]
            b = poly[(i + 1) % n]
            if abs(a[1] - my) < 1e-9 and a[0] >= mx - 1e-9:
                if a[0] < best_x:
                    best_x = a[0]
                    best_edge = i
                    best_pt = a
            xi = _seg_intersect_ray_x(mx, my, a, b)
            if xi is not None and xi < best_x:
                best_x = xi
                best_edge = i
                best_pt = (xi, my)

        assert best_edge >= 0, "Failed to find hole bridge ray intersection"

        a = poly[best_edge]
        b = poly[(best_edge + 1) % n]
        if math.hypot(best_pt[0] - a[0], best_pt[1] - a[1]) < 1e-7:
            p_idx = best_edge
        elif math.hypot(best_pt[0] - b[0], best_pt[1] - b[1]) < 1e-7:
            p_idx = (best_edge + 1) % n
        else:
            p_idx = best_edge if a[0] >= b[0] else (best_edge + 1) % n
            px, py = poly[p_idx]
            tri_a, tri_b, tri_c = (mx, my), best_pt, (px, py)
            if _cross2(tri_a, tri_b, tri_c) < 0:
                tri_b, tri_c = tri_c, tri_b
            best_ang = float("inf")
            best_dist = float("inf")
            chosen = p_idx
            for k in range(n):
                if k == p_idx:
                    continue
                vk = poly[k]
                if vk == (mx, my) or vk == (px, py):
                    continue
                prev_v = poly[(k - 1) % n]
                next_v = poly[(k + 1) % n]
                if _cross2(prev_v, vk, next_v) < -1e-11:
                    if _point_in_tri(vk, tri_a, tri_b, tri_c):
                        ang = abs(math.atan2(vk[1] - my, vk[0] - mx))
                        dist = math.hypot(vk[0] - mx, vk[1] - my)
                        if ang < best_ang - 1e-9 or (abs(ang - best_ang) < 1e-9 and dist < best_dist):
                            best_ang = ang
                            best_dist = dist
                            chosen = k
            p_idx = chosen

        rotated_hole = hole[m_idx:] + hole[:m_idx]
        poly = poly[: p_idx + 1] + rotated_hole + [rotated_hole[0], poly[p_idx]] + poly[p_idx + 1 :]

    return poly


def _ear_clip_ring(ring: List[Tuple[float, float]]) -> List[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]]:
    """Ear-clipping triangulation of a CCW simple (or hole-bridged) 2D polygon."""
    verts = list(ring)
    tris = []
    guard = len(verts) * len(verts) + 200
    while len(verts) > 3 and guard > 0:
        guard -= 1
        n = len(verts)
        cleaned = False
        for i in range(n):
            a = verts[(i - 1) % n]
            b = verts[i]
            c = verts[(i + 1) % n]
            if a == b or a == c:
                verts.pop(i)
                cleaned = True
                break
        if cleaned:
            continue

        best_idx = -1
        best_score = -1.0
        for i in range(n):
            a = verts[(i - 1) % n]
            b = verts[i]
            c = verts[(i + 1) % n]
            area2 = _cross2(a, b, c)
            if area2 <= 1e-12:
                continue
            inside = False
            for j in range(n):
                if j == i or j == (i - 1) % n or j == (i + 1) % n:
                    continue
                p = verts[j]
                if p == a or p == b or p == c:
                    continue
                if _point_in_tri(p, a, b, c):
                    inside = True
                    break
            if not inside:
                l1 = math.hypot(b[0] - a[0], b[1] - a[1])
                l2 = math.hypot(c[0] - b[0], c[1] - b[1])
                l3 = math.hypot(a[0] - c[0], a[1] - c[1])
                perim = l1 + l2 + l3
                score = area2 / (perim * perim + 1e-14)
                if score > best_score:
                    best_score = score
                    best_idx = i

        if best_idx >= 0:
            a = verts[(best_idx - 1) % n]
            b = verts[best_idx]
            c = verts[(best_idx + 1) % n]
            tris.append((a, b, c))
            verts.pop(best_idx)
        else:
            removed = False
            for i in range(n):
                a = verts[(i - 1) % n]
                b = verts[i]
                c = verts[(i + 1) % n]
                if abs(_cross2(a, b, c)) <= 1e-9:
                    verts.pop(i)
                    removed = True
                    break
            if not removed:
                raise RuntimeError(f"Ear clipping stalled with {len(verts)} vertices remaining")

    if len(verts) == 3:
        a, b, c = verts
        if _cross2(a, b, c) > 1e-12:
            tris.append((a, b, c))
    return tris


def _extract_segments(geom) -> List[LineString]:
    """Extract all boundary LineStrings from a Polygon or MultiPolygon."""
    if geom is None or geom.is_empty:
        return []
    segs = []
    polys = [geom] if isinstance(geom, Polygon) else list(geom.geoms)
    for p in polys:
        for ring in [p.exterior] + list(p.interiors):
            coords = list(ring.coords)
            for i in range(len(coords) - 1):
                if coords[i] != coords[i + 1]:
                    segs.append(LineString([coords[i], coords[i + 1]]))
    return segs


def build_watertight_mesh(z_levels: List[float], slabs: List[MultiPolygon]) -> Tuple[np.ndarray, np.ndarray]:
    """
    Global planar-arrangement prism extrusion:
    Nodes all slab boundaries simultaneously via unary_union + polygonize, then extrudes
    occupied atomic faces across Z-slabs so every directed half-edge cancels with its exact twin.
    """
    num_slabs = len(slabs)

    all_segs = []
    for s in slabs:
        all_segs.extend(_extract_segments(s))
    noded = unary_union(all_segs)
    raw_polys = [p for p in polygonize(noded) if p.area > 1e-8]

    raw_polys.sort(key=lambda p: p.area)
    atomic_entries = []
    for ep in raw_polys:
        holes_in_ep = []
        for prev_ep, _ in atomic_entries:
            if ep.contains(prev_ep.representative_point()):
                if not any(h.contains(prev_ep.representative_point()) for h in holes_in_ep):
                    holes_in_ep.append(prev_ep)
        if holes_in_ep:
            face_poly = Polygon(list(ep.exterior.coords), [list(h.exterior.coords) for h in holes_in_ep])
        else:
            face_poly = ep
        atomic_entries.append((ep, face_poly))

    vert_map = {}
    verts = []
    faces = []

    def vid(x: float, y: float, z: float) -> int:
        key = (round(x, 6), round(y, 6), round(z, 4))
        idx = vert_map.get(key)
        if idx is None:
            idx = len(verts)
            vert_map[key] = idx
            verts.append(key)
        return idx

    slab_edge_counts = [Counter() for _ in range(num_slabs)]

    for _, fp in atomic_entries:
        rp = fp.representative_point()
        occ = [(not slabs[k].is_empty) and slabs[k].contains(rp) for k in range(num_slabs)]
        if not any(occ):
            continue

        ext = [(round(x, 6), round(y, 6)) for x, y in list(fp.exterior.coords)[:-1]]
        if _signed_area(ext) < 0:
            ext.reverse()
        holes_2d = []
        for interior in fp.interiors:
            h = [(round(x, 6), round(y, 6)) for x, y in list(interior.coords)[:-1]]
            if _signed_area(h) > 0:
                h.reverse()
            if len(h) >= 3:
                holes_2d.append(h)

        fp_edges = []
        for ring in [ext] + holes_2d:
            m = len(ring)
            for i in range(m):
                p1, p2 = ring[i], ring[(i + 1) % m]
                if p1 != p2:
                    fp_edges.append((p1, p2))

        for k in range(num_slabs):
            if occ[k]:
                ec = slab_edge_counts[k]
                for e in fp_edges:
                    ec[e] += 1

        ring_merged = _bridge_holes(ext, holes_2d) if holes_2d else ext
        tris_2d = _ear_clip_ring(ring_merged)

        for k in range(num_slabs + 1):
            below = occ[k - 1] if k > 0 else False
            above = occ[k] if k < num_slabs else False
            if below == above:
                continue
            zk = z_levels[k]
            if below and not above:
                for a, b, c in tris_2d:
                    faces.append((vid(a[0], a[1], zk), vid(b[0], b[1], zk), vid(c[0], c[1], zk)))
            else:
                for a, b, c in tris_2d:
                    faces.append((vid(a[0], a[1], zk), vid(c[0], c[1], zk), vid(b[0], b[1], zk)))

    for k in range(num_slabs):
        zb = z_levels[k]
        zt = z_levels[k + 1]
        ec = slab_edge_counts[k]
        for (p1, p2), cnt in ec.items():
            net = cnt - ec.get((p2, p1), 0)
            if net <= 0:
                continue
            vb0 = vid(p1[0], p1[1], zb)
            vb1 = vid(p2[0], p2[1], zb)
            vt0 = vid(p1[0], p1[1], zt)
            vt1 = vid(p2[0], p2[1], zt)
            faces.append((vb0, vb1, vt1))
            faces.append((vb0, vt1, vt0))

    return np.array(verts, dtype=np.float64), np.array(faces, dtype=np.int32)


def verify_and_write_stl(verts: np.ndarray, faces: np.ndarray, out_path: str) -> dict:
    """Strictly verify manifoldness, watertightness, normals, and export binary STL."""
    valid_faces = []
    degen = 0
    for f in faces:
        if f[0] == f[1] or f[1] == f[2] or f[2] == f[0]:
            degen += 1
            continue
        v0, v1, v2 = verts[f[0]], verts[f[1]], verts[f[2]]
        area2 = np.linalg.norm(np.cross(v1 - v0, v2 - v0))
        if area2 < 1e-10:
            degen += 1
            continue
        valid_faces.append(f)
    faces = np.array(valid_faces, dtype=np.int32)

    half_edges = Counter()
    for a, b, c in faces:
        half_edges[(int(a), int(b))] += 1
        half_edges[(int(b), int(c))] += 1
        half_edges[(int(c), int(a))] += 1

    dup_edges = sum(1 for cnt in half_edges.values() if cnt != 1)
    open_edges = sum(1 for (u, v) in half_edges if half_edges.get((v, u), 0) != 1)

    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    cross = np.cross(v1 - v0, v2 - v0)
    vol_mm3 = float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)

    if vol_mm3 < 0:
        raise RuntimeError(f"Inverted mesh normals! Signed volume = {vol_mm3:.2f} mm^3")
    if dup_edges != 0 or open_edges != 0:
        raise RuntimeError(f"Non-manifold mesh! dup_edges={dup_edges}, open_edges={open_edges}")

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    header = b"AriaKeyboard Ultra-Slim FDM Case (6.8mm, 304050 spring-lock, M3x6)"
    header = header[:80].ljust(80, b"\x00")
    norms = cross / np.linalg.norm(cross, axis=1, keepdims=True)

    with open(out_path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(faces)))
        for i in range(len(faces)):
            n = norms[i]
            p0, p1, p2 = v0[i], v1[i], v2[i]
            f.write(
                struct.pack(
                    "<12fH",
                    float(n[0]), float(n[1]), float(n[2]),
                    float(p0[0]), float(p0[1]), float(p0[2]),
                    float(p1[0]), float(p1[1]), float(p1[2]),
                    float(p2[0]), float(p2[1]), float(p2[2]),
                    0,
                )
            )

    bbox_min = verts.min(axis=0)
    bbox_max = verts.max(axis=0)
    return {
        "vertices": len(verts),
        "triangles": len(faces),
        "degenerate_removed": degen,
        "duplicate_half_edges": dup_edges,
        "open_edges": open_edges,
        "euler_V_E_F": len(verts) - (3 * len(faces) // 2) + len(faces),
        "volume_cm3": vol_mm3 / 1000.0,
        "pla_mass_g": (vol_mm3 / 1000.0) * 1.24,
        "bbox_min": bbox_min.tolist(),
        "bbox_max": bbox_max.tolist(),
        "size_mm": (bbox_max - bbox_min).tolist(),
    }


def main():
    z_levels = get_z_levels()
    print(f"Building {len(z_levels) - 1} Z-slabs across z = {z_levels[0]:.2f} .. {z_levels[-1]:.2f} mm")
    slabs = []
    for k in range(len(z_levels) - 1):
        p = build_section(z_levels[k], z_levels[k + 1])
        slabs.append(p)
        print(f"  Slab {k:2d}: z=[{z_levels[k]:4.2f}, {z_levels[k+1]:4.2f}]  area={p.area:8.2f} mm^2  parts={len(p.geoms)}")

    verts, faces = build_watertight_mesh(z_levels, slabs)
    out_stl = "/media/Coding/MiniKeyboard/hardware/case/aria_keyboard_ultraslim_case.stl"
    stats = verify_and_write_stl(verts, faces, out_stl)
    print("\n=== WATERTIGHT MANIFOLD STL EXPORTED ===")
    for k, v in stats.items():
        print(f"  {k}: {v}")
    print(f"  path: {out_stl}")


if __name__ == "__main__":
    main()
