#!/usr/bin/env python3
"""
Zero-Gap 3-Jaw Circular Gripper v11 (hackathon build, M3 <= 25 mm only).
Drive train (rigid, no adapter): MG995 spline -> 25T aluminium disc horn (dia 20, 4x M3 tapped on dia 14)
  -> 4x M3x6 from under the cam into the horn -> ONE 3 mm laser cam -> 3 carrier pins -> 3 jaws.
  The cam is located by the servo shaft only (no second pivot = no over-constraint / binding).
  Horn screw heads spin in a round pocket in the guide plate; cam runs 0.3 mm above the guide.
Frame: guide plate legs (45/165/285 deg) <- M3x12 down through the one-piece deck; deck pillars (60/180/300 deg)
  <- M3x12 down through the top plate. M3 threads go straight into 2.8 mm printed pilot holes. No inserts, no nut traps.
Every hole is round; the only non-round cuts are the jaw V-ways, the servo window, wire window and zip-tie slots.
Units mm, Z up, origin = guide-plate top face centre.
"""
import math
import numpy as np
from manifold3d import Manifold as M, CrossSection as CS
from shapely.geometry import Polygon, Point, LineString, box as sbox
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

SEG = 96
# ============================== PARAMETERS ==============================
CLR, FIT = 0.30, 0.15                    # sliding fit / located fit (per side)
M3, TAP = 3.4, 2.8                       # M3 clearance, M3 thread-forming pilot in printed plastic
K_CAM, TH_MAX, R_CLOSED = 19.0, 2.0, 18.0
R_OPEN = R_CLOSED + K_CAM*TH_MAX         # 56 -> 76 mm aperture
PLATE_R, PLATE_T = 78.0, 8.0
SHEET = 3.0                              # laser sheet thickness (MEASURE)
CAM_R, CAM_T, CAM_Z0 = 63.5, SHEET, 0.3  # ONE cam layer, 0.3 mm running gap above the guide plate
CAM_HOLE_D = 7.0                         # centre hole: horn centre screw head passes through
ACCESS_D = 6.5                           # screwdriver access through the guide plate
HORN_D, HORN_T, HORN_HUB_D = 20.0, 2.5, 9.0   # 25T aluminium disc horn (Robu / generic MG995 disc)
HORN_BOLT_R = 7.0                        # 4x M3 tapped holes on dia 14
HORN_SCREW_L = 6                         # M3x6 (supplied with the horn)
HEAD_POCKET_R, HEAD_POCKET_DEPTH = 10.5, 2.6   # round pocket in the guide for the spinning screw heads
Z_HORN = CAM_Z0 + CAM_T                  # 3.3 horn sits directly on the cam
HORN_STACK = 6.0                         # horn underside -> servo case face (MEASURE)
PIN_D = 6.0
PIN_TOP = CAM_Z0 + CAM_T - 0.3           # 3.0
CAR_W, STEM_W, CAR_X0, CAR_X1 = 16.0, 10.0, -6.0, 14.0
STEM_BOT = -22.0
BOLT_X, BOLT_Z = (-1.0, 9.0), -15.3
TIP_TOP, TIP_BOT, TIP_HW, TIP_X1 = -10.0, -74.0, 11.0, 16.3
TIP_BOT_HW, TIP_BOT_X1 = 3.0, -6.0
TIP_BOLT_L = 25
LEG_R, LEG_D = 70.5, 11.0
LEG_ANG = (45, 165, 285)                 # legs (guide plate -> deck)
PIL_ANG = (60, 180, 300)                 # pillars (deck -> top plate), offset so every screw head is reachable
SERVO_FACE_Z = Z_HORN + HORN_STACK       # 9.3
SERVO_TAB_DROP = 10.0                    # servo face -> underside of mounting tabs (MEASURE)
SD_T = 5.0
SD_TOP = SERVO_FACE_Z + SERVO_TAB_DROP   # 19.3
SD_Z0 = SD_TOP - SD_T                    # 14.3
SEAT = 1.5
LEG_TOP = SD_Z0 + SEAT                   # 15.8
SERVO_L, SERVO_W, SERVO_H, SERVO_SHAFT_OFF = 40.7, 19.7, 42.9, 10.2
SERVO_TAB_PITCH, SERVO_TAB_Y = 49.0, 5.0
SERVO_CLR = 0.3                          # servo window: this locates the cam, keep it snug
TOP_GAP = 1.5
TP_Z0 = SERVO_FACE_Z + SERVO_H + TOP_GAP # 53.7
TP_T = SHEET                             # ONE top plate layer
TP_Z1 = TP_Z0 + TP_T
PIL_OD = 11.0
DECK_BOLT_L, TOP_BOLT_L, SERVO_BOLT_L = 12, 12, 10
PB_L, PB_W, PB_T = 70.0, 50.0, 1.6
PB_X0, PB_Y0 = -43.0, 13.5
GS_L, GS_W, GS_T = 38.1, 25.4, 1.6
GS_X0, GS_Y0 = -9.0, -57.7
ARM_HOLES = [(sx*20, sy*20) for sx in (-1, 1) for sy in (-1, 1)]
CABLE_HOLE = (0.0, 42.0, 14.0)
WIRE_HOLE_R, WIRE_HOLE_D, WIRE_ANG = 70.0, 5.0, (30, 150, 270)
# ========================================================================
XC = -SERVO_SHAFT_OFF + SERVO_L/2
CHAMF = 0.6
LEG_FILLET, PIL_FILLET, PIN_FILLET = 1.5, 2.0, 1.0
CAR_TOP = -1.0
TIE_W, TIE_H = 4.0, 2.4
PB_X1, PB_Y1 = PB_X0 + PB_L, PB_Y0 + PB_W

def polar(r, a): return (r*math.cos(math.radians(a)), r*math.sin(math.radians(a)))
def ccw(pts): return [tuple(p) for p in list(orient(Polygon(pts), 1.0).exterior.coords)[:-1]]
def cyl(h, r, z0=0.0, x=0.0, y=0.0, seg=SEG): return M.cylinder(h, r, r, seg).translate([x, y, z0])
def box(x0, x1, y0, y1, z0, z1): return M.cube([x1-x0, y1-y0, z1-z0]).translate([x0, y0, z0])
def prism(pts, z0, z1): return CS([ccw(pts)]).extrude(z1-z0).translate([0, 0, z0])
def xz_prism(pts, y0, y1): return CS([ccw(pts)]).extrude(y1-y0).rotate([90, 0, 0]).translate([0, y1, 0])
def x_extrude_yz(pts, x0, x1): return CS([ccw(pts)]).extrude(x1-x0).transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])
def extrude_poly(poly, z0, z1):
    out = None
    for pg in ([poly] if poly.geom_type == "Polygon" else list(poly.geoms)):
        pg = orient(pg, 1.0)
        m = CS([list(pg.exterior.coords)[:-1]] + [list(i.coords)[:-1] for i in pg.interiors]).extrude(z1-z0).translate([0, 0, z0])
        out = m if out is None else out + m
    return out
def rotz(m, a): return m.rotate([0, 0, a])
def circ(x, y, d, res=48): return Point(x, y).buffer(d/2, resolution=res)
def rrect(x0, y0, x1, y1, r): return sbox(x0, y0, x1, y1).buffer(-r, join_style=2).buffer(r, resolution=16)
def stadium(x, y, w, h):
    r = min(w, h)/2; return LineString([(x, y - h/2 + r), (x, y + h/2 - r)]).buffer(r, resolution=16)
def fillet_ring(r0, F, z0, x=0.0, y=0.0):
    arc = [(r0 + F - F*math.sin(math.radians(a)), F - F*math.cos(math.radians(a))) for a in range(0, 91, 6)]
    pts = [(r0 - 0.01, 0), (r0 + F, 0)] + arc[1:] + [(r0 - 0.01, F)]
    return CS([ccw(pts)]).revolve(SEG).translate([x, y, z0])
def edge_chamfer_cyl(r, z_face, c, x=0.0, y=0.0, up=True):
    if up:
        return cyl(c + 0.02, r + 1, z_face - c, x, y) - M.cylinder(c + 0.02, r + 0.01, r - c - 0.01, SEG).translate([x, y, z_face - c])
    return cyl(c + 0.02, r + 1, z_face - 0.02, x, y) - M.cylinder(c + 0.02, r - c - 0.01, r + 0.01, SEG).translate([x, y, z_face - 0.02])

CH_HW, SL_HW = CAR_W/2 + CLR, STEM_W/2 + CLR
C_CH = CH_HW + 2.2
def channel_profile():
    zw, zs = -(C_CH - CH_HW), -(C_CH - SL_HW)
    return [(-CH_HW, 1), (-CH_HW, zw), (-SL_HW, zs), (-SL_HW, -PLATE_T-1), (SL_HW, -PLATE_T-1), (SL_HW, zs), (CH_HW, zw), (CH_HW, 1)]
def carrier_profile():
    hw, sw = CAR_W/2, STEM_W/2
    zw, zs = -(C_CH - hw), -(C_CH - sw)
    return [(-hw, CAR_TOP), (-hw, zw), (-sw, zs), (-sw, STEM_BOT), (sw, STEM_BOT), (sw, zs), (hw, zw), (hw, CAR_TOP)]

# =============================================================== PRINTED
def guide_plate():
    p = cyl(PLATE_T, PLATE_R, -PLATE_T)
    p -= cyl(HEAD_POCKET_DEPTH + 1, HEAD_POCKET_R, -HEAD_POCKET_DEPTH)       # horn-screw heads spin here
    p -= cyl(40, ACCESS_D/2, -PLATE_T-1)                                     # horn centre screw access
    ch = x_extrude_yz(channel_profile(), 11.7, R_OPEN + CAR_X1 + CLR)
    for a in (0, 120, 240): p -= rotz(ch, a)
    for a in LEG_ANG:
        x, y = polar(LEG_R, a)
        p += cyl(LEG_TOP, LEG_D/2, 0, x, y)
        p += fillet_ring(LEG_D/2, LEG_FILLET, 0, x, y) ^ cyl(LEG_FILLET + 1, PLATE_R - 1.0, -0.5)
        p -= edge_chamfer_cyl(LEG_D/2, LEG_TOP, 0.5, x, y)
        p -= cyl(10.0 + 0.01, TAP/2, LEG_TOP - 10.0, x, y, 48)              # M3 pilot, 10 deep
    for a in WIRE_ANG:
        p -= cyl(PLATE_T + 2, WIRE_HOLE_D/2 - 0.5, -PLATE_T - 1, *polar(WIRE_HOLE_R, a), 48)
    p -= edge_chamfer_cyl(PLATE_R, -PLATE_T, CHAMF, up=False)
    p -= edge_chamfer_cyl(PLATE_R, 0, 0.8)
    return p

def carrier():
    k = x_extrude_yz(carrier_profile(), CAR_X0, CAR_X1)
    hw, c = CAR_W/2, 0.5
    for sy in (-1, 1):
        k -= x_extrude_yz([(sy*(hw - c), CAR_TOP + 0.01), (sy*(hw + 1), CAR_TOP + 0.01), (sy*(hw + 1), CAR_TOP - c - 1)], CAR_X0 - 1, CAR_X1 + 1)
    for xe, sx in ((CAR_X0, -1), (CAR_X1, 1)):
        k -= xz_prism([(xe - sx*c, CAR_TOP + 0.01), (xe + sx*1, CAR_TOP + 0.01), (xe + sx*1, CAR_TOP - c - 1)], -hw - 1, hw + 1)
    k += cyl(PIN_TOP - CAR_TOP + 0.01, PIN_D/2, CAR_TOP - 0.01)
    k += fillet_ring(PIN_D/2, PIN_FILLET, CAR_TOP - 0.01)
    k -= edge_chamfer_cyl(PIN_D/2, PIN_TOP, 0.4)
    for bx in BOLT_X:
        k -= cyl(20, M3/2, 0, seg=48).rotate([90, 0, 0]).translate([bx, 10, BOLT_Z])
    c = CHAMF
    for sy in (-1, 1):
        k -= x_extrude_yz([(sy*(STEM_W/2 - c), STEM_BOT - 0.01), (sy*(STEM_W/2 + 1), STEM_BOT - 0.01), (sy*(STEM_W/2 + 1), STEM_BOT + c + 1)], CAR_X0 - 1, CAR_X1 + 1)
    return k

def tip():
    """Claw tip: solid. Only the stem pocket (0.15 side fit, stem end bears on the floor) and 2 round M3 holes."""
    t60 = math.tan(math.radians(60)); a = -R_CLOSED
    def plan(w, x1): xw = a + w/t60; return [(a, 0), (xw, -w), (x1, -w), (x1, w), (xw, w)]
    zc = STEM_BOT - 0.3 - 2.5
    upper = prism(plan(TIP_HW, TIP_X1), zc, TIP_TOP)
    lower = (prism(plan(TIP_HW, TIP_X1), zc - 0.01, zc) + prism(plan(TIP_BOT_HW, TIP_BOT_X1), TIP_BOT, TIP_BOT + 0.01)).hull()
    t = upper + lower
    t -= box(CAR_X0 - FIT, CAR_X1 + FIT, -(STEM_W/2 + FIT), STEM_W/2 + FIT, STEM_BOT, TIP_TOP + 1)
    for bx in BOLT_X:
        t -= cyl(2*TIP_HW + 2, M3/2, 0, seg=48).rotate([90, 0, 0]).translate([bx, TIP_HW + 1, BOLT_Z])
    c = CHAMF
    pl = Polygon(plan(TIP_HW, TIP_X1)); inset = pl.buffer(-c, join_style=2)
    clip = (prism(list(pl.exterior.coords)[:-1], TIP_TOP - c - 0.01, TIP_TOP - c) +
            prism(list(inset.exterior.coords)[:-1], TIP_TOP - 0.01, TIP_TOP + 0.5)).hull()
    clip += box(-60, 60, -60, 60, TIP_BOT - 5, TIP_TOP - c)
    return t ^ clip

def deck():
    """ONE printed part: 5 mm plate + 3 integral pillars. Bed face = underside."""
    d = cyl(SD_T, PLATE_R, SD_Z0)
    H = TP_Z0 - SD_TOP
    for a in PIL_ANG:
        x, y = polar(LEG_R, a)
        d += cyl(H + 0.01, PIL_OD/2, SD_TOP - 0.01, x, y)
        d += fillet_ring(PIL_OD/2, PIL_FILLET, SD_TOP - 0.01, x, y) ^ cyl(PIL_FILLET + 1, PLATE_R - 1.0, SD_TOP - 0.5)
        d -= edge_chamfer_cyl(PIL_OD/2, TP_Z0, 0.5, x, y)
        d -= cyl(10.0 + 0.01, TAP/2, TP_Z0 - 10.0, x, y, 48)                   # M3 pilot from the top, 10 deep
    for a in LEG_ANG:
        x, y = polar(LEG_R, a)
        d -= cyl(SD_T + 2, M3/2, SD_Z0 - 1, x, y, 48)                           # deck -> leg screw
        d -= cyl(SEAT + 0.01, LEG_D/2 + 0.2, SD_Z0 - 0.01, x, y)                # round seat over the leg top
    cut = [rrect(XC - SERVO_L/2 - SERVO_CLR, -SERVO_W/2 - SERVO_CLR, XC + SERVO_L/2 + SERVO_CLR, SERVO_W/2 + SERVO_CLR, 0.6)]
    def ties(x0, y0, L, W):
        return [stadium(xx, yy, TIE_H, TIE_W) for yy in (y0 + W*0.25, y0 + W*0.75) for xx in (x0 - 3.0, x0 + L + 3.0)]
    cut += ties(PB_X0, PB_Y0, PB_L, PB_W) + ties(GS_X0, GS_Y0, GS_L, GS_W)
    cut.append(rrect(PB_X0 + 10, PB_Y0 + 15, PB_X1 - 10, PB_Y1 - 15, 3.0))
    cut += [circ(*polar(WIRE_HOLE_R, a), WIRE_HOLE_D) for a in WIRE_ANG]
    d -= extrude_poly(unary_union(cut), SD_Z0 - 1, SD_TOP + 1)
    for s_ in (-1, 1):
        d -= cyl(SD_T + 2, TAP/2, SD_Z0 - 1, XC + s_*SERVO_TAB_PITCH/2, s_*SERVO_TAB_Y, 48)   # servo tab screws thread in
    d -= edge_chamfer_cyl(PLATE_R, SD_Z0, CHAMF, up=False)
    d -= edge_chamfer_cyl(PLATE_R, SD_TOP, 0.8)
    return d

# =============================================================== LASER (3 mm acrylic, one of each)
def cam2d():
    p = circ(0, 0, 2*CAM_R, 128)
    cut = [circ(0, 0, CAM_HOLE_D, 64)]
    for k in range(4): cut.append(circ(*polar(HORN_BOLT_R, 45 + 90*k), M3))
    for phi in (0, 120, 240):
        pts = [((R_OPEN - K_CAM*th)*math.cos(math.radians(phi) - th), (R_OPEN - K_CAM*th)*math.sin(math.radians(phi) - th))
               for th in np.linspace(-0.08, TH_MAX + 0.06, 240)]
        cut.append(LineString(pts).buffer(PIN_D/2 + CLR, resolution=24))
    return p.difference(unary_union(cut))
def top2d():
    p = circ(0, 0, 2*PLATE_R, 128)
    cut = [circ(*polar(LEG_R, a), M3) for a in PIL_ANG] + [circ(x, y, M3) for x, y in ARM_HOLES]
    cut.append(circ(*CABLE_HOLE[:2], CABLE_HOLE[2]))
    return p.difference(unary_union(cut))

LASER = {"L1_scroll_cam_3mm": (cam2d, CAM_T, CAM_Z0), "L2_top_arm_plate_3mm": (top2d, TP_T, TP_Z0)}
PRINTED = {"P1_bottom_guide_plate": guide_plate, "P2_jaw_carrier_x3": carrier, "P3_claw_tip_x3": tip,
           "P4_servo_deck_with_pillars": deck}
def laser_3d(n): fn, t, z0 = LASER[n]; return extrude_poly(fn(), z0, z0 + t)
def cam_3d(): return laser_3d("L1_scroll_cam_3mm")

# =============================================================== REFERENCE / HARDWARE
def servo_ref():
    z = SERVO_FACE_Z
    s = box(XC-SERVO_L/2, XC+SERVO_L/2, -SERVO_W/2, SERVO_W/2, z, z+SERVO_H)
    s += box(XC-27, XC+27, -SERVO_W/2, SERVO_W/2, SD_TOP, SD_TOP+2.5)
    for sx in (-1, 1):
        for sy in (-1, 1): s -= cyl(10, 2.2, SD_TOP-1, XC+sx*SERVO_TAB_PITCH/2, sy*SERVO_TAB_Y, 24)
    return s + cyl(z - (Z_HORN + HORN_T) + 0.01, 3.0, Z_HORN + HORN_T)        # output shaft boss
def horn_ref():
    h = cyl(HORN_T, HORN_D/2, Z_HORN) + cyl(HORN_STACK - HORN_T - 1.0, HORN_HUB_D/2, Z_HORN + HORN_T - 0.01)
    h -= cyl(20, 1.6, Z_HORN - 1)
    for k in range(4): h -= cyl(5, 1.5, Z_HORN - 1, *polar(HORN_BOLT_R, 45 + 90*k), 24)
    return h
def perfboard_ref(): return box(PB_X0, PB_X1, PB_Y0, PB_Y1, SD_TOP, SD_TOP + PB_T)
def gsense_ref(): return box(GS_X0, GS_X0+GS_L, GS_Y0, GS_Y0+GS_W, SD_TOP, SD_TOP+GS_T)
def hex_z(cx, cy, f, z0, z1, rot=0):
    R = f/math.sqrt(3); return prism([(cx+R*math.cos(math.radians(a+rot)), cy+R*math.sin(math.radians(a+rot))) for a in range(0, 360, 60)], z0, z1)
def screw(x, y, zh, L, down=True, head_h=3.0, head_r=2.75):
    """Screw with its head bearing face at zh. down=True: shank goes -z."""
    if down: return cyl(L, 1.5, zh - L, x, y, 24) + cyl(head_h, head_r, zh, x, y, 24)
    return cyl(L, 1.5, zh, x, y, 24) + cyl(head_h, head_r, zh - head_h, x, y, 24)
def hardware(theta=0.0):
    H = []
    for a in LEG_ANG:
        H.append(("deck_M3x12", screw(*polar(LEG_R, a), SD_TOP, DECK_BOLT_L)))
    for a in PIL_ANG:
        H.append(("top_M3x12", screw(*polar(LEG_R, a), TP_Z1, TOP_BOLT_L)))
    for s_ in (-1, 1):
        H.append(("servo_M3x10", screw(XC + s_*SERVO_TAB_PITCH/2, s_*SERVO_TAB_Y, SD_TOP + 2.5, SERVO_BOLT_L)))
    for k in range(4):                                                         # horn screws: from below, pan head 2.1
        x, y = polar(HORN_BOLT_R, 45 + 90*k + math.degrees(theta))
        H.append(("horn_M3x6", screw(x, y, CAM_Z0, HORN_SCREW_L, down=False, head_h=2.1, head_r=2.75)))
    return H
def jaw_hardware(theta, ang):
    r = R_OPEN - K_CAM*theta; out = []
    for bx in BOLT_X:
        y0 = -TIP_HW
        s = cyl(TIP_BOLT_L, 1.5, 0, seg=24).rotate([-90, 0, 0]).translate([bx, y0, BOLT_Z]) \
            + cyl(3, 2.75, 0, seg=24).rotate([90, 0, 0]).translate([bx, y0, BOLT_Z]) \
            + hex_z(0, 0, 5.5, 0, 2.4).rotate([-90, 0, 0]).translate([bx, TIP_HW, BOLT_Z])
        out.append(rotz(s.translate([r, 0, 0]), ang))
    return out
def pose_jaw(m, th, ang): return rotz(m.translate([R_OPEN - K_CAM*th, 0, 0]), ang)
