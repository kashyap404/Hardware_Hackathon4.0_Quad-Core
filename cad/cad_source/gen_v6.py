#!/usr/bin/env python3
"""
Zero-Gap 3-Jaw Circular Gripper v6 (final): 3 mm laser sheet, longer claw fingers, G-Sense slider bay, 17 screws.
- Printed: guide plate (V-way channels + legs), servo deck (pillars, perfboard rails, Qwiic pad),
  3 carriers, 3 tips, horn adapter.
- Laser-cut 5 mm acrylic: scroll cam, top/arm-mount plate.
- No spacers/standoffs: legs and pillars are printed into the plates.
Units mm, Z up, origin = guide-plate top face centre. Run: python3 gen_v4.py
"""
import math
import numpy as np
from manifold3d import Manifold as M, CrossSection as CS
from shapely.geometry import Polygon, Point, LineString, MultiPoint, box as sbox
from shapely.geometry.polygon import orient
from shapely.ops import unary_union
from shapely import affinity

SEG = 72
# ============================== PARAMETERS ==============================
CLR, ROT_CLR = 0.30, 0.20
M3, NUT_F, NUT_T = 3.4, 5.7, 2.8
LASER_HEX = 5.6                      # nut hex in laser acrylic (kerf adds ~0.1)
K_CAM, TH_MAX, R_CLOSED = 19.0, 2.0, 18.0
R_OPEN = R_CLOSED + K_CAM*TH_MAX     # 56 -> 76 mm aperture
PLATE_R, PLATE_T = 78.0, 8.0
SHEET = 3.0                               # laser sheet thickness (MEASURE)
CAM_R, CAM_T, CAM_Z0 = 65.0, 2*SHEET, 0.3 # cam = 2 identical 3 mm layers, on 0.3 shoulder
PIVOT_D, ACCESS_D = 12.0, 6.5
PIVOT_TOP = CAM_Z0 + CAM_T - 0.3          # 5.0
CAM_BORE = PIVOT_D + 2*ROT_CLR            # 12.4
CAM_BOLT_R, CAM_BOLT_ANG = 16.0, (90, 210, 330)
AD_R, AD_T = 20.0, 4.0
Z_AD_B = CAM_Z0 + CAM_T + 0.3             # 5.6
Z_AD_T = Z_AD_B + AD_T                    # 9.6
HORN_STACK = 6.0                          # horn underside -> servo face (measure!)
HORN_PILOT_R = (7.0, 9.5)
PIN_D, PIN_TOP = 6.0, PIVOT_TOP
CAR_W, STEM_W, CAR_X0, CAR_X1 = 16.0, 10.0, -6.0, 14.0
STEM_BOT = -22.0
BOLT_X, BOLT_Z = (-1.0, 9.0), -15.3
TIP_TOP, TIP_BOT, TIP_HW, TIP_X1 = -8.6, -74.0, 11.0, 16.3
TIP_BOT_HW, TIP_BOT_X1 = 3.0, -6.0          # claw point at the finger end
TIP_HEAD_CB = 2.6                           # bolt-head counterbore depth (M3x20 ends flush)
ELEC = dict(x0=-12.6, x1=-10.7, hw=5.3, z0=-50.0)  # jaw electrode pocket (10x40 strip, <=1.6 thick)
WIRE_Z = -24.6
PALM_R0, PALM_DEPTH = 11.0, 3.0                # palm cap recess (45deg cone); electrode = M6 washer Ø12x1.6
LEG_R, LEG_D = 73.0, 10.0
LEG_ANG = (60, 180, 300)
PIL_ANG = (30, 150, 270)                  # symmetric, clear of the perfboard bay
SERVO_FACE_Z = Z_AD_T + HORN_STACK        # 15.6
SERVO_TAB_DROP = 10.0
SD_T = 4.0
SD_TOP = SERVO_FACE_Z + SERVO_TAB_DROP    # 25.6
SD_Z0 = SD_TOP - SD_T                     # 21.6 (= leg height)
SERVO_L, SERVO_W, SERVO_H, SERVO_SHAFT_OFF = 40.7, 19.7, 42.9, 10.2
SERVO_TAB_PITCH, SERVO_TAB_Y = 49.0, 5.0
TOP_GAP = 1.5                             # servo top -> top plate
TP_Z0 = SERVO_FACE_Z + SERVO_H + TOP_GAP  # 60.0
TP_T = 2*SHEET                            # top plate = 2 identical 3 mm layers
TP_Z1 = TP_Z0 + TP_T                      # 65.0
# perfboard bay (70 x 50 board, beside the servo, slides in from -X)
PB_L, PB_W, PB_T, PB_LIFT = 70.0, 50.0, 1.6, 3.0
PB_X0, PB_Y0 = -41.0, 12.8                # board corner (min x, min y)
LIP = 1.5
GS_L, GS_W, GS_T = 38.1, 25.4, 1.6          # G-Sense touch slider board (MEASURE yours)
GS_X0, GS_Y0 = -9.0, -57.7                  # board corner, slides in from -X
ARM_HOLES = ([(25*math.cos(math.radians(a)), 25*math.sin(math.radians(a))) for a in (45, 135, 225, 315)]   # Ø50 PCD
             + [(sx*20, sy*20) for sx in (-1, 1) for sy in (-1, 1)]                                         # 40x40
             + [(sx*15, sy*15) for sx in (-1, 1) for sy in (-1, 1)])                                        # 30x30
CABLE_HOLE = (0.0, 42.0, 14.0)
# ========================================================================
XC = -SERVO_SHAFT_OFF + SERVO_L/2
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
def teardrop_y(cx, cz, d, y0, y1, up=1):
    r = d/2
    pts = [(cx+r*math.cos(math.radians(a)), cz+up*r*math.sin(math.radians(a))) for a in np.linspace(-225, 45, 40)]
    return xz_prism(pts + [(cx, cz + up*r*math.sqrt(2))], y0, y1)
def teardrop_x(cy, cz, d, x0, x1, up=1):
    r = d/2
    pts = [(cy+r*math.cos(math.radians(a)), cz+up*r*math.sin(math.radians(a))) for a in np.linspace(-225, 45, 40)]
    return x_extrude_yz(pts + [(cy, cz + up*r*math.sqrt(2))], x0, x1)
def hex_y(cx, cz, f, y0, y1):
    R = f/math.sqrt(3); return xz_prism([(cx+R*math.cos(math.radians(a)), cz+R*math.sin(math.radians(a))) for a in range(0, 360, 60)], y0, y1)
def hex_z(cx, cy, f, z0, z1, rot=0):
    R = f/math.sqrt(3); return prism([(cx+R*math.cos(math.radians(a+rot)), cy+R*math.sin(math.radians(a+rot))) for a in range(0, 360, 60)], z0, z1)
def rotz(m, a): return m.rotate([0, 0, a])
def circ(x, y, d, res=32): return Point(x, y).buffer(d/2, resolution=res)
def hexagon(x, y, af, rot=0):
    R = af/math.sqrt(3); return Polygon([(x+R*math.cos(math.radians(a+rot)), y+R*math.sin(math.radians(a+rot))) for a in range(0, 360, 60)])
def sector(r0, r1, a, half):
    aa = np.linspace(a-half, a+half, 16)
    return Polygon([polar(r1, t) for t in aa] + [polar(r0, t) for t in aa[::-1]])
def side_nut_trap(z_top):
    """M3 hole down from z_top + side-entry nut slot (radial outward, at +X of local frame)."""
    nz = z_top - 4.5
    return (cyl(13, M3/2, z_top - 12.5, LEG_R, 0, 24) + hex_z(LEG_R, 0, NUT_F, nz - NUT_T/2, nz + NUT_T/2)
            + box(LEG_R, LEG_R + 10, -NUT_F/2, NUT_F/2, nz - NUT_T/2, nz + NUT_T/2))

# ------------------------------------------------------------- V-way profiles
CH_HW, SL_HW = CAR_W/2 + CLR, STEM_W/2 + CLR
C_CH = CH_HW + 2.2
def channel_profile():
    zw, zs = -(C_CH - CH_HW), -(C_CH - SL_HW)
    return [(-CH_HW, 1), (-CH_HW, zw), (-SL_HW, zs), (-SL_HW, -PLATE_T-1), (SL_HW, -PLATE_T-1), (SL_HW, zs), (CH_HW, zw), (CH_HW, 1)]
def carrier_profile():
    hw, sw = CAR_W/2, STEM_W/2
    zw, zs = -(C_CH - hw), -(C_CH - sw)
    return [(-hw, 0.0), (-hw, zw), (-sw, zs), (-sw, STEM_BOT), (sw, STEM_BOT), (sw, zs), (hw, zw), (hw, 0.0)]

# =============================================================== PRINTED
def guide_plate():
    p = cyl(PLATE_T, PLATE_R, -PLATE_T)
    p += cyl(CAM_Z0, 10.0, 0)
    p += cyl(PIVOT_TOP - CAM_Z0, PIVOT_D/2, CAM_Z0)
    p -= cyl(40, ACCESS_D/2, -PLATE_T-1)
    ch = x_extrude_yz(channel_profile(), 11.7, R_OPEN + CAR_X1 + CLR)
    for a in (0, 120, 240): p -= rotz(ch, a)
    for a in LEG_ANG:
        x, y = polar(LEG_R, a); p += cyl(SD_Z0, LEG_D/2, 0, x, y)
    for a in LEG_ANG: p -= rotz(side_nut_trap(SD_Z0), a)
    for a in LEG_ANG: p -= extrude_poly(sector(28, 58, a, 24), -PLATE_T-1, 1)
    p -= M.cylinder(PALM_DEPTH + 0.01, PALM_R0, PALM_R0 - PALM_DEPTH - 0.01, SEG).translate([0, 0, -PLATE_T - 0.01])  # palm cap recess
    p += cyl(0.4, ACCESS_D/2 + 0.05, -PLATE_T + PALM_DEPTH)   # 0.4 mm membrane: bridges the recess roof; pierce once for screwdriver access
    p -= rotz(box(0, PLATE_R+1, -1.3, 1.3, -PLATE_T-0.01, -PLATE_T+1.8), 90)          # palm lead groove
    for a in (30, 150, 270): p -= rotz(box(PLATE_R-3, PLATE_R+1, -2, 2, -PLATE_T-1, 1), a)  # rim wire notches
    return p

def carrier():
    k = x_extrude_yz(carrier_profile(), CAR_X0, CAR_X1)
    k += cyl(PIN_TOP + 0.01, PIN_D/2, -0.01)
    for bx in BOLT_X: k -= teardrop_y(bx, BOLT_Z, M3, -10, 10)
    return k

def tip():
    """Claw tip: tapers to a narrower, pointed finger end. Printed UPSIDE DOWN on its wide top face (no brim needed); teardrops point to -z here."""
    t60 = math.tan(math.radians(60)); a = -R_CLOSED
    def plan(w, x1): xw = a + w/t60; return [(a, 0), (xw, -w), (x1, -w), (x1, w), (xw, w)]
    zc = STEM_BOT - 0.3 - 2.5                                  # straight section ends below the clevis
    upper = prism(plan(TIP_HW, TIP_X1), zc, TIP_TOP)
    lower = (prism(plan(TIP_HW, TIP_X1), zc - 0.01, zc) + prism(plan(TIP_BOT_HW, TIP_BOT_X1), TIP_BOT, TIP_BOT + 0.01)).hull()
    t = upper + lower
    t -= box(CAR_X0-CLR, CAR_X1+CLR, -(STEM_W/2+0.2), STEM_W/2+0.2, STEM_BOT-0.3, TIP_TOP+1)
    w = TIP_HW
    for bx in BOLT_X:
        t -= teardrop_y(bx, BOLT_Z, M3, -w-1, w+1, up=-1)
        t -= hex_y(bx, BOLT_Z, NUT_F, w-NUT_T-0.4, w+1)
        t -= teardrop_y(bx, BOLT_Z, 6.0, -w-1, -w+TIP_HEAD_CB, up=-1)
    # embedded electrode pocket (open at the top face, closed by the guide plate above)
    t -= box(ELEC["x0"], ELEC["x1"], -ELEC["hw"], ELEC["hw"], ELEC["z0"], TIP_TOP + 1)
    # internal wire channel: pocket -> back face, then groove up the back face
    t -= teardrop_x(0, WIRE_Z, 2.4, ELEC["x0"] + 0.5, TIP_X1 + 5, up=-1)
    t -= box(TIP_X1-1.5, TIP_X1+1, -1.3, 1.3, WIRE_Z, TIP_TOP+1)
    return t

def palm_cap():
    """Push-in palm pad. Electrode = M6 flat washer (or M6 ring terminal) trapped between the cap and the recess roof,
    1.4 mm behind the palm face. A 0.8 mm press band at the mouth holds it; prise it out to reach the horn screw."""
    r0, d, z0 = PALM_R0 - 0.15, PALM_DEPTH, -PLATE_T
    c = M.cylinder(d, r0, r0 - d, SEG).translate([0, 0, z0])
    c += M.cylinder(0.8, r0 + 0.23, r0 + 0.23 - 0.8, SEG).translate([0, 0, z0])   # press band (+0.08 mm)
    c -= cyl(1.61, 6.25, z0 + 1.4)                                       # washer pocket, open at top
    c -= rotz(box(4.0, r0 + 1, -1.3, 1.3, z0 - 0.01, z0 + d + 0.01), 90)  # wire slit -> plate groove at 90deg
    return c

def horn_adapter():
    a = cyl(AD_T, AD_R, Z_AD_B)
    a -= cyl(50, ACCESS_D/2, -10)
    for ang in CAM_BOLT_ANG:
        x, y = polar(CAM_BOLT_R, ang); a -= cyl(50, M3/2, -10, x, y, 24)
    for rr in HORN_PILOT_R:
        for k in range(8):
            x, y = polar(rr, k*45 + (22.5 if rr == HORN_PILOT_R[1] else 0))
            a -= cyl(3.51, 0.8, Z_AD_T - 3.5, x, y, 16)
    return a

def rail_profile(inner):
    """(y,z) profile of one perfboard rail. inner=True -> servo side (y small)."""
    z0 = SD_TOP - 0.01; gb = SD_TOP + PB_LIFT; roof = gb + PB_T + 0.4; top = roof + LIP + 1.2
    if inner:
        yo, yr, yl = PB_Y0 - CLR - 2.0, PB_Y0 - CLR, PB_Y0 + LIP          # outer wall, groove root, lip face
        return [(yo, z0), (yl, z0), (yl, gb), (yr, gb), (yr, roof + LIP + CLR), (yl, roof), (yl, top), (yo, top)]
    yo, yr, yl = PB_Y1 + CLR + 2.0, PB_Y1 + CLR, PB_Y1 - LIP
    return [(yl, z0), (yo, z0), (yo, top), (yl, top), (yl, roof), (yr, roof + LIP + CLR), (yr, gb), (yl, gb)]

def slide_bay(x0, y0, L, W, T, lift):
    """Two grooved rails (board slides in from -X), end stop, 2 support ribs, 0.1 mm press-fit over the last 6 mm."""
    x1, y1 = x0 + L, y0 + W
    z0 = SD_TOP - 0.01; gb = SD_TOP + lift; roof = gb + T + 0.4; top = roof + LIP + 1.2
    rise = LIP + CLR
    inner = [(y0-CLR-2.0, z0), (y0+LIP, z0), (y0+LIP, gb), (y0-CLR, gb), (y0-CLR, roof+rise), (y0+LIP, roof), (y0+LIP, top), (y0-CLR-2.0, top)]
    outer = [(y1-LIP, z0), (y1+CLR+2.0, z0), (y1+CLR+2.0, top), (y1-LIP, top), (y1-LIP, roof), (y1+CLR, roof+rise), (y1+CLR, gb), (y1-LIP, gb)]
    m = x_extrude_yz(inner, x0, x1 + CLR) + x_extrude_yz(outer, x0, x1 + CLR)
    m += box(x1 + CLR, x1 + CLR + 2.5, y0 - CLR - 2.0, y1 + CLR + 2.0, z0, gb + T + 3)
    rib = min(14, W/2 - 4)
    for yy in (y0 + rib, y1 - rib):
        m += box(x0 + 3, x1 - 3, yy - 1.2, yy + 1.2, z0, gb)
    pf = gb + T - 0.1
    for yy0, yy1 in ((y0 - CLR, y0 + LIP), (y1 - LIP, y1 + CLR)):
        m += xz_prism([(x1 - 6, pf + 0.5), (x1 + CLR + 0.01, pf), (x1 + CLR + 0.01, pf + 1.2), (x1 - 6, pf + 1.2)], yy0, yy1)
    return m

def servo_deck():
    d = cyl(SD_T, PLATE_R, SD_Z0)
    keep = unary_union([sbox(XC-32, -16, XC+32, 16), sbox(PB_X0-6, PB_Y0-4, PB_X1+4, PB_Y1+4),
                        sbox(GS_X0-4, GS_Y0-4, GS_X0+GS_L+5, GS_Y0+GS_W+4)]
                       + [circ(*polar(LEG_R, a), 18) for a in LEG_ANG + PIL_ANG])
    win = unary_union([sector(30, 64, a, 20) for a in range(0, 360, 45)]).difference(keep.buffer(3))
    d -= extrude_poly(win, SD_Z0-1, SD_TOP+1)
    d -= box(XC-SERVO_L/2-CLR, XC+SERVO_L/2+CLR, -SERVO_W/2-CLR, SERVO_W/2+CLR, SD_Z0-1, SD_TOP+1)
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = XC + sx*SERVO_TAB_PITCH/2, sy*SERVO_TAB_Y
            if sx != sy: continue                                    # 2 diagonal screws are enough
            d -= extrude_poly(LineString([(x-1, y), (x+1, y)]).buffer(M3/2, resolution=12), SD_Z0-1, SD_TOP+1)
            d -= hex_z(x, y, NUT_F, SD_Z0-0.01, SD_Z0+NUT_T)
    for a in LEG_ANG:
        x, y = polar(LEG_R, a); d -= cyl(SD_T+2, M3/2, SD_Z0-1, x, y, 24)
    H = TP_Z0 - SD_TOP
    for a in PIL_ANG:
        x, y = polar(LEG_R, a); d += cyl(H+0.01, LEG_D/2, SD_TOP-0.01, x, y)
    for a in PIL_ANG: d -= rotz(side_nut_trap(TP_Z0), a)
    d += slide_bay(PB_X0, PB_Y0, PB_L, PB_W, PB_T, PB_LIFT)
    d += slide_bay(GS_X0, GS_Y0, GS_L, GS_W, GS_T, 2.0)
    d -= extrude_poly(sbox(PB_X0+8, PB_Y0+17, PB_X1-8, PB_Y1-17), SD_Z0-1, SD_TOP+0.5)   # wiring window under board
    return d

# =============================================================== LASER (2D)
def cam2d():
    p = circ(0, 0, 2*CAM_R, 128)
    cut = [circ(0, 0, CAM_BORE, 64)]
    for a in CAM_BOLT_ANG: cut.append(hexagon(*polar(CAM_BOLT_R, a), LASER_HEX, rot=a))
    for phi in (0, 120, 240):
        pts = [((R_OPEN - K_CAM*th)*math.cos(math.radians(phi) - th), (R_OPEN - K_CAM*th)*math.sin(math.radians(phi) - th))
               for th in np.linspace(-0.08, TH_MAX + 0.06, 200)]
        cut.append(LineString(pts).buffer(PIN_D/2 + CLR, resolution=24))
        cut.append(circ(*polar(40, phi + 63), 9))
    return p.difference(unary_union(cut))

def top2d():
    p = circ(0, 0, 2*PLATE_R, 128)
    cut = [circ(*polar(LEG_R, a), M3) for a in PIL_ANG] + [circ(x, y, M3) for x, y in ARM_HOLES]
    for a in (30, 90, 150, 210, 270, 330):                 # 6 symmetric windows; the +Y one passes cables
        cut.append(LineString([polar(48, t) for t in np.linspace(a-14, a+14, 24)]).buffer(7, resolution=16))
    return p.difference(unary_union(cut))

LASER = {"L1_scroll_cam_3mm_cut2": (cam2d, CAM_T, CAM_Z0), "L2_top_arm_plate_3mm_cut2": (top2d, TP_T, TP_Z0)}
PRINTED = {"P1_bottom_guide_plate": guide_plate, "P2_servo_deck_with_perfboard_bay": servo_deck,
           "P3_jaw_carrier_x3": carrier, "P4_claw_tip_x3": tip, "P5_horn_adapter": horn_adapter, "P6_palm_cap": palm_cap}
def laser_3d(n): fn, t, z0 = LASER[n]; return extrude_poly(fn(), z0, z0 + t)
def gsense_ref(): return box(GS_X0, GS_X0+GS_L, GS_Y0, GS_Y0+GS_W, SD_TOP+2.0, SD_TOP+2.0+GS_T)

# =============================================================== REFERENCE / HARDWARE
def servo_ref():
    z = SERVO_FACE_Z
    s = box(XC-SERVO_L/2, XC+SERVO_L/2, -SERVO_W/2, SERVO_W/2, z, z+SERVO_H)
    s += box(XC-27, XC+27, -SERVO_W/2, SERVO_W/2, SD_TOP, SD_TOP+2.5)
    for sx in (-1, 1):
        for sy in (-1, 1): s -= cyl(10, 2.2, SD_TOP-1, XC+sx*SERVO_TAB_PITCH/2, sy*SERVO_TAB_Y, 24)
    return s + cyl(z - (Z_AD_T + 2.5) + 0.01, 3.0, Z_AD_T + 2.5)
def horn_ref(): return cyl(2.5, 12.5, Z_AD_T) + cyl(HORN_STACK-2.5+0.01, 4.5, Z_AD_T+2.5) - cyl(20, 1.6, Z_AD_T-1)
def perfboard_ref():
    gb = SD_TOP + PB_LIFT; return box(PB_X0, PB_X1, PB_Y0, PB_Y1, gb, gb + PB_T)
def screw(x, y, zh, down, L):
    s = cyl(L, 1.5, zh - L if down < 0 else zh, x, y, 24)
    return s + cyl(3.0, 2.75, zh if down < 0 else zh - 3.0, x, y, 24)
def nut(x, y, z0, rot=30): return hex_z(x, y, 5.5, z0, z0 + 2.4, rot)
CAM_BOLT_L = 10
def hardware(theta=0.0):
    H = []
    for a in LEG_ANG:
        x, y = polar(LEG_R, a); H.append(("leg_M3x12", screw(x, y, SD_TOP, -1, 12)))
    for a in PIL_ANG:
        x, y = polar(LEG_R, a); H.append(("pillar_M3x12", screw(x, y, TP_Z1, -1, 12)))
    for s_ in (-1, 1):
        x, y = XC + s_*SERVO_TAB_PITCH/2, s_*SERVO_TAB_Y
        H.append(("servo_M3x12", screw(x, y, SD_TOP + 2.5, -1, 12)))
    for a in CAM_BOLT_ANG:
        x, y = polar(CAM_BOLT_R, a + math.degrees(theta))
        H.append(("cam_M3x10", screw(x, y, Z_AD_T, -1, CAM_BOLT_L)))
        H.append(("cam_nut", nut(x, y, CAM_Z0 + CAM_T - 2.45, a + math.degrees(theta))))
    return H
def jaw_hardware(theta, ang):
    r = R_OPEN - K_CAM*theta; out = []
    for bx in BOLT_X:
        s = cyl(20, 1.5, 0, seg=24).rotate([-90, 0, 0]).translate([bx, -TIP_HW+TIP_HEAD_CB, BOLT_Z]) \
            + cyl(3, 2.75, 0, seg=24).rotate([90, 0, 0]).translate([bx, -TIP_HW+TIP_HEAD_CB, BOLT_Z])
        out.append(rotz(s.translate([r, 0, 0]), ang))
    return out
def pose_jaw(m, th, ang): return rotz(m.translate([R_OPEN - K_CAM*th, 0, 0]), ang)
