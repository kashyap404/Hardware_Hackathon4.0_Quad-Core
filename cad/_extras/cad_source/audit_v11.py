"""Audit: (1) claw bolts vs neighbouring claw bolts, (2) thread engagement of every screw,
(3) printability of every printed part in its print orientation: single body, no floating islands,
longest downward-facing (unsupported) span, no hex/teardrop features (every hole is round)."""
import sys, math, numpy as np, trimesh
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import gen_v11 as g
out = []
worst = 0
for th in np.linspace(0, 2, 9):
    hw = [g.jaw_hardware(th, a) for a in (0, 120, 240)]
    for i, j in ((0, 1), (1, 2), (0, 2)):
        for a in hw[i]:
            for b in hw[j]: worst = max(worst, (a ^ b).volume())
out.append(f"claw bolts vs neighbouring claw bolts: max overlap {worst:.3f} mm3")
out.append("screw lengths (max allowed M3x25):")
for name, L, use in [("M3x6 pan (horn kit)", g.HORN_SCREW_L, "4x  cam -> horn tapped holes, engages %.1f of %.1f mm horn" % (min(g.HORN_SCREW_L - g.CAM_T, g.HORN_T), g.HORN_T)),
                     ("M3x10", g.SERVO_BOLT_L, "2x  servo tabs -> deck pilots"),
                     ("M3x12", g.DECK_BOLT_L, "3x  deck -> leg pilots"), ("M3x12", g.TOP_BOLT_L, "3x  top plate -> pillar pilots"),
                     ("M3x25 + nut", g.TIP_BOLT_L, "6x  claw tip -> carrier")]:
    out.append(f"  {name:<20s} {use:<55s} {'OK' if L <= 25 else 'TOO LONG'}")
y_end = -g.TIP_HW + g.TIP_BOLT_L; e = min(y_end, g.TIP_HW + 2.4) - g.TIP_HW
out.append(f"  claw M3x25: nut engagement {e:.1f} of 2.4 mm  {'OK' if e >= 2.3 else 'SHORT'}")
out.append(f"  horn screw heads: bottom z {g.CAM_Z0 - 2.1:.1f}, pocket floor {-g.HEAD_POCKET_DEPTH:.1f} -> clear {g.CAM_Z0 - 2.1 + g.HEAD_POCKET_DEPTH:.1f} mm")
def tm(m): x = m.to_mesh(); return trimesh.Trimesh(np.asarray(x.vert_properties)[:, :3], np.asarray(x.tri_verts))
ORIENT = {'P1_bottom_guide_plate': lambda m: m, 'P2_jaw_carrier_x3': lambda m: m, 'P3_claw_tip_x3': lambda m: m.rotate([180, 0, 0]),
          'P4_servo_deck_with_pillars': lambda m: m}
out.append("printability (print orientation, 0.2 mm layers):")
for n, f in g.PRINTED.items():
    m = ORIENT[n](f()); bb = m.bounding_box(); m = m.translate([0, 0, -bb[2]])
    t = tm(m); H = m.bounding_box()[5]
    bodies = len(m.decompose())
    floating = 0; prev = None; z = 0.1
    while z < H:
        cs = m.slice(z)
        if prev is not None and not prev.is_empty():
            below = prev.offset(0.45, 0)
            for isl in cs.decompose():
                if isl.area() > 0.5 and (isl ^ below).area() < 1e-3: floating += 1
        prev = cs; z += 0.2
    nrm, c = t.face_normals, t.triangles_center
    idx = np.where((nrm[:, 2] < -0.71) & (c[:, 2] > 0.05))[0]
    span = max([min(s.extents[:2]) for s in t.submesh([idx], append=True).split(only_watertight=False)]) if len(idx) else 0
    # every closed hole loop in every slice must be round (no hex / teardrop / slot) except the named functional cut-outs
    out.append(f"  {n:<28s} bodies {bodies}  watertight {t.is_watertight}  floating islands {floating}  longest unsupported span {span:.1f} mm")
    kinds = {}
    for z in np.arange(0.3, H, 0.5):
        for poly in m.slice(z).to_polygons():
            P = np.asarray(poly); a = 0.5*np.sum(P[:, 0]*np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1)*P[:, 1])
            if a > 0: continue                                   # outer boundary (CCW); holes are CW
            per = np.sum(np.linalg.norm(P - np.roll(P, -1, 0), axis=1)); circ = 4*math.pi*abs(a)/per**2
            v = P - np.roll(P, 1, 0); w = np.roll(P, -1, 0) - P
            ang = np.degrees(np.arccos(np.clip(np.sum(v*w, 1)/(np.linalg.norm(v, axis=1)*np.linalg.norm(w, axis=1) + 1e-12), -1, 1)))
            corners = int(np.sum(ang > 25))
            k = 'round' if circ > 0.97 else ('rounded slot/window' if corners == 0 else ('hex!' if corners == 6 else f'{corners}-corner (rect/V-way/pocket)'))
            kinds[k] = kinds.get(k, 0) + 1
    out.append(f"      hole cross-sections seen: {dict(sorted(kinds.items()))}")
print("\n".join(out))
