"""Collision + screw alignment + clearance report over the full jaw travel."""
import sys, math, itertools
sys.path.insert(0, '.'); import gen_v6 as g
car, tip, ad, palm = g.carrier(), g.tip(), g.horn_adapter(), g.palm_cap()
static = {'guide': g.guide_plate(), 'sdeck': g.servo_deck(), 'top': g.laser_3d('L2_top_arm_plate_3mm_cut2'),
          'servo': g.servo_ref(), 'perfboard': g.perfboard_ref(), 'gsense': g.gsense_ref(), 'palm': palm}
cam = g.laser_3d('L1_scroll_cam_3mm_cut2')
INTENDED = {frozenset(p) for p in [('guide', 'palm'), ('perfboard', 'sdeck'), ('gsense', 'sdeck'), ('horn', 'adapter'), ('horn', 'servo')]}
CONTACT = {frozenset(p) for p in [('guide', 'cam'), ('cam', 'adapter')]}   # resting faces / bolted
bad, gaps = {}, {}
def hit(a, b): return (a ^ b).volume()
for th in [0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]:
    d = math.degrees(th); P = dict(static)
    P['cam'] = cam.rotate([0, 0, d]); P['adapter'] = ad.rotate([0, 0, d]); P['horn'] = g.horn_ref()
    for i, a in enumerate((0, 120, 240)):
        P[f'car{i}'] = g.pose_jaw(car, th, a); P[f'tip{i}'] = g.pose_jaw(tip, th, a)
    for (na, ma), (nb, mb) in itertools.combinations(P.items(), 2):
        key = frozenset((na, nb))
        if key in INTENDED or (na.startswith('car') and nb == 'tip' + na[3:]): continue
        v = hit(ma, mb)
        if v > 0.05: bad[(na, nb)] = max(bad.get((na, nb), 0), round(v, 2)); continue
        if key in CONTACT: continue
        gap = ma.min_gap(mb, 3.0)
        kind = lambda n: n.rstrip('012')
        k = tuple(sorted((kind(na), kind(nb))))
        if gap < 3.0: gaps[k] = min(gaps.get(k, 9), gap)
    HW = g.hardware(th)
    for i, a in enumerate((0, 120, 240)):
        for s in g.jaw_hardware(th, a): HW.append((f'tipbolt{i}', s))
    for hn, hm in HW:
        for pn, pm in P.items():
            v = hit(hm, pm)
            if v > 0.05: bad[(hn, pn)] = max(bad.get((hn, pn), 0), round(v, 2))
print('collisions / screw misalignment:', bad or 'NONE')
print('minimum running clearances over 0..2 rad (mm):')
for k, v in sorted(gaps.items(), key=lambda kv: kv[1]): print(f'  {k[0]:>10s} - {k[1]:<10s} {v:5.2f}')
t = [g.pose_jaw(tip, 2.0, a) for a in (0, 120, 240)]
print('closed tips overlap mm3:', [round(hit(t[i], t[j]), 3) for i, j in ((0, 1), (1, 2), (0, 2))])
print('intended press fits mm3: palm', round(hit(static['guide'], palm), 2), ' perfboard', round(hit(static['perfboard'], static['sdeck']), 2),
      ' gsense', round(hit(static['gsense'], static['sdeck']), 2))
H = g.TP_Z1 - g.TIP_BOT
print(f'OVERALL: height {H:.1f} mm (finger end to arm face), width {2*g.PLATE_R:.0f} mm; finger length below guide plate {-(g.TIP_BOT + g.PLATE_T):.0f} mm')
