"""Collision + screw alignment + clearance + seating report over the full jaw travel."""
import sys, os, math, itertools
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import gen_v11 as g
car, tip = g.carrier(), g.tip()
static = {'guide': g.guide_plate(), 'deck': g.deck(), 'top': g.laser_3d('L2_top_arm_plate_3mm'),
          'servo': g.servo_ref(), 'perfboard': g.perfboard_ref(), 'gsense': g.gsense_ref()}
cam, horn = g.cam_3d(), g.horn_ref()
INTENDED = {frozenset(p) for p in [('horn', 'servo')]}          # servo spline inside the horn hub
bad, gaps, tapped = {}, {}, {}
THREAD = {('deck_M3x12', 'guide'), ('top_M3x12', 'deck'), ('servo_M3x10', 'deck')}   # thread-forming into 2.8 mm pilots
def hit(a, b): return (a ^ b).volume()
for th in [0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]:
    d = math.degrees(th); P = dict(static)
    P['cam'] = cam.rotate([0, 0, d]); P['horn'] = horn.rotate([0, 0, d])
    for i, a in enumerate((0, 120, 240)):
        P[f'car{i}'] = g.pose_jaw(car, th, a); P[f'tip{i}'] = g.pose_jaw(tip, th, a)
    for (na, ma), (nb, mb) in itertools.combinations(P.items(), 2):
        if frozenset((na, nb)) in INTENDED: continue
        v = hit(ma, mb)
        if v > 0.05: bad[(na, nb)] = max(bad.get((na, nb), 0), round(v, 2)); continue
        gap = ma.min_gap(mb, 3.0)
        kind = lambda n: n.rstrip('012')
        k = tuple(sorted((kind(na), kind(nb))))
        if gap < 3.0: gaps[k] = min(gaps.get(k, 9), gap)
    HW = g.hardware(th)
    for i, a in enumerate((0, 120, 240)):
        for s in g.jaw_hardware(th, a): HW.append((f'tipbolt{i}', s))
    for hn, hm in HW:
        for pn, pm in P.items():
            if hn.startswith('horn') and pn == 'horn': continue           # threads into the horn's tapped holes
            v = hit(hm, pm)
            if (hn, pn) in THREAD: tapped[(hn, pn)] = v/(math.pi*(1.5**2 - (g.TAP/2)**2)); continue
            if v > 0.05: bad[(hn, pn)] = max(bad.get((hn, pn), 0), round(v, 2))
print('collisions / screw misalignment over 0..2 rad:', bad or 'NONE')
SEATED = [('horn', 'cam', 'cam bolted to horn (4x M3x6) - cam hangs on the servo'), ('servo', 'deck', 'tabs on deck'),
          ('deck', 'guide', 'leg tops in deck seats'), ('top', 'deck', 'on pillar tops'),
          ('perfboard', 'deck', 'flat, zip-tied'), ('gsense', 'deck', 'flat, zip-tied'), ('tip0', 'car0', 'stem end on pocket floor'),
          ('car0', 'guide', 'V-way bearing')]
for (hn, pn), L in tapped.items(): print(f'  {hn:<11s} threads {L:4.1f} mm into the 2.8 mm pilot in {pn:<6s} (M3 in PETG/PLA: >= 5 mm is plenty)')
print('seating (0.00 = resting on its support, nothing floats):')
for a, b, why in SEATED: print(f'  {a:>9s} on {b:<9s} gap {P[a].min_gap(P[b], 2.0):.2f} mm   {why}')
print(f'  cam running gap above guide plate: {P["cam"].min_gap(P["guide"], 2.0):.2f} mm')
print('minimum running clearances (mm, <3 shown):')
for k, v in sorted(gaps.items(), key=lambda kv: kv[1]): print(f'  {k[0]:>10s} - {k[1]:<10s} {v:5.2f}')
t = [g.pose_jaw(tip, 2.0, a) for a in (0, 120, 240)]
print('closed tips overlap mm3:', [round(hit(t[i], t[j]), 3) for i, j in ((0, 1), (1, 2), (0, 2))])
H = g.TP_Z1 - g.TIP_BOT
print(f'OVERALL: height {H:.1f} mm (finger end to arm face), width {2*g.PLATE_R:.0f} mm; finger length below guide plate {-(g.TIP_BOT + g.PLATE_T):.0f} mm')
