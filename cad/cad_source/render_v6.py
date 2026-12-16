import sys, math, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
sys.path.insert(0, '.'); import gen_v6 as g
OUT = sys.argv[1]
def tm(m): x = m.to_mesh(); return np.asarray(x.vert_properties)[:, :3], np.asarray(x.tri_verts)
HW = g.hardware(0)
def hw(prefixes):
    ms = [h[1] for h in HW if any(h[0].startswith(p) for p in prefixes)]
    out = ms[0]
    for m in ms[1:]: out += m
    return out
def U(lst):
    o = lst[0]
    for m in lst[1:]: o += m
    return o
car = U([g.pose_jaw(g.carrier(), 0, a) for a in (0, 120, 240)])
tips = U([g.pose_jaw(g.tip(), 0, a) for a in (0, 120, 240)])
tiphw = U([s for a in (0, 120, 240) for s in g.jaw_hardware(0, a)])
COL = dict(cu='#d9822b', acr='#9cc3e4', cam='#e8862e', petg='#4b5263', jaw='#2b6cd6', tip='#2fae5a', hw='#9aa0a8', servo='#222428', pcb='#c9a94a', old='#d5d8dd')
parts = {
 'guide': ('petg', g.guide_plate()), 'car': ('jaw', car), 'tip': ('tip', tips), 'tiphw': ('hw', tiphw),
 'cam': ('cam', g.laser_3d('L1_scroll_cam_3mm_cut2')), 'camnut': ('hw', hw(['cam_nut'])),
 'ad': ('jaw', g.horn_adapter()), 'cambolt': ('hw', hw(['cam_M3x10'])), 'horn': ('hw', g.horn_ref()),
 'sdeck': ('petg', g.servo_deck()), 'leghw': ('hw', hw(['leg_'])), 'servo': ('servo', g.servo_ref()), 'shw': ('hw', hw(['servo_'])),
 'pb': ('pcb', g.perfboard_ref()), 'gate': ('hw', g.box(0,0.01,0,0.01,0,0.01)),
 'elec': ('cu', U([g.pose_jaw(g.box(g.ELEC['x0']+0.15, g.ELEC['x1']-0.15, -5, 5, -49, -9), 0, a) for a in (0, 120, 240)])),
 'palm': ('jaw', g.palm_cap()), 'washer': ('cu', g.cyl(1.6, 6, -6.6) - g.cyl(3, 3.2, -7)),
 'qb': ('tip', g.gsense_ref()),
 'top': ('acr', g.laser_3d('L2_top_arm_plate_3mm_cut2')), 'phw': ('hw', hw(['pillar_'])),
}
B = ['guide', 'car', 'tip', 'palm']
STEPS = [
 ('step1_guide', ['guide'], ['guide'], 28, -60, 'Printed guide plate (legs + pivot built in)'),
 ('step2_carriers', ['guide', 'car'], ['car'], 30, -60, 'Drop 3 carriers into the V-channels'),
 ('step3_tips', ['guide', 'car', 'tip', 'tiphw', 'elec', 'palm', 'washer'], ['tip', 'tiphw', 'elec', 'palm', 'washer'], -25, -60, 'Claw tips + electrodes, palm cap'),
 ('step4_cam', B + ['cam', 'camnut'], ['cam', 'camnut'], 30, -60, 'Laser cam (2x 3 mm) on pivot, 3 nuts'),
 ('step5_adapter', B + ['cam', 'ad', 'cambolt', 'horn'], ['ad', 'cambolt', 'horn'], 30, -60, 'Horn adapter: 3x M3x10, horn on top'),
 ('step6_servo', B + ['cam', 'ad', 'sdeck', 'leghw', 'servo', 'shw'], ['sdeck', 'leghw', 'servo', 'shw'], 25, -60, 'Servo deck on legs, servo spline-down'),
 ('step7_electronics', B + ['cam', 'sdeck', 'servo', 'pb', 'gate', 'qb'], ['pb', 'gate', 'qb'], 35, -120, 'Perfboard + G-Sense slider press-fit in bays'),
 ('step8_top', B + ['cam', 'sdeck', 'servo', 'pb', 'qb', 'top', 'phw'], ['top', 'phw'], 25, -60, 'Top plate (2x 3 mm) = arm mount'),
]
def draw(names, hi, elev, azim, title, fn, zlim=None):
    fig = plt.figure(figsize=(5.2, 5.2), dpi=110); ax = fig.add_subplot(111, projection='3d')
    T, C, Z = [], [], []
    for n in names:
        c, m = parts[n]; v, f = tm(m); tri = v[f]; Z.append(v[:, 2])
        nrm = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]); nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
        sh = 0.45 + 0.55*np.abs(nrm @ np.array([0.35, -0.45, 0.82]))
        base = np.array(matplotlib.colors.to_rgb(COL[c] if n in hi else COL['old']))
        col = np.clip(base*sh[:, None], 0, 1)
        a_ = 0.6 if (c == 'acr' and n not in hi) else 1.0
        Z.append(v[:, 0]*0 + 0) if False else None
        T.append(tri); C.append(np.hstack([col, np.full((len(col), 1), a_)]))
    T = np.concatenate(T); C = np.concatenate(C)
    ax.add_collection3d(Poly3DCollection(T, facecolors=C, edgecolor='none'))
    P = T.reshape(-1, 3); lo, hi_ = P.min(0), P.max(0); c = (lo+hi_)/2
    r = max(hi_[0]-lo[0], hi_[1]-lo[1])/2*1.05; h = max(r*0.75, (hi_[2]-lo[2])/2*1.05)
    if r > 60: c[0] = c[1] = 0; r = 85
    ax.set_xlim(c[0]-r, c[0]+r); ax.set_ylim(c[1]-r, c[1]+r); ax.set_zlim(c[2]-h, c[2]+h); ax.set_box_aspect((1, 1, h/r))
    ax.view_init(elev, azim); ax.set_axis_off(); ax.set_title(title, fontsize=10)
    plt.savefig(f'{OUT}/{fn}.png', bbox_inches='tight', pad_inches=0.05); plt.close(fig)
for fn, names, hi, el, az, title in STEPS:
    draw(names, hi, el, az, title, fn)
# open vs closed bottom view
for th, fn, tt in ((0, 'bottom_open', 'Bottom: open, aperture 76 mm'), (2.0, 'bottom_closed', 'Bottom: closed, 0 mm gap')):
    parts['tip'] = ('tip', U([g.pose_jaw(g.tip(), th, a) for a in (0, 120, 240)]))
    draw(['guide', 'tip', 'palm'], ['tip', 'palm'], -89, -90, tt, fn)
# electrode insertion detail (one tip, strip lifted out of its pocket)
parts['t1'] = ('tip', g.tip()); parts['s1'] = ('cu', g.box(g.ELEC['x0']+0.15, g.ELEC['x1']-0.15, -5, 5, -36, 4))
draw(['t1', 's1'], ['t1', 's1'], 20, -35, 'Electrode strip slides into the tip pocket', 'detail_tip_electrode')
parts['pc'] = ('jaw', g.palm_cap()); parts['pw'] = ('cu', (g.cyl(1.6, 6, -6.6) - g.cyl(3, 3.2, -7)).translate([0, 0, 6]))
draw(['pc', 'pw'], ['pc', 'pw'], 35, -60, 'Palm cap + M6 washer electrode', 'detail_palm_cap')
print('done')
