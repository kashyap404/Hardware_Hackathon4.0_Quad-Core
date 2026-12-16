import sys, os, json, math
sys.path.insert(0, '.'); import gen_v6 as g
import numpy as np, trimesh, ezdxf
from shapely.geometry.polygon import orient
OUT = sys.argv[1]
for d in ('laser_dxf', 'print_stl', 'assembly_stl', 'sim/meshes'): os.makedirs(f'{OUT}/{d}', exist_ok=True)
def tm(m): x = m.to_mesh(); return trimesh.Trimesh(np.asarray(x.vert_properties)[:, :3], np.asarray(x.tri_verts))
rep = {'laser': [], 'print': []}
for n, (fn, t, z0) in g.LASER.items():
    p = fn(); doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM; doc.layers.add('CUT', color=1); msp = doc.modelspace()
    for ring in [orient(p, 1.0).exterior] + list(orient(p, 1.0).interiors):
        msp.add_lwpolyline(list(ring.coords)[:-1], close=True, dxfattribs={'layer': 'CUT'})
    doc.saveas(f'{OUT}/laser_dxf/{n}.dxf'); m3 = g.laser_3d(n); tm(m3).export(f'{OUT}/assembly_stl/{n}.stl')
    b = p.bounds; rep['laser'].append(dict(part=n, size=f'{b[2]-b[0]:.0f}x{b[3]-b[1]:.0f}', qty=2, sheet_mm=g.SHEET, mass_g_pair=round(p.area*t/1000*1.19, 1)))
# print orientation + overhang audit + mass estimate
orient_fn = {'P1_bottom_guide_plate': lambda m: m, 'P2_servo_deck_with_perfboard_bay': lambda m: m,
             'P3_jaw_carrier_x3': lambda m: m, 'P4_claw_tip_x3': lambda m: m.rotate([180, 0, 0]), 'P5_horn_adapter': lambda m: m, 'P6_palm_cap': lambda m: m}
infill = {'P1_bottom_guide_plate': 0.25, 'P2_servo_deck_with_perfboard_bay': 0.25, 'P3_jaw_carrier_x3': 1.0, 'P4_claw_tip_x3': 0.35, 'P5_horn_adapter': 0.6, 'P6_palm_cap': 1.0}
qty = {'P3_jaw_carrier_x3': 3, 'P4_claw_tip_x3': 3}
for n, f in g.PRINTED.items():
    m = f(); tm(m).export(f'{OUT}/assembly_stl/{n}.stl')
    mm = orient_fn[n](m); bb = mm.bounding_box(); mm = mm.translate([-(bb[0]+bb[3])/2, -(bb[1]+bb[4])/2, -bb[2]])
    t = tm(mm); t.export(f'{OUT}/print_stl/{n}.stl')
    nrm, c = t.face_normals, t.triangles_center
    idx = np.where((nrm[:, 2] < -0.71) & (c[:, 2] > 0.05))[0]
    span = max([min(s.extents[:2]) for s in t.submesh([idx], append=True).split(only_watertight=False)]) if len(idx) else 0
    shell = min(t.volume, t.area*1.2); mass = 1.27*(shell + (t.volume-shell)*infill[n])/1000
    rep['print'].append(dict(part=n, qty=qty.get(n, 1), infill=f'{int(infill[n]*100)}%', each_g=round(mass, 1),
                             total_g=round(mass*qty.get(n, 1), 1), watertight=t.is_watertight,
                             bodies=len(t.split(only_watertight=False)), max_bridge_mm=round(float(span), 1),
                             bed_size=f'{t.extents[0]:.0f}x{t.extents[1]:.0f}x{t.extents[2]:.0f}'))
# sim meshes
SM = f'{OUT}/sim/meshes'
for n, m in {'guide': g.guide_plate(), 'sdeck': g.servo_deck(), 'top': g.laser_3d('L2_top_arm_plate_3mm_cut2'),
             'cam': g.laser_3d('L1_scroll_cam_3mm_cut2'), 'palm': g.palm_cap(), 'adapter': g.horn_adapter(), 'horn': g.horn_ref(),
             'servo': g.servo_ref(), 'pboard': g.perfboard_ref(), 'gsense': g.gsense_ref(),
             'carrier': g.carrier().translate([g.R_OPEN, 0, 0]), 'tip': g.tip().translate([g.R_OPEN, 0, 0])}.items():
    tm(m).export(f'{SM}/{n}.stl')
H = g.hardware(0); hs = [h[1] for h in H if not h[0].startswith('cam_')]; hc = [h[1] for h in H if h[0].startswith('cam_')]
a = hs[0]
for h in hs[1:]: a += h
tm(a).export(f'{SM}/hw_static.stl')
b = hc[0]
for h in hc[1:]: b += h
tm(b).export(f'{SM}/hw_cam.stl')
json.dump(rep, open(f'{OUT}/weights.json', 'w'), indent=1); print(json.dumps(rep, indent=1))

# nested 3 mm sheet: 2x cam + 2x top
doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM; doc.layers.add('CUT', color=1); msp = doc.modelspace()
cells = [(g.cam2d(), 0, 0), (g.cam2d(), 135, 0), (g.top2d(), 0, 135), (g.top2d(), 161, 135)]
W = H = 0
for p, cx, cy in cells:
    b = p.bounds
    for ring in [orient(p, 1.0).exterior] + list(orient(p, 1.0).interiors):
        msp.add_lwpolyline([(x - b[0] + cx, y - b[1] + cy) for x, y in list(ring.coords)[:-1]], close=True, dxfattribs={'layer': 'CUT'})
    W = max(W, cx + b[2] - b[0]); H = max(H, cy + b[3] - b[1])
doc.saveas(f'{OUT}/laser_dxf/SHEET_3mm_acrylic_ALL_laser_parts.dxf'); print('sheet', round(W), 'x', round(H))
