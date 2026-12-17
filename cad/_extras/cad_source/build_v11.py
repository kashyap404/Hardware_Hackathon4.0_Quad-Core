"""Build all outputs: laser DXFs, print STLs (print orientation), assembly STLs (assembly pose), sim meshes, weights.json."""
import sys, os, json, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import gen_v11 as g
import numpy as np, trimesh, ezdxf
from shapely.geometry.polygon import orient
OUT = sys.argv[1]
for d in ('laser_dxf', 'print_stl', 'assembly_stl', 'sim/meshes'): os.makedirs(f'{OUT}/{d}', exist_ok=True)
def tm(m): x = m.to_mesh(); return trimesh.Trimesh(np.asarray(x.vert_properties)[:, :3], np.asarray(x.tri_verts))
def U(lst):
    o = lst[0]
    for m in lst[1:]: o += m
    return o
def dxf(polys, path):
    doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM; doc.layers.add('CUT', color=1); msp = doc.modelspace()
    for p, dx, dy in polys:
        for ring in [orient(p, 1.0).exterior] + list(orient(p, 1.0).interiors):
            msp.add_lwpolyline([(x + dx, y + dy) for x, y in list(ring.coords)[:-1]], close=True, dxfattribs={'layer': 'CUT'})
    doc.saveas(path)
rep = {'laser': [], 'print': []}
for n, (fn, t, z0) in g.LASER.items():
    p = fn(); dxf([(p, 0, 0)], f'{OUT}/laser_dxf/{n}.dxf'); tm(g.laser_3d(n)).export(f'{OUT}/assembly_stl/{n}.stl')
    b = p.bounds; q = round(t/g.SHEET)
    rep['laser'].append(dict(part=n, qty_note='cut 1', size=f'{b[2]-b[0]:.0f}x{b[3]-b[1]:.0f}', qty=q, sheet_mm=g.SHEET, mass_g_total=round(p.area*t/1000*1.19, 1)))
ORIENT = {'P1_bottom_guide_plate': lambda m: m, 'P2_jaw_carrier_x3': lambda m: m, 'P3_claw_tip_x3': lambda m: m.rotate([180, 0, 0]),
          'P4_servo_deck_with_pillars': lambda m: m}
INFILL = {'P1_bottom_guide_plate': 0.25, 'P2_jaw_carrier_x3': 1.0, 'P3_claw_tip_x3': 0.35, 'P4_servo_deck_with_pillars': 0.3}
QTY = {'P2_jaw_carrier_x3': 3, 'P3_claw_tip_x3': 3}
for n, f in g.PRINTED.items():
    m = f(); tm(m).export(f'{OUT}/assembly_stl/{n}.stl')
    mm = ORIENT[n](m); bb = mm.bounding_box(); mm = mm.translate([-(bb[0]+bb[3])/2, -(bb[1]+bb[4])/2, -bb[2]])
    t = tm(mm); t.export(f'{OUT}/print_stl/{n}.stl')
    nrm, c = t.face_normals, t.triangles_center
    idx = np.where((nrm[:, 2] < -0.71) & (c[:, 2] > 0.05))[0]
    span = max([min(s.extents[:2]) for s in t.submesh([idx], append=True).split(only_watertight=False)]) if len(idx) else 0
    shell = min(t.volume, t.area*1.2); mass = 1.27*(shell + (t.volume-shell)*INFILL[n])/1000
    rep['print'].append(dict(part=n, qty=QTY.get(n, 1), infill=f'{int(INFILL[n]*100)}%', each_g=round(mass, 1),
                             total_g=round(mass*QTY.get(n, 1), 1), watertight=bool(t.is_watertight), bodies=len(mm.decompose()),
                             max_unsupported_span_mm=round(float(span), 1), bed_size=f'{t.extents[0]:.0f}x{t.extents[1]:.0f}x{t.extents[2]:.0f}'))
SM = f'{OUT}/sim/meshes'
H = g.hardware(0)
for n, m in {'guide': g.guide_plate(), 'deck': g.deck(), 'top': g.laser_3d('L2_top_arm_plate_3mm'), 'cam': g.cam_3d(),
             'horn': g.horn_ref(), 'servo': g.servo_ref(), 'pboard': g.perfboard_ref(),
             'gsense': g.gsense_ref(), 'carrier': g.carrier().translate([g.R_OPEN, 0, 0]), 'tip': g.tip().translate([g.R_OPEN, 0, 0]),
             'hw_static': U([h[1] for h in H if not h[0].startswith('horn_')]), 'hw_cam': U([h[1] for h in H if h[0].startswith('horn_')]),
             'hw_jaw': U(g.jaw_hardware(0, 0))}.items():
    tm(m).export(f'{SM}/{n}.stl')
json.dump(rep, open(f'{OUT}/weights.json', 'w'), indent=1); print(json.dumps(rep, indent=1))
cells = [(g.cam2d(), 0, 0), (g.top2d(), 133, 0)]
polys = []; W = Hh = 0
for p, cx, cy in cells:
    b = p.bounds; polys.append((p, cx - b[0], cy - b[1])); W = max(W, cx + b[2] - b[0]); Hh = max(Hh, cy + b[3] - b[1])
dxf(polys, f'{OUT}/laser_dxf/SHEET_3mm_acrylic_ALL_laser_parts.dxf'); print('sheet', round(W), 'x', round(Hh))
