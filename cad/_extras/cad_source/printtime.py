"""Rough FDM time estimate from real slices: 0.2 mm layers, 0.4 nozzle (0.45 line), walls/top/bottom/infill counted per layer."""
import sys, os, math, numpy as np, trimesh
from manifold3d import Manifold as M, Mesh
LW, LH = 0.45, 0.2
PROFILES = {'standard (Ender-3 class)': dict(outer=40, inner=60, solid=60, infill=80, overhead=1.25),
            'fast (Bambu/K1 class)':    dict(outer=150, inner=250, solid=200, infill=270, overhead=1.35)}
def load(path):
    t = trimesh.load(path); return M(Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
def est(path, walls, infill, topbot=4):
    m = load(path); H = m.bounding_box()[5]; n = int(H/LH)
    sl = [m.slice(LH*(i+0.5)) for i in range(n)]
    L = {'outer': 0, 'inner': 0, 'solid': 0, 'infill': 0}
    for i, cs in enumerate(sl):
        if cs.is_empty(): continue
        per = sum(np.sum(np.linalg.norm(np.diff(np.vstack([p, p[:1]]), axis=0), axis=1)) for p in cs.to_polygons())
        L['outer'] += per; L['inner'] += per*(walls - 1)
        core = cs.offset(-walls*LW, 0)
        if core.is_empty(): continue
        a = core.area()
        # solid where within topbot layers of a top or bottom surface
        lo = [sl[j] for j in range(max(0, i - topbot), i)]; hi = [sl[j] for j in range(i + 1, min(n, i + topbot + 1))]
        solid_reg = core
        inner = core
        for o in lo + hi: inner = inner ^ o if not o.is_empty() else M().slice(0)
        if i < topbot or i >= n - topbot: ia = 0
        else: ia = inner.area() if not inner.is_empty() else 0
        L['solid'] += (a - ia)/LW; L['infill'] += ia*infill/LW
    out = {}
    for k, p in PROFILES.items():
        out[k] = p['overhead']*sum(L[x]/p[x] for x in L)/3600
    vol_g = 1.24*(m.volume() if True else 0)/1000
    return out
if __name__ == '__main__':
    for path, w, inf in [(a.split(':')[0], int(a.split(':')[1]), float(a.split(':')[2])) for a in sys.argv[1:]]:
        r = est(path, w, inf); print(os.path.basename(path), {k: round(v, 2) for k, v in r.items()})
