"""
snap_cameras.py - turn real camera coordinates into SUMO road edges (use REAL camera locations in the experiments).

CSV columns:  lon,lat   (needs the net to have a projection and `pip install pyproj`)   or   x,y (SUMO network metres).
Output JSON {"edges": [...]} for  run_experiments.py --placements csv --cameras-json cameras.json

  python snap_cameras.py --net osm.net.xml.gz --csv cameras.csv --out cameras.json

Real sensors usually watch one direction; the road network has one edge per direction. By default every edge within
--tol metres of the closest one is kept (so both directions of a two-way street are covered). Use --tol 0 for the closest only.
"""
import argparse, csv, json, math
import entropy_mm as E

ap = argparse.ArgumentParser()
ap.add_argument('--net', required=True); ap.add_argument('--csv', required=True); ap.add_argument('--out', default='cameras.json')
ap.add_argument('--tol', type=float, default=5.0); ap.add_argument('--max-dist', type=float, default=50.0)
a = ap.parse_args()
net = E.load_net(a.net)
rows = list(csv.DictReader(open(a.csv)))
cols = rows[0].keys()
if 'lon' in cols:
    try: from pyproj import Proj
    except ImportError: raise SystemExit('lon/lat input needs pyproj:  pip install pyproj')
    proj = net.location.get('projParameter', '!')
    if proj == '!': raise SystemExit('this network has no geographic projection; give x,y columns instead')
    ox, oy = (float(v) for v in net.location['netOffset'].split(','))
    P = Proj(proj, preserve_units=True)
    pts = []
    for r in rows:
        x, y = P(float(r['lon']), float(r['lat'])); pts.append((x + ox, y + oy))
else:
    pts = [(float(r['x']), float(r['y'])) for r in rows]

def dist_pt_seg(p, a_, b_):
    (px, py), (ax, ay), (bx, by) = p, a_, b_
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

chosen, report = set(), []
for k, p in enumerate(pts):
    dists = []
    for eid, e in net.edges.items():
        sh = e['shape']
        if len(sh) >= 2: dists.append((min(dist_pt_seg(p, sh[i], sh[i + 1]) for i in range(len(sh) - 1)), eid))
    dists.sort(); best = dists[0][0]
    if best > a.max_dist:
        report.append(f'camera {k}: nearest edge is {best:.0f} m away (> {a.max_dist:.0f} m), skipped'); continue
    keep = [eid for d, eid in dists if d <= best + a.tol][:4]
    chosen.update(keep); report.append(f'camera {k}: {best:.1f} m -> {", ".join(keep)}')
print('\n'.join(report)); print(f'{len(chosen)} edges for {len(pts)} cameras')
json.dump({'edges': sorted(chosen)}, open(a.out, 'w'), indent=1)
