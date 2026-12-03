"""
make_mock_data.py - SMOKE TEST ONLY.
Writes a tiny SUMO-format network (mock.net.xml) and vehroute file (mock.vehroute.xml) so you can check that
run_experiments.py works on your machine WITHOUT installing SUMO.  This data is synthetic: never report results from it.
"""
import argparse, math, random
import numpy as np, networkx as nx

ap = argparse.ArgumentParser()
ap.add_argument('--out', default='mock'); ap.add_argument('--grid', type=int, default=12)
ap.add_argument('--vehicles', type=int, default=1500); ap.add_argument('--seed', type=int, default=1)
a = ap.parse_args()
rng = random.Random(a.seed); G = a.grid; SP = 150.0

def nid(i, j): return f'n{i}_{j}'
nodes = {nid(i, j): (i * SP, j * SP) for i in range(G) for j in range(G)}
edges = {}
for i in range(G):
    for j in range(G):
        for di, dj in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            k, l = i + di, j + dj
            if 0 <= k < G and 0 <= l < G and rng.random() > 0.05:
                spd = rng.choice([8.33, 13.89]); length = SP * rng.uniform(0.8, 1.2)
                edges[f'e{nid(i, j)}>{nid(k, l)}'] = (nid(i, j), nid(k, l), length, spd)
out_edges = {}
for eid, (f, t, *_r) in edges.items(): out_edges.setdefault(f, []).append(eid)

with open(f'{a.out}.net.xml', 'w') as f:
    f.write('<net version="1.20">\n<location netOffset="0.00,0.00" convBoundary="0,0,2000,2000" origBoundary="0,0,2000,2000" projParameter="!"/>\n')
    for eid, (fr, to, length, spd) in edges.items():
        (x1, y1), (x2, y2) = nodes[fr], nodes[to]
        f.write(f'<edge id="{eid}" from="{fr}" to="{to}" priority="1"><lane id="{eid}_0" index="0" speed="{spd}" length="{length:.2f}" shape="{x1},{y1} {x2},{y2}"/></edge>\n')
    for eid, (fr, to, *_r) in edges.items():
        for nxt in out_edges.get(to, []):
            if edges[nxt][1] != fr:   # no U-turns
                f.write(f'<connection from="{eid}" to="{nxt}" fromLane="0" toLane="0"/>\n')
    f.write('</net>\n')

H = nx.DiGraph()
for eid, (fr, to, length, spd) in edges.items(): H.add_edge(fr, to, eid=eid, t=length / spd, length=length)
nl = list(nodes)
with open(f'{a.out}.vehroute.xml', 'w') as f:
    f.write('<routes>\n'); n = 0
    while n < a.vehicles:
        o, d = rng.sample(nl, 2)
        for u, v, dd in H.edges(data=True): dd['c'] = dd['t'] * rng.lognormvariate(0, 0.35)
        try: p = nx.dijkstra_path(H, o, d, weight='c')
        except nx.NetworkXNoPath: continue
        es = [H[x][y]['eid'] for x, y in zip(p[:-1], p[1:])]
        if len(es) < 8: continue
        t = rng.uniform(0, 3600); dep = t; ex = []
        for e in es:
            t += H[edges[e][0]][edges[e][1]]['t'] * rng.lognormvariate(0.1, 0.25) + (rng.uniform(0, 25) if rng.random() < 0.4 else 0)
            ex.append(t)
        f.write(f'<vehicle id="v{n}" depart="{dep:.2f}" arrival="{t:.2f}"><route edges="{" ".join(es)}" exitTimes="{" ".join(f"{x:.2f}" for x in ex)}"/></vehicle>\n')
        n += 1
    f.write('</routes>\n')
print('wrote', a.out + '.net.xml', a.out + '.vehroute.xml')
