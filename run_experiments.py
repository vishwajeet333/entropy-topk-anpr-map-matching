"""
run_experiments.py - evaluate route reconstruction between ANPR sightings on a SUMO network.

Example (after run_sumo.py):
  python run_experiments.py --net scenario/net.net.xml --vehroute scenario/vehroute.xml --out results
Methods compared (all see exactly the same sightings):
  B1  shortest path by free-flow time (full network)
  B2  shortest path by distance. A Newson-Krumm HMM with exact camera observations reduces to this.
  B3  Top-K candidates + travel-time matching (simplified Qi et al.-style selector, no auto-encoder)
  M1  Top-K scored by travel-time likelihood + detour penalty (parameters FITTED on training vehicles)
  M2  Top-K with learned conditional-logit probabilities (features: time/length excess, time misfit, ...)
Entropy of M1/M2 probabilities is evaluated as an error detector (AUROC) against 1-p_max, plus calibration (ECE).
"""
import argparse, json, os, time
import numpy as np
import entropy_mm as E

ap = argparse.ArgumentParser()
ap.add_argument('--net', required=True); ap.add_argument('--vehroute', required=True)
ap.add_argument('--out', default='results'); ap.add_argument('--repeats', type=int, default=5)
ap.add_argument('--densities', type=float, nargs='+', default=[0.02, 0.05, 0.10], help='fraction of used road edges that get a camera')
ap.add_argument('--placements', nargs='+', default=['random', 'busy'], choices=['random', 'busy', 'csv'])
ap.add_argument('--cameras-json', help='edge ids from snap_cameras.py (placement csv)')
ap.add_argument('--k', type=int, default=10); ap.add_argument('--ellipse', type=float, default=1.6)
ap.add_argument('--max-train', type=int, default=600); ap.add_argument('--max-test', type=int, default=1000)
ap.add_argument('--robustness', action='store_true', help='also sweep missed reads, clock error, pruning on/off (random placement, middle density)')
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

t0 = time.time()
net = E.load_net(a.net); L = E.build_line_graph(net); Lrev = L.reverse(copy=False)
veh = E.load_vehroutes(a.vehroute, valid_edges=set(net.edges))
print(f'network: {len(net.edges)} edges, {L.number_of_edges()} connections | vehicles with usable routes: {len(veh)} ({time.time()-t0:.0f}s)')
if len(veh) < 200: print('WARNING: very few vehicles; results will be unreliable. Simulate more traffic.')

def experiment(tag, cfg, **kw):
    recs = []
    for r in range(a.repeats):
        t1 = time.time()
        recs.append(E.run_once(L, Lrev, net, veh, cfg, seed=100 + r, K=a.k, ellipse=a.ellipse,
                               max_train=a.max_train, max_test=a.max_test, **kw))
        print(f'  [{tag}] repeat {r+1}/{a.repeats}: {recs[-1]["n_test"]} test segments, {recs[-1]["n_cams"]} cameras ({time.time()-t1:.0f}s)', flush=True)
    return E.summarize(recs)

def show(tag, S):
    print(f'\n=== {tag} | test segments per repeat ~{int(np.mean(S["n_segments"]))}, cameras ~{int(np.mean(S["n_cams"]))} ===')
    print(f'{"method":6s} {"top-1 %":>12s} {"jaccard":>12s} {"in-set %":>9s} {"AUROC H":>10s} {"AUROC 1-pmax":>13s} {"ECE":>7s} {"sel50 %":>8s}')
    for m, o in S['methods'].items():
        ex = f'{o["recall_in_set"][0]*100:9.1f} {o["auc_Hn"][0]:10.3f} {o["auc_1mpmax"][0]:13.3f} {o["ece"][0]:7.3f} {o["sel50"][0]*100:8.1f}' if 'auc_Hn' in o else ''
        print(f'{m:6s} {o["top1"][0]*100:6.1f}+-{o["top1"][1]*100:4.1f} {o["jaccard"][0]:7.3f}+-{o["jaccard"][1]:.3f} {ex}')

results = {}
for pl in a.placements:
    for dens in a.densities:
        if pl == 'csv':
            if not a.cameras_json: raise SystemExit('--cameras-json required for placement csv')
            cfg = dict(density=0, strategy='csv', fixed=json.load(open(a.cameras_json))['edges']); tag = 'csv-cameras'
            if dens != a.densities[0]: continue
        else:
            cfg = dict(density=dens, strategy=pl); tag = f'{pl}-{dens:g}'
        S = experiment(tag, cfg); results[tag] = S; show(tag, S)
if a.robustness:
    cfg = dict(density=a.densities[len(a.densities) // 2], strategy='random')
    for miss in [0.0, 0.1, 0.2, 0.3]:
        for prune in [True, False]:
            tag = f'robust-miss{miss:g}-prune{int(prune)}'; S = experiment(tag, cfg, miss_rate=miss, prune=prune); results[tag] = S; show(tag, S)
    for clk in [5.0, 15.0, 30.0]:
        tag = f'robust-clock{clk:g}s'; S = experiment(tag, cfg, clock_sigma=clk); results[tag] = S; show(tag, S)
json.dump(results, open(os.path.join(a.out, 'results.json'), 'w'), indent=1)
print(f'\nsaved {a.out}/results.json  (total {time.time()-t0:.0f}s)')
