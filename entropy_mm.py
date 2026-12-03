"""
entropy_mm.py  -  library for Entropy-Aware Top-K map matching on SUMO road networks.

Reads a SUMO network (.net.xml / .net.xml.gz) and a SUMO vehroute output (with exit times),
places simulated ANPR cameras on road edges, reconstructs the route between consecutive
camera sightings with several methods, and evaluates accuracy and uncertainty quality.

Observation model: a camera on edge e records a vehicle at the moment it LEAVES e.
A "segment" is the stretch between two consecutive sightings (edge u at time tu, edge v at time tv).
The true path of a segment is the vehicle's edge list from u to v (inclusive); candidates are edge paths
that follow SUMO's allowed connections.  Cost of a path = sum of free-flow times of the edges AFTER u, up to
and including v, which is what the observed gap (tv - tu) measures.
"""
import gzip, itertools, math, random
import xml.etree.ElementTree as ET
from collections import defaultdict, Counter
import numpy as np
import networkx as nx
from scipy.optimize import minimize
from scipy.stats import rankdata

# ----------------------------------------------------------------------------- parsing
def _open(path):
    return gzip.open(path, 'rb') if path.endswith('.gz') else open(path, 'rb')

def _lane_allows_passenger(lane):
    allow, disallow = lane.get('allow'), lane.get('disallow')
    if allow is not None:
        return 'passenger' in allow.split()
    if disallow is not None:
        return 'passenger' not in disallow.split()
    return True

def _parse_shape(s):
    pts = []
    for tok in (s or '').split():
        x, y = tok.split(',')[:2]
        pts.append((float(x), float(y)))
    return pts

class Net:
    def __init__(self):
        self.edges = {}                       # id -> dict(frm,to,length,speed,tt,shape)
        self.conns = defaultdict(set)         # edge id -> set(edge ids reachable next)
        self.location = {}

def load_net(path):
    net = Net()
    with _open(path) as f:
        for _, el in ET.iterparse(f, events=('end',)):
            tag = el.tag
            if tag == 'edge':
                if el.get('function') in (None, 'normal') and el.get('from') is not None:
                    lanes = [l for l in el.findall('lane') if _lane_allows_passenger(l)]
                    if lanes:
                        length = float(lanes[0].get('length'))
                        speed = max(float(l.get('speed')) for l in lanes)
                        net.edges[el.get('id')] = dict(
                            id=el.get('id'), frm=el.get('from'), to=el.get('to'), length=length, speed=speed,
                            tt=length / max(speed, 0.1), shape=_parse_shape(lanes[0].get('shape')))
                el.clear()
            elif tag == 'connection':
                net.conns[el.get('from')].add(el.get('to'))
                el.clear()
            elif tag == 'location':
                net.location = dict(el.attrib)
    return net

def build_line_graph(net):
    """Nodes = road edges; arc a->b exists if SUMO allows driving from a onto b."""
    L = nx.DiGraph()
    L.add_nodes_from(net.edges)
    for a, outs in net.conns.items():
        if a not in net.edges:
            continue
        for b in outs:
            if b in net.edges and b != a:
                L.add_edge(a, b, t=net.edges[b]['tt'], d=net.edges[b]['length'])
    return L

def load_vehroutes(path, valid_edges=None, min_edges=4):
    """Parse SUMO vehroute output written with --vehroute-output.exit-times true."""
    out = []
    with _open(path) as f:
        for _, el in ET.iterparse(f, events=('end',)):
            if el.tag == 'vehicle':
                routes = [r for r in el.iter('route') if r.get('exitTimes')]
                if routes:
                    r = routes[-1]
                    edges = r.get('edges').split()
                    ex = [float(x) for x in r.get('exitTimes').split()]
                    if (len(edges) == len(ex) and len(edges) >= min_edges and
                            (valid_edges is None or all(e in valid_edges for e in edges))):
                        out.append(dict(id=el.get('id'), depart=float(el.get('depart', 0) or 0), edges=edges, exit=ex))
                el.clear()
    return out

# ----------------------------------------------------------------------------- cameras & segments
def choose_cameras(vehicles, density, strategy, rng, fixed=None):
    use = Counter()
    for v in vehicles:
        use.update(set(v['edges']))
    if strategy == 'csv':
        return set(fixed)
    n = max(5, int(round(density * len(use))))
    if strategy == 'busy':
        return {e for e, _ in use.most_common(n)}
    elif strategy == 'random':
        return set(rng.sample(sorted(use), min(n, len(use))))
    raise ValueError(strategy)

def make_segments(veh, cams, rng, miss_rate=0.0, clock_sigma=0.0, min_edges=2):
    segs = []
    for v in veh:
        obs = []
        for i, e in enumerate(v['edges']):
            if e in cams:
                if miss_rate and rng.random() < miss_rate:
                    continue
                t = v['exit'][i] + (rng.gauss(0, clock_sigma) if clock_sigma else 0.0)
                obs.append((i, e, t))
        for (i, u, tu), (j, w, tw) in zip(obs[:-1], obs[1:]):
            truth = v['edges'][i:j + 1]
            if j - i >= min_edges and tw - tu > 1.0 and len(set(truth)) == len(truth):
                segs.append(dict(veh=v['id'], u=u, v=w, dt=tw - tu, truth=truth))
    return segs

# ----------------------------------------------------------------------------- candidates
def path_cost(L, path, key='t'):
    tot = 0.0
    for a, b in zip(path[:-1], path[1:]):
        if not L.has_edge(a, b):
            return None
        tot += L[a][b][key]
    return tot

def get_candidates(L, Lrev, cams, u, v, K=10, ellipse=1.6, prune=True):
    try:
        d_uv, _ = nx.bidirectional_dijkstra(L, u, v, weight='t')
    except (nx.NetworkXNoPath, nx.NodeNotFound):
        return []
    cut = ellipse * d_uv
    df = nx.single_source_dijkstra_path_length(L, u, cutoff=cut, weight='t')
    db = nx.single_source_dijkstra_path_length(Lrev, v, cutoff=cut, weight='t')
    keep = {x for x in df if x in db and df[x] + db[x] <= cut}
    if prune:
        keep -= (cams - {u, v})
    keep |= {u, v}
    S = L.subgraph(keep)
    try:
        return [list(p) for p in itertools.islice(nx.shortest_simple_paths(S, u, v, weight='t'), K)]
    except (nx.NetworkXNoPath, nx.NodeNotFound):
        return []

# ----------------------------------------------------------------------------- features / scoring
FEATURES = ['time_excess', 'length_excess', 'time_misfit', 'edge_count_excess', 'mean_speed', 'popularity']

def featurize(L, net, cands, dt, mu, sigma, counts, own=None):
    T = np.array([path_cost(L, c, 't') for c in cands]); D = np.array([path_cost(L, c, 'd') for c in cands])
    n = np.array([len(c) - 1 for c in cands], float)
    own = own or {}
    spd, pop = [], []
    for c in cands:
        es = c[1:]
        spd.append(np.mean([net.edges[e]['speed'] for e in es]))
        pop.append(np.mean([math.log1p(max(counts.get(e, 0) - own.get(e, 0), 0)) for e in es]))
    X = np.column_stack([
        T / T.min() - 1.0, D / D.min() - 1.0, (np.log(dt / T) - mu) ** 2 / (2 * sigma ** 2),
        n / n.min() - 1.0, np.array(spd), np.array(pop)])
    return X, T

def softmax(s):
    s = s - s.max(); p = np.exp(s); return p / p.sum()

def fit_logit(Xs, ys, scale, l2=1e-2):
    F = Xs[0].shape[1]
    Z = [X / scale for X in Xs]
    def nll(b):
        tot, g = 0.0, np.zeros(F)
        for X, y in zip(Z, ys):
            p = softmax(X @ b)
            tot -= math.log(p[y] + 1e-12); g -= X[y] - p @ X
        return tot + l2 * b @ b, g + 2 * l2 * b
    return minimize(nll, np.zeros(F), jac=True, method='L-BFGS-B').x

# ----------------------------------------------------------------------------- metrics
def auroc(score, label):
    label = np.asarray(label, bool); score = np.asarray(score, float)
    if label.sum() == 0 or (~label).sum() == 0:
        return float('nan')
    r = rankdata(score); n1, n0 = label.sum(), (~label).sum()
    return float((r[label].sum() - n1 * (n1 + 1) / 2) / (n1 * n0))

def ece(conf, ok, bins=10):
    conf = np.asarray(conf); ok = np.asarray(ok, float)
    tot = 0.0
    for b in range(bins):
        m = (conf > b / bins) & (conf <= (b + 1) / bins) if b else (conf <= 1 / bins)
        if m.any():
            tot += m.mean() * abs(ok[m].mean() - conf[m].mean())
    return float(tot)

def jaccard(pred, truth):
    a, b = set(pred[1:]), set(truth[1:])
    return len(a & b) / len(a | b)

def entropy_norm(p):
    if len(p) < 2:
        return 0.0
    return float(-(p * np.log(p + 1e-12)).sum() / math.log(len(p)))

def _nm(vals):
    vals = [v for v in vals if v == v]
    return float(np.mean(vals)) if vals else float('nan')

GAP_BINS = [(2, 3), (4, 8), (9, 15), (16, 10 ** 6)]

def summarize(records):
    """records: list of dicts from run_once (one per repeat). Returns mean/sd over repeats."""
    methods = records[0]['methods'].keys()
    out = {'methods': {}, 'n_segments': [r['n_test'] for r in records], 'n_cams': [r['n_cams'] for r in records],
           'params': records[0].get('params', {})}
    def ms(vals):
        vals = np.array([v for v in vals if v == v], float)
        return [float(vals.mean()), float(vals.std())] if len(vals) else [float('nan'), float('nan')]
    for m in methods:
        o = {'top1': ms([r['methods'][m]['top1'] for r in records]),
             'jaccard': ms([r['methods'][m]['jaccard'] for r in records])}
        if 'auc_Hn' in records[0]['methods'][m]:
            for k in ['recall_in_set', 'auc_Hn', 'auc_1mpmax', 'ece', 'sel50', 'mean_Hn']:
                o[k] = ms([r['methods'][m][k] for r in records])
            o['terciles'] = np.mean([r['methods'][m]['terciles'] for r in records], 0).tolist()
        out['methods'][m] = o
    out['gap_bins'] = {}
    for b in records[0]['gap_bins']:
        out['gap_bins'][b] = {m: _nm([r['gap_bins'][b][m] for r in records if r['gap_bins'][b]['n'] > 0]) for m in list(methods)}
        out['gap_bins'][b]['n'] = int(sum(r['gap_bins'][b]['n'] for r in records))
    return out

# ----------------------------------------------------------------------------- one experimental run
def run_once(L, Lrev, net, vehicles, cams_cfg, seed, K=10, ellipse=1.6, prune=True, miss_rate=0.0,
             clock_sigma=0.0, max_train=600, max_test=1000, train_frac=0.5):
    rng = random.Random(seed)
    vs = list(vehicles); rng.shuffle(vs)
    ntr = int(train_frac * len(vs)); train_v, test_v = vs[:ntr], vs[ntr:]
    cams = choose_cameras(vehicles, cams_cfg['density'], cams_cfg['strategy'], rng, cams_cfg.get('fixed'))
    tr = make_segments(train_v, cams, rng, 0.0, 0.0)           # training data: clean sightings
    te = make_segments(test_v, cams, rng, miss_rate, clock_sigma)
    rng.shuffle(tr); rng.shuffle(te); tr, te = tr[:max_train], te[:max_test]
    if len(tr) < 30 or len(te) < 30:
        raise RuntimeError(f'too few segments (train {len(tr)}, test {len(te)}); add cameras (or raise --densities) or simulate more vehicles')
    # popularity counts and per-vehicle usage from training vehicles only
    counts = Counter(); usage = {}
    for v in train_v:
        counts.update(v['edges']); usage[v['id']] = Counter(v['edges'])
    # fit travel-time ratio from ground truth of training segments
    ratios = []
    for s in tr:
        T = path_cost(L, s['truth'], 't')
        if T and T > 0: ratios.append(math.log(s['dt'] / T))
    mu, sigma = float(np.mean(ratios)), max(float(np.std(ratios)), 0.05)

    def prep(segs, own_lookup):
        out = []
        for s in segs:
            c = get_candidates(L, Lrev, cams, s['u'], s['v'], K, ellipse, prune)
            if not c and prune:
                c = get_candidates(L, Lrev, cams, s['u'], s['v'], K, ellipse, False)
            if not c:
                continue
            X, T = featurize(L, net, c, s['dt'], mu, sigma, counts, own_lookup(s))
            tk = tuple(s['truth']); idx = next((i for i, p in enumerate(c) if tuple(p) == tk), None)
            out.append(dict(s=s, cands=c, X=X, T=T, truth_idx=idx))
        return out
    trp = prep(tr, lambda s: usage.get(s['veh']))
    tep = prep(te, lambda s: None)
    # tune lambda for hand-scored model M1
    best_lam, best_acc = 0.0, -1
    for lam in [0, 1, 2, 4, 8, 16, 32]:
        acc = np.mean([np.argmax(-r['X'][:, 2] - lam * r['X'][:, 0]) == r['truth_idx'] for r in trp if r['truth_idx'] is not None] or [0])
        if acc > best_acc: best_lam, best_acc = lam, acc
    # fit learned conditional-logit M2
    fit = [r for r in trp if r['truth_idx'] is not None and len(r['cands']) > 1]
    scale = np.vstack([r['X'] for r in fit]).std(0) + 1e-9
    beta = fit_logit([r['X'] for r in fit], [r['truth_idx'] for r in fit], scale)

    res = {m: dict(ok=[], jac=[], Hn=[], pmax=[], inset=[], gap=[]) for m in ['B1', 'B2', 'B3', 'M1', 'M2']}
    for r in tep:
        s = r['s']; truth = s['truth']; tk = tuple(truth); c = r['cands']; gap = len(truth) - 1
        preds = {}
        preds['B1'] = nx.dijkstra_path(L, s['u'], s['v'], weight='t')
        preds['B2'] = nx.dijkstra_path(L, s['u'], s['v'], weight='d')
        preds['B3'] = c[int(np.argmin(r['X'][:, 2]))]
        p1 = softmax(-r['X'][:, 2] - best_lam * r['X'][:, 0]); preds['M1'] = c[int(np.argmax(p1))]
        p2 = softmax((r['X'] / scale) @ beta); preds['M2'] = c[int(np.argmax(p2))]
        for m, pred in preds.items():
            d = res[m]; d['ok'].append(tuple(pred) == tk); d['jac'].append(jaccard(pred, truth)); d['gap'].append(gap)
            d['inset'].append(r['truth_idx'] is not None)
        for m, p in [('M1', p1), ('M2', p2)]:
            res[m]['Hn'].append(entropy_norm(p)); res[m]['pmax'].append(float(p.max()))
    out = dict(methods={}, n_test=len(tep), n_cams=len(cams),
               params=dict(mu=mu, sigma=sigma, lam=best_lam, beta=dict(zip(FEATURES, (beta / scale).tolist()))))
    gaps = np.array(res['B1']['gap'])
    for m, d in res.items():
        ok = np.array(d['ok'], float)
        o = dict(top1=float(ok.mean()), jaccard=float(np.mean(d['jac'])))
        if d['Hn']:
            Hn, pm = np.array(d['Hn']), np.array(d['pmax'])
            order = np.argsort(Hn, kind='stable')                 # rank-based so ties never create empty groups
            thirds = np.array_split(order, 3); half = order[: max(1, len(order) // 2)]
            o.update(recall_in_set=float(np.mean(d['inset'])), auc_Hn=auroc(Hn, ok == 0), auc_1mpmax=auroc(1 - pm, ok == 0),
                     ece=ece(pm, ok), sel50=float(ok[half].mean()), mean_Hn=float(Hn.mean()),
                     terciles=[float(ok[t].mean()) for t in thirds])
        out['methods'][m] = o
    out['gap_bins'] = {}
    for lo, hi in GAP_BINS:
        k = f'{lo}-{hi}' if hi < 10 ** 6 else f'{lo}+'
        msk = (gaps >= lo) & (gaps <= hi)
        out['gap_bins'][k] = dict(n=int(msk.sum()), **{m: (float(np.array(res[m]['ok'], float)[msk].mean()) if msk.any() else float('nan')) for m in res})
    return out
