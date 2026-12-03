"""make_figures.py - plots from results/results.json:  python make_figures.py --results results/results.json"""
import argparse, json, os
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt

ap = argparse.ArgumentParser(); ap.add_argument('--results', required=True); ap.add_argument('--config', help='config key for panels b-d (default: first)')
a = ap.parse_args()
R = json.load(open(a.results)); keys = [k for k in R if not k.startswith('robust')]; cfg = a.config or keys[0]
names = {'B1': 'Shortest\n(time)', 'B2': 'Shortest\n(dist., NK-HMM)', 'B3': 'Top-K +\ntime match', 'M1': 'M1 scored\nTop-K', 'M2': 'M2 learned\nlogit'}
col = {'B1': '#9aa5b1', 'B2': '#c4cbd3', 'B3': '#e0b36a', 'M1': '#2f6fb0', 'M2': '#1b4a7a'}
fig, ax = plt.subplots(2, 2, figsize=(11, 7.5))
# (a) top-1 by method and camera config
w = 0.8 / len(keys)
for i, k in enumerate(keys):
    ms = list(R[k]['methods']); x = np.arange(len(ms)) + (i - (len(keys) - 1) / 2) * w
    ax[0, 0].bar(x, [R[k]['methods'][m]['top1'][0] * 100 for m in ms], w, yerr=[R[k]['methods'][m]['top1'][1] * 100 for m in ms], capsize=2, label=k)
ax[0, 0].set_xticks(np.arange(len(ms))); ax[0, 0].set_xticklabels([names[m] for m in ms], fontsize=8); ax[0, 0].set_ylabel('Top-1 exact match (%)'); ax[0, 0].legend(fontsize=7); ax[0, 0].set_title('(a) Accuracy by method and camera setup')
# (b) accuracy by gap bin
gb = R[cfg]['gap_bins']; bins = list(gb); x = np.arange(len(bins)); ms = ['B1', 'B3', 'M1', 'M2']
for i, m in enumerate(ms):
    ax[0, 1].bar(x + (i - 1.5) * 0.2, [gb[b][m] * 100 for b in bins], 0.2, label=m, color=col[m])
ax[0, 1].set_xticks(x); ax[0, 1].set_xticklabels([f'{b} edges\n(n={gb[b]["n"]})' for b in bins], fontsize=8); ax[0, 1].legend(fontsize=7); ax[0, 1].set_ylabel('Top-1 (%)'); ax[0, 1].set_title(f'(b) Accuracy vs gap length [{cfg}]')
# (c) entropy terciles
for i, m in enumerate(['M1', 'M2']):
    ax[1, 0].bar(np.arange(3) + (i - 0.5) * 0.35, np.array(R[cfg]['methods'][m]['terciles']) * 100, 0.35, label=m, color=col[m])
ax[1, 0].set_xticks(range(3)); ax[1, 0].set_xticklabels(['Low entropy', 'Mid', 'High entropy']); ax[1, 0].set_ylabel('Top-1 (%)'); ax[1, 0].legend(); ax[1, 0].set_title('(c) Accuracy by entropy tercile')
# (d) error detection AUROC
ms = ['M1', 'M2']; x = np.arange(len(keys))
for i, m in enumerate(ms):
    ax[1, 1].bar(x + (i - 1.5) * 0.2, [R[k]['methods'][m]['auc_Hn'][0] for k in keys], 0.2, label=f'{m}: entropy', color=col[m])
    ax[1, 1].bar(x + (i + 0.5) * 0.2, [R[k]['methods'][m]['auc_1mpmax'][0] for k in keys], 0.2, label=f'{m}: 1 - p_max', color=col[m], alpha=0.45)
ax[1, 1].axhline(0.5, color='k', lw=0.8, ls='--'); ax[1, 1].set_xticks(x); ax[1, 1].set_xticklabels(keys, fontsize=7, rotation=20); ax[1, 1].set_ylim(0.4, 1.0)
ax[1, 1].set_ylabel('AUROC (flagging wrong segments)'); ax[1, 1].legend(fontsize=6.5); ax[1, 1].set_title('(d) Entropy vs 1 - p_max as error detector')
plt.tight_layout(); out = os.path.join(os.path.dirname(a.results), 'figures.png'); plt.savefig(out, dpi=180); print('saved', out)
