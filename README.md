# Entropy-Aware Top-K Map Matching for Sparse ANPR Camera Networks

A CPU-only trajectory reconstruction and uncertainty-quantification pipeline for sparse Automatic Number Plate Recognition (ANPR) camera networks. Built on real OpenStreetMap road networks and microscopic traffic simulation in [Eclipse SUMO](https://sumo.dlr.de), the pipeline enumerates Top-$K$ feasible routes between consecutive camera sightings, scores candidates with learned or likelihood-based models, and reports normalised Shannon entropy as a per-segment confidence signal.

---

## Repository Structure

| File | Description |
|---|---|
| `entropy_mm.py` | Core library: SUMO network & `vehroute.xml` parsers, directed line-graph builder, camera placement, ellipse/camera-consistency pruning, Top-$K$ path generation, scoring models (`B1`–`B3`, `M1`, `M2`), and evaluation metrics. |
| `run_sumo.py` | Generates microscopic traffic on a SUMO road network (`randomTrips.py` → `duarouter` → `sumo`) with edge exit times (`vehroute.xml`). |
| `run_experiments.py` | Runs multi-repeat training/evaluation across camera densities, placement strategies, and optional robustness sweeps (`--robustness`), saving `results.json`. |
| `make_figures.py` | Generates summary evaluation plots (`figures.png`) from `results/results.json`. |
| `snap_cameras.py` | Optional utility to snap real camera coordinates (`lon,lat` or `x,y` CSV) onto SUMO road edges (`cameras.json`). |
| `make_mock_data.py` | Generates a synthetic grid network and routes for smoke-testing the Python pipeline without SUMO. |
| `osm.net.xml.gz` | OpenStreetMap passenger-road network (Mira Road / Kashimira study area, left-hand traffic) converted via SUMO `netconvert`. |
| `results/` | Saved experiment summary (`results.json`) and generated figures (`figures.png`, `robustness_figures.png`). |

---

## Data Scope and Simulation Assumptions

| Component | Source / Status |
|---|---|
| Road network | **Real** — OpenStreetMap road topology converted by SUMO `netconvert` |
| Vehicle demand, routes & travel times | **Simulated** — generated microscopically in SUMO (signals, queues, car-following) |
| Camera sightings | **Simulated** — sampled from simulated vehicle trajectories (optionally at real sensor coordinates) |
| Route ground truth | **Exact** — directly recorded from the simulator |

This setup evaluates **microscopic traffic simulation on a real road network** rather than real-world ANPR logs. Because raw city-wide ANPR trajectories are rarely public due to privacy constraints, aggregated open datasets such as Cappi et al. (arXiv:2605.18782, Padua ALPR/AVI sensors) can be used for sensor layouts or macroscopic travel-time checks, while ground-truth ANPR records from traffic authorities or project partners can serve as a final real-world validation stage when available. *(Sensor files and observation periods in external datasets should be verified against their published records.)*

---

## Setup

1. **Install Eclipse SUMO** ([sumo.dlr.de](https://sumo.dlr.de)), set the `SUMO_HOME` environment variable, and ensure `sumo` and `duarouter` are available on `PATH`.
2. **Install Python dependencies** (Python 3.10+):
   ```bash
   pip install numpy scipy networkx matplotlib
   ```
   *(Optional, only needed for `lon,lat` projection in `snap_cameras.py`: `pip install pyproj`.)*

---

## Usage

### 1. Smoke Test Without SUMO (Synthetic Pipeline Check)
Generates temporary synthetic data to verify the environment works (for code verification only—do not report synthetic smoke-test results):
```bash
python make_mock_data.py
python run_experiments.py --net mock.net.xml --vehroute mock.vehroute.xml --out out_mock --repeats 2 --densities 0.05 --placements random
```

### 2. Full Pipeline on a Real Road Network
1. **Obtain a SUMO network** (either use the included `osm.net.xml.gz` or export a new area with SUMO's `osmWebWizard.py` selecting passenger vehicles).
2. **Simulate traffic** (aim for at least 2,000–3,000 usable vehicles; add `--dry-run` to preview the underlying SUMO commands):
   ```bash
   python run_sumo.py --net osm.net.xml.gz --out scenario --end 3600 --period 0.6
   ```
3. **Run experiments and robustness sweeps**:
   ```bash
   python run_experiments.py --net osm.net.xml.gz --vehroute scenario/vehroute.xml --out results --robustness
   ```
   Check that `vehicles with usable routes: N` printed at startup is sufficiently large (`200+` minimum, ideally `2,000+`). If `N = 0`, confirm that `vehroute.xml` was generated with `--vehroute-output.exit-times true`.
4. **Generate figures**:
   ```bash
   python make_figures.py --results results/results.json --config random-0.05
   ```
5. **Optional — Use real camera coordinates**:
   Provide camera coordinates in `cameras.csv` (`lon,lat` or `x,y`), snap them to road edges, and run with `--placements csv`:
   ```bash
   python snap_cameras.py --net osm.net.xml.gz --csv cameras.csv --out cameras.json
   python run_experiments.py --net osm.net.xml.gz --vehroute scenario/vehroute.xml --out results_csv --placements csv --cameras-json cameras.json
   ```
   *(A camera snaps to edges within `--tol` metres of the nearest edge so two-way streets can be covered; ensure enough cameras are active to yield at least 30 test segments per repeat.)*

---

## Methods and Evaluation

All methods receive identical camera sightings and train/test splits:

- **`B1`** — Shortest path by free-flow travel time (unpruned full network).
- **`B2`** — Shortest path by road distance. Under exact camera-edge observations, a Newson–Krumm HMM reduces to this baseline, so no separate HMM implementation is required.
- **`B3`** — Top-$K$ candidates ranked by travel-time log-ratio misfit alone (a simplified time-matching stand-in for Qi et al., 2021, without their trained auto-encoder).
- **`M1`** — Top-$K$ scored by travel-time likelihood and free-flow detour penalty ($\mu$, $\sigma$ fitted and $\lambda$ tuned on training segments).
- **`M2`** — Learned conditional-logit model over Top-$K$ candidates using six features (`time_excess`, `length_excess`, `time_misfit`, `edge_count_excess`, `mean_speed`, and leave-one-vehicle-out training `popularity`), producing calibrated candidate probabilities.

**Metrics evaluated:** Top-1 exact route match, edge-level Jaccard overlap, Top-$K$ candidate recall, error-detection AUROC (normalised Shannon entropy $H_{\text{norm}}$ vs. $1 - p_{\max}$), Expected Calibration Error (`ECE`), accuracy by entropy tercile, and 50% selective accuracy (`sel50`). Camera-consistency pruning (excluding candidates that pass unseen cameras) is enabled by default; `--robustness` sweeps missed-read rates (`0%–30%`) with pruning on/off and Gaussian timestamp noise ($\sigma \in \{5, 15, 30\}\text{ s}$).

---

## Scope and Limitations

- **Simulator-trained models:** Training and test vehicles originate from the same SUMO simulation, meaning `M1` and `M2` partially learn the simulator's routing distribution. Real-world ANPR validation remains necessary to confirm generalization.
- **Unmodelled error modes:** Missed detections and timestamp clock noise are simulated; plate OCR misreads (which introduce split or merged vehicle identities) are not.
- **Statistical reporting:** Experiments report mean $\pm$ SD across independent repeats (varying both camera placement and train/test vehicle splits).
