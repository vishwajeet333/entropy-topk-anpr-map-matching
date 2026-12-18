# Route Reconstruction from Sparse ANPR Sightings with Adaptive Search on the Mira Road Network

When two cameras record the same vehicle, which streets did it take between them? This project ranks plausible routes and estimates how much uncertainty remains in that choice. It runs on a CPU using a real [OpenStreetMap](https://www.openstreetmap.org/copyright) road network and traffic simulated in [Eclipse SUMO](https://sumo.dlr.de).

**Main finding.** In the paired experiment, adaptive search reduced median candidate generation time by 30.3% while recovering the same number of exact routes as fixed K = 10. The 95th percentile did not improve. The results below describe one simulated traffic scenario.

## Repository Structure

### Revised experiment

* [paired.py](paired.py) compares candidate budgets, camera policies and feature sets on the same test segments within each condition.
* [test_paired.py](test_paired.py) checks budget thresholds, missed read penalties, uncertainty measures and camera selection.
* [seed2.xml.gz](seed2.xml.gz) contains simulated vehicle routes and edge exit times for the revised experiment.
* [paired.json](paired.json) contains model weights, evaluation metrics, confidence intervals and individual search timings.
* The two CSV files beginning with `paired` contain one row per test segment and method for clean readings and 30% missed readings.
* [REVISION.md](REVISION.md) provides the full command options for regenerating traffic, changing the split seed and extending the experiment.

### Shared tools and original experiments

* [entropy_mm.py](entropy_mm.py) reads SUMO data, builds the directed road graph, generates sightings and implements route scoring and evaluation.
* [osm.net.xml.gz](osm.net.xml.gz) contains the Mira Road and Kashimira network with 2,431 road edges and 6,633 directed connections.
* [run_sumo.py](run_sumo.py) generates trips, assigns routes and runs microscopic traffic simulation.
* [run_experiments.py](run_experiments.py) evaluates the original baselines, camera layouts, missed detections and clock noise.
* [make_figures.py](make_figures.py) plots the original experiment summaries in [results](results/).
* [snap_cameras.py](snap_cameras.py) maps supplied camera coordinates to road edges.
* [make_mock_data.py](make_mock_data.py) generates a synthetic grid for checking the original pipeline.

## Data Scope and Simulation Assumptions

The road geometry comes from OpenStreetMap. SUMO supplies vehicle demand, routes and travel times. Simulated cameras record when a vehicle leaves a monitored edge. The simulator records the full path, allowing an exact comparison with the predicted sequence of edges.

The revised experiment uses 2,005 vehicles from simulation seed 2. Split seed 100 assigns 1,002 vehicles to training and 1,003 to testing. The 99 cameras cover about 5% of edges visited by training vehicles. Test traffic has no role in choosing the camera locations.

The model uses 300 clean training segments. Of these, 282 contain the true route and at least one alternative and contribute to the model fit. Each test condition contains 400 segments. Missing reads can change the endpoints, so comparisons between methods are paired within each condition.

## Setup

Use Python 3.10 or newer. Open Windows Command Prompt in the repository folder and install the dependencies.

```cmd
pip install numpy scipy networkx matplotlib
```

The included simulation file lets you run the revised experiment without installing SUMO. To generate new traffic, install Eclipse SUMO, set `SUMO_HOME` and add its `bin` folder to `PATH`. The reported simulation used SUMO 1.28.0. Install `pyproj` if you need to project longitude and latitude in the camera utility.

## Usage

### 1. Run the unit tests

```cmd
python test_paired.py
```

All four tests should pass before you run the experiment.

### 2. Reproduce the paired experiment

Use a fresh folder so the new results do not overwrite the published files. Run these commands from the repository root in Windows Command Prompt.

```cmd
mkdir reproduction
cd reproduction
copy ..\osm.net.xml.gz .
python ..\paired.py ..\seed2.xml.gz
```

Open `reproduction\paired.json` to inspect the new summary. The CSV files in that folder contain individual predictions. Return to the repository root with the following command.

```cmd
cd ..
```

### 3. Explore the results

In `paired.json`, the keys `0.0` and `0.3` under `runs` identify the two miss rates. Multiply `top1` and `recall` by 100 for percentages. In `uncached_ms`, key `10` represents fixed search and key `0` represents adaptive search. Timings vary by machine and workload.

### 4. Extend the study

See [REVISION.md](REVISION.md) for commands to generate fresh traffic and test additional miss rates and candidate budgets. Use a separate output name for each run. Changing the split seed reuses the same traffic. Changing the simulation seed generates a new traffic realization.

## Methods and Evaluation

### Candidate generation

The search starts with the fastest path between two camera edges. It retains vertices whose minimum travel time through that vertex is at most 1.6 times the fastest travel time. Yen's algorithm then enumerates loopless paths in order of travel time.

Adaptive search uses the transition count of the fastest path, which is available before prediction. The actual route is reserved for evaluation.

<table>
<tr><th>Transitions on the fastest path</th><th>Maximum candidates</th></tr>
<tr><td>Up to 3</td><td>2</td></tr>
<tr><td>4 to 8</td><td>3</td></tr>
<tr><td>9 to 15</td><td>5</td></tr>
<tr><td>16 or more</td><td>10</td></tr>
</table>

### Route ranking

The original study compares the fastest route (B1), shortest distance (B2), travel time matching (B3), a heuristic detour model (M1) and conditional logit ranking (M2).

The revised experiment uses B1 as its baseline. The learned model scores relative travel time, relative distance, time discrepancy, relative transition count, mean speed limit and historical edge popularity. Training excludes each vehicle's own contribution to its popularity feature.

### Camera policies

* **Unpruned search** retains routes through intermediate cameras even when those cameras produced no record.
* **Strict exclusion** removes intermediate camera edges before enumeration. An empty list counts as a failed reconstruction.
* **Soft scoring** multiplies the route weight by 0.10 for each silent intermediate camera before normalization. The assumed miss probability stays fixed in both conditions.

## Results

### Exact route recovery

<table>
<tr><th>Method</th><th>Clean readings</th><th>30% missed readings</th></tr>
<tr><td>Fastest path</td><td>94.75%</td><td>94.50%</td></tr>
<tr><td>Fixed K = 3</td><td>96.00%</td><td>95.75%</td></tr>
<tr><td>Fixed K = 5</td><td>96.00%</td><td>95.75%</td></tr>
<tr><td>Fixed K = 10</td><td>96.25%</td><td>95.75%</td></tr>
<tr><td>Adaptive search</td><td>96.25%</td><td>95.75%</td></tr>
<tr><td>Strict exclusion</td><td>97.25%</td><td>87.50%</td></tr>
<tr><td>Soft scoring</td><td>96.25%</td><td>95.75%</td></tr>
<tr><td>Adaptive search with soft scoring</td><td>96.25%</td><td>95.75%</td></tr>
</table>

Strict exclusion recovered the most routes with clean readings. At 30% missed readings it returned no candidate for 15 segments. Soft scoring matched unpruned ranking in both conditions.

### Candidate generation time

<table>
<tr><th>Search policy</th><th>Median</th><th>Mean</th><th>95th percentile</th></tr>
<tr><td>Fixed K = 10</td><td>21.73 ms</td><td>68.15 ms</td><td>289.37 ms</td></tr>
<tr><td>Adaptive search</td><td>15.15 ms</td><td>59.27 ms</td><td>293.11 ms</td></tr>
</table>

The benchmark alternated execution order across 100 segments in the 30% missed reading condition. It measured uncached candidate generation only. Feature extraction, ranking and model fitting were excluded.

### Uncertainty and candidate recall

At 30% missed readings, fixed K = 10 included the true route in 390 of 400 lists and correctly ranked 383 routes. Adaptive search included the true route in 388 lists and also recovered 383 routes.

For the ten fixed lists that omitted the true route, mean maximum probability was 93.7%. A confident ranking can still be wrong when the correct route is missing.

The four error detection scores are normalized Shannon entropy, the complement of maximum probability, margin uncertainty and Gini impurity. Their AUROC values ranged from 0.840 to 0.845 with missed readings. The experiment provides little evidence for choosing one score over another.

## Scope and Limitations

* The original archive used all vehicles to select camera locations and retried without pruning when the search failed. The revised experiment uses training traffic for placement and records strict search failures. Keep those results separate.
* The revised study covers one network and one traffic realization. Its confidence intervals resample vehicles within that scenario.
* Evaluation excludes repeated edges, gaps shorter than two transitions and elapsed times of one second or less. The reported accuracy applies to eligible segments only.
* The simulator assumes correct vehicle identities. Plate recognition mistakes, correlated camera outages and behavior on other road networks remain open questions.



