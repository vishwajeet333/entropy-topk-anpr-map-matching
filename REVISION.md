# ICETTI revision
Run from this folder using Python with numpy, scipy and networkx. Original archive results and legacy scripts are preserved for comparison. Use paired.py for the paper follow-up. Tables I-III use results/results.json. Original timing values are manuscript reports. Tables IV-VI use paired.json and paired-*.csv. The pilot is excluded.

    python test_paired.py
    python paired.py seed2.xml.gz --rates 0 .3 --out check

To regenerate the input instead, set SUMO_HOME and add its bin directory to PATH. SUMO 1.28.0 was used.

    python run_sumo.py --net osm.net.xml.gz --seed 2 --out scenario2
    python paired.py scenario2/vehroute.xml --rates 0 .3 --out check

Optional extension (not reported in the paper)

    python paired.py seed2.xml.gz --seed 101 --rates 0 .1 .2 .3 .4 .5 --maxk 20 --out extended

Use --density and --net for additional layouts and corresponding vehicle files. Separate simulation seeds from split seeds. Keep output prefixes unique. Do not pool repeated vehicles as independent samples. Historical scripts use all vehicles for camera placement and allow fallback. Their B2 baseline is distance only, not a general HMM. The revised entry point places cameras on training edges only. Candidates for smaller K use exact prefixes during evaluation. Search timing actually stops enumeration at the requested budget. Zero in uncached_ms means adaptive. Timings fluctuate. The ablations remove popularity, time discrepancy, or all relative cost terms. basic uses time excess and time discrepancy. Soft scoring assumes q=0.1. Strict hard failure counts as wrong. Per-row gap and truth membership are used for analysis only. Risk values follow 25/50/75/100 percent entropy-ranked retention. AUC order is entropy, complement, margin, Gini. Confidence of an empty list is recorded as zero. deltaCI uses a vehicle cluster bootstrap against B1.
