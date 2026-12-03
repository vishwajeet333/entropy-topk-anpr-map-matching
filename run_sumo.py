"""
run_sumo.py - generate traffic on a SUMO network and record every vehicle's true route with edge exit times.

Prerequisite: SUMO installed (https://sumo.dlr.de), SUMO_HOME set, and a network file (*.net.xml or *.net.xml.gz).
Easiest way to get a real-city network: run  python "%SUMO_HOME%\\tools\\osmWebWizard.py"  (Windows) or
python $SUMO_HOME/tools/osmWebWizard.py, pick your area, tick 'Passenger cars', press Generate Scenario.
Use the net file it creates (osm.net.xml.gz) as --net below.

  python run_sumo.py --net osm.net.xml.gz --out scenario --end 3600 --period 0.6

Steps: randomTrips.py -> duarouter (with random edge-weight disturbance, so drivers do not all take the same route)
       -> sumo (microscopic simulation: signals, queues, car following) with --vehroute-output.exit-times.
Add --dry-run to print the three commands without running them.
"""
import argparse, os, shutil, subprocess, sys

ap = argparse.ArgumentParser()
ap.add_argument('--net', required=True); ap.add_argument('--out', default='scenario')
ap.add_argument('--end', type=int, default=3600, help='simulated seconds of vehicle departures')
ap.add_argument('--period', type=float, default=0.6, help='seconds between departures (smaller = more traffic)')
ap.add_argument('--min-distance', type=float, default=1500, help='minimum straight-line trip length in metres')
ap.add_argument('--fringe-factor', type=float, default=5, help='>1 makes trips start/end more often at the network border')
ap.add_argument('--random-factor', type=float, default=2.0, help='duarouter route diversity (edge weights x U[1,F))')
ap.add_argument('--seed', type=int, default=1); ap.add_argument('--dry-run', action='store_true')
a = ap.parse_args()

home = os.environ.get('SUMO_HOME')
def exe(name):
    p = shutil.which(name) or (os.path.join(home, 'bin', name) if home else None)
    if p and (os.path.exists(p) or os.path.exists(p + '.exe')): return p
    if a.dry_run: return name
    raise SystemExit(f'cannot find "{name}". Install SUMO and set SUMO_HOME (and add its bin folder to PATH).')
rt = os.path.join(home, 'tools', 'randomTrips.py') if home else 'randomTrips.py'
if not a.dry_run and not os.path.exists(rt): raise SystemExit('SUMO_HOME is not set or randomTrips.py is missing')
os.makedirs(a.out, exist_ok=True)
trips, routes, vr = (os.path.join(a.out, n) for n in ['trips.trips.xml', 'routes.rou.xml', 'vehroute.xml'])
cmds = [
    [sys.executable, rt, '-n', a.net, '-o', trips, '-b', '0', '-e', str(a.end), '-p', str(a.period), '--seed', str(a.seed),
     '--min-distance', str(a.min_distance), '--fringe-factor', str(a.fringe_factor), '--vehicle-class', 'passenger',
     '--prefix', 'v', '--trip-attributes', 'departLane="best"'],
    [exe('duarouter'), '-n', a.net, '--route-files', trips, '-o', routes, '--weights.random-factor', str(a.random_factor),
     '--seed', str(a.seed), '--ignore-errors', 'true', '--no-warnings', 'true'],
    [exe('sumo'), '-n', a.net, '-r', routes, '-b', '0', '-e', str(a.end + 3600), '--seed', str(a.seed),
     '--vehroute-output', vr, '--vehroute-output.exit-times', 'true', '--vehroute-output.sorted', 'true',
     '--no-step-log', 'true', '--no-warnings', 'true', '--time-to-teleport', '300'],
]
for c in cmds:
    print('>', ' '.join(f'"{x}"' if ' ' in x else x for x in c))
    if not a.dry_run: subprocess.run(c, check=True)
if not a.dry_run: print(f'\nDone. Next: python run_experiments.py --net {a.net} --vehroute {vr} --out results')
