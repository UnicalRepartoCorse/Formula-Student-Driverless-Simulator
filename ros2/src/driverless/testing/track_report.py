#!/usr/bin/env python3
"""
Analisi di una prova di track_test.py: tempi local e global, coni, errore dalla raceline, tempi di calcolo.

uso (WSL): python3 src/driverless/testing/track_report.py [cartella track_test_<data>]     (default: l'ultima in ~/driverless_logs)

Solo piste superate. Local = giri lanciati prima della raceline, global = giri completi dopo; esclusi il giro da fermo
e quello di transizione. "Coni" dal simulatore: i global partono dalla pubblicazione, quindi con la transizione.
"""
import csv
import json
import math
import re
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

START_GATE = 3.0   # m, come track_test.py


def read(path):
    return [json.loads(line) for line in open(path, encoding='utf-8')]


def stamp(log, text):
    """Ora dell'ultima riga del log di un nodo che contiene text."""
    return float(re.findall(r'\[(\d+\.\d+)\] \[\w+\]: ' + text, log.read_text(errors='replace'))[-1])


def analyse(args):
    folder, row = args
    folder = folder / row['track']
    rrt = read(sorted(folder.glob('rrt_2*.jsonl'))[-1])      # ultimo tentativo: i nodi ripartono dopo un reset
    solves = [r for r in read(sorted(folder.glob('global_2*.jsonl'))[-1]) if r['type'] == 'solve']
    solve = [r for r in solves if r['ok']][-1]
    switch = stamp(folder / 'pure_pursuit.log', 'Passaggio alla raceline')
    calc = stamp(folder / 'global_node.log', 'Fine del giro')

    t, x, y = np.array([(r['t'], r['x'], r['y']) for r in rrt if r['type'] == 'tick']).T
    gates, travel = [], 0.0
    for i in range(1, len(t)):
        travel += math.hypot(x[i] - x[i - 1], y[i] - y[i - 1])
        if x[i - 1] < 0.0 <= x[i] and abs(y[i]) < START_GATE and travel > 30.0:
            gates.append(t[i - 1] - x[i - 1] / (x[i] - x[i - 1]) * (t[i] - t[i - 1]))
            travel = 0.0
    laps = list(zip(gates, gates[1:]))
    local = [b - a for a, b in laps if b < switch]
    glob = [(a, b) for a, b in laps if a > switch]

    path = np.array(solve['path'])
    path = np.vstack([np.linspace(p, q, 10, endpoint=False) for p, q in zip(path, np.roll(path, -1, axis=0))])
    err = [np.hypot(*(path - (x[i], y[i])).T).min() for i in range(len(t)) if any(a <= t[i] <= b for a, b in glob)]
    plans = [r for r in rrt if r['type'] == 'plan']
    before = [r for r in plans if r['t'] < calc]
    return dict(track=row['track'], local=np.mean(local) if local else math.nan,
                glob=np.mean([b - a for a, b in glob]) if glob else math.nan,
                cones=f"{row['cones_local']}/{row['cones_global']}",
                p95=np.percentile(err, 95) if err else math.nan, max=max(err, default=math.nan),
                rejected=100 * np.mean([not r['accepted'] for r in before]), calc=solve['diag']['time'],
                failed=sum(not r['ok'] for r in solves),
                ms=[r['plan_ms'] for r in before], ms_calc=[r['plan_ms'] for r in plans if calc <= r['t'] <= solve['t']])


def main():
    if len(sys.argv) > 1:
        folder = Path(sys.argv[1]).expanduser()
    else:
        folder = max(Path('~/driverless_logs').expanduser().glob('track_test_*'), default=None)
    if folder is None or not (folder / 'results.csv').exists():
        sys.exit(f'results.csv non trovato in {folder}')
    with open(folder / 'results.csv') as f:
        rows = list(csv.DictReader(f))
    passed = [r for r in rows if r['ok'] == 'True']
    print(f'{folder}: {len(passed)} piste superate su {len(rows)}\n')
    if not passed:
        return
    with Pool(8) as pool:
        results = pool.map(analyse, [(folder, r) for r in passed], chunksize=1)

    print('| Pista | Local (s) | Global (s) | Δ | Coni local/global | Errore p95 / max (m) | Piani rifiutati | Raceline (s) | Falliti prima |')
    print('|---|---:|---:|---:|:---:|:---:|---:|---:|---:|')
    for r in results:
        print(f"| {r['track']} | {r['local']:.2f} | {r['glob']:.2f} | {100 * (r['glob'] / r['local'] - 1):+.1f}% | {r['cones']} "
              f"| {r['p95']:.2f} / {r['max']:.2f} | {r['rejected']:.0f}% | {r['calc']:.1f} | {r['failed']} |")
    print()
    for name, key in (('Replan, guida normale', 'ms'), ('Replan durante il calcolo della raceline', 'ms_calc')):
        ms = np.array([v for r in results for v in r[key]])
        if len(ms):
            print(f'{name}: mediana {np.median(ms):.0f} ms, p95 {np.percentile(ms, 95):.0f}, max {ms.max():.0f}, '
                  f'oltre 100 ms {100 * np.mean(ms > 100):.1f}%')


if __name__ == '__main__':
    main()
