import csv, glob, math, os, sys
p = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(os.path.expanduser('~/mission_logs/batch_*/results.csv')))[-1]
rows = list(csv.DictReader(open(p)))
n = len(rows)
ok = [r for r in rows if r['result'] == 'SUCCESS']
k = len(ok)
z = 1.96
ph = k / n
d = 1 + z * z / n
c = (ph + z * z / (2 * n)) / d
h = z * math.sqrt(ph * (1 - ph) / n + z * z / (4 * n * n)) / d
print(p)
print(f'runs={n} success={k} ({100*ph:.0f}%, 95% CI {100*(c-h):.0f}-{100*(c+h):.0f}%)')
times = sorted(int(r['wall_s']) for r in ok)
if times:
    print(f'median wall time of successful runs: {times[len(times)//2]} s')
for col in ('pre_grasp_attempts', 'descent_failures', 'missed_grasps', 'place_failures', 'nav_timeouts'):
    print(col, 'total', sum(int(r[col]) for r in rows))
