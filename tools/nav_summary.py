import re, sys, collections

def start_time():
    for line in open('/tmp/bt.log'):
        if 'navigating to (-0.88' in line:
            m = re.search(r'\[INFO\] \[(\d+)\.', line)
            if m:
                return float(m.group(1))
    sys.exit('no "navigating to (-0.88" line in /tmp/bt.log')

S = start_time()
byb = collections.defaultdict(lambda: collections.defaultdict(list))
for line in open('/tmp/nav_trace.csv'):
    p = line.strip().split(',')
    if len(p) < 4:
        continue
    try:
        t = float(p[0])
    except ValueError:
        continue
    if not S <= t < S + 250:
        continue
    d = {}
    for kv in p[2:]:
        if '=' in kv:
            k, v = kv.split('=', 1)
            d[k] = float(v)
    d['t'] = t
    byb[int((t - S) // 10)][p[1]].append(d)
for b in sorted(byb):
    rows = sorted((r for rs in byb[b].values() for r in rs), key=lambda r: r['t'])
    dt = rows[-1]['t'] - rows[0]['t']
    rtf = (rows[-1]['sim'] - rows[0]['sim']) / dt if dt > 0 else float('nan')
    line = f't+{b*10:3d}s rtf={rtf:.2f}'
    for topic, rs in sorted(byb[b].items()):
        vx = sum(abs(r['vx']) for r in rs) / len(rs)
        wz = sum(abs(r['wz']) for r in rs) / len(rs)
        pos = f" xy=({rs[-1]['x']:.2f},{rs[-1]['y']:.2f}) yaw={rs[-1]['yaw']:.2f}" if 'x' in rs[-1] else ''
        line += f' | {topic.split("/")[-1]} |vx|={vx:.2f} |wz|={wz:.2f}{pos}'
    print(line)
