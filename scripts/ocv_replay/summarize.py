# replay_results.csv + rests.csv -> markdown tables for the PR and docs.
import csv, sys, statistics as st
res = list(csv.DictReader(open(sys.argv[1])))
rests, cur = {}, None
for ln in open(sys.argv[2]):
    f = ln.strip().split(',')
    if f[0] == 'R': cur = int(f[2]); rests[cur] = {'gt': float(f[3]), 's': []}
    else: rests[cur]['s'].append((int(f[1]) / 1000, float(f[2]), int(f[3])))
H = ['2h', '4h', '6h', '8h', '10h']; HS = [2, 4, 6, 8, 10]
def term(ep, h):   # time-weighted mean of the last 10 min before h hours (what the board reads then)
    xs = [(v, w) for t, v, w in rests[ep]['s'] if h * 3600 - 600 <= t < h * 3600]
    return sum(v * w for v, w in xs) / sum(w for v, w in xs) if xs else float('nan')
def f(x): return '—' if x != x else '%+.1f' % x
print('| rest (device, 12 h epoch) | rest per log | bins removed | max % of a window | ' + ' | '.join('%s old / new / ±U' % h for h in H) + ' |')
print('|' + '---|' * (4 + len(H)))
agg = {h: {'old': [], 'new': [], 'term': [], 'cov': [], 'u': []} for h in H}
for ep in rests:
    o = next(r for r in res if int(r['epoch']) == ep and r['pipeline'] == 'old')
    n = next(r for r in res if int(r['epoch']) == ep and r['pipeline'] == 'new')
    clean = float(o['rest_h']) >= 11.9
    cells = []
    for h, hs in zip(H, HS):
        eo, en, u = float(o['P' + h]), float(n['P' + h]), float(n['U' + h])
        mark = '' if eo != eo or en != en else (' ✓' if abs(en) < abs(eo) - 0.05 else ' ✗' if abs(en) > abs(eo) + 0.05 else ' =')
        cells.append('%s / %s%s / %s' % (f(eo), f(en), mark, '—' if u != u else '%.0f' % u))
        if clean and en == en:
            agg[h]['old'].append(abs(eo)); agg[h]['new'].append(abs(en)); agg[h]['u'].append(u); agg[h]['cov'].append(abs(en) <= u)
        if clean: agg[h]['term'].append(abs(term(ep, hs) - rests[ep]['gt']) * 1000)
    print('| %s %d | %.2f h | %s | %s | %s |' % (o['dev'][-4:], ep, float(o['rest_h']), n['removed_bins'], n['max_replaced_pct'], ' | '.join(cells)))
print()
print('| horizon | projections | mean abs err, no filter | mean abs err, filter | median ±U | inside ±U | terminal voltage at that hour, mean abs err |')
print('|---|---|---|---|---|---|---|')
for h in H:
    a = agg[h]
    if not a['new']: continue
    print('| %s | %d of 6 | %.1f mV | %.1f mV | %.0f mV | %d of %d | %.1f mV |' % (h, len(a['new']), st.mean(a['old']), st.mean(a['new']), st.median(a['u']), sum(a['cov']), len(a['cov']), st.mean(a['term'])))
