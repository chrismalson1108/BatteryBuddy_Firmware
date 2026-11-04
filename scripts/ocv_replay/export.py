# rests.json -> rests.csv for replay.cpp. Rest start = the sample after the last
# one with a load (|I| >= 0.5 A) or a charge/no-reading voltage, before the 12 h stamp.
import json, sys
rows = json.load(open(sys.argv[1])); out = open(sys.argv[2], 'w')
for r in rows:
    end = r['epoch_s']; s = [x for x in r['samples'] if x['epoch_s'] <= end]
    st = None
    for x in s:
        if abs(x['amps']) >= 0.5 or x['volts'] > 13.0 or x['volts'] < 10: st = x['epoch_s']
    if st is None:   # no load in the window at all: the rest began before it
        st = s[0]['epoch_s'] - 1
    rs = [x for x in s if x['epoch_s'] > st]
    out.write('R,%s,%d,%.7f,%d\n' % (r['device_id'], end, r['volts'], end - st))
    for i, x in enumerate(rs):
        gap = (rs[i+1]['epoch_s'] - x['epoch_s']) if i + 1 < len(rs) else 10
        out.write('S,%d,%.4f,%d\n' % ((x['epoch_s'] - st) * 1000, x['volts'], max(1, min(120, gap))))
