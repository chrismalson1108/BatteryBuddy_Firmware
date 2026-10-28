# Pull the samples behind each 12 h ocv_readings row (read-only, via bb-read).
import json, subprocess, sys
OUT = sys.argv[1]
rows = json.loads(subprocess.check_output(["bb-read", "ocv_readings?select=device_id,epoch_s,volts,temp_c,rested_s&rested_s=eq.43200&order=epoch_s"]))
for r in rows:
    dev, end = r["device_id"], r["epoch_s"]
    start = end - 43200 - 3600   # an hour of lead-in, to find the load coming off
    got, off = [], 0
    while True:
        q = f"samples?select=epoch_s,volts,amps,temp_c&device_id=eq.{dev}&epoch_s=gte.{start}&epoch_s=lte.{end+600}&order=epoch_s&limit=1000&offset={off}"
        page = json.loads(subprocess.check_output(["bb-read", q]))
        got += page
        if len(page) < 1000: break
        off += 1000
    r["samples"] = got
    print(dev, end, r["volts"], len(got), file=sys.stderr)
json.dump(rows, open(OUT, "w"))
