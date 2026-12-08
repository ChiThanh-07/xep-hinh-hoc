import sys, time, json
from common import load
from blf_proto import solve_n
idx = int(sys.argv[1]); rots = json.loads(sys.argv[2]); order = sys.argv[3]; pairs = sys.argv[4] == "1"
crit = sys.argv[5] if len(sys.argv) > 5 else "right"
r = solve_n(load(idx), rots, order, pairs, crit=crit)
print(idx, rots, order, pairs, crit, json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}))
