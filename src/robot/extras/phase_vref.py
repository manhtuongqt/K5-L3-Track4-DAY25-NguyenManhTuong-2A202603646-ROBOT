"""Extra experiment (not graded, not used for any choice): TN B grid at another v_ref on the TUNING seeds.

Run from src/robot/:  python extras/phase_vref.py --mssv 2A202603646 --v-ref 0.8
Prints goals / 5 per W x l_d and the worst cte_max per l_d at W = 1.6 m (no wall contact there), so the rule
"goal iff cte_max(l_d) < W/2 - 0.2" can be checked at this speed too. Writes nothing.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import run_all as R  # noqa: E402
from robot_lab.experiments import PHASE_LOOKAHEADS, WIDTHS, phase_map  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--mssv", required=True)
ap.add_argument("--v-ref", type=float, default=0.8)
a = ap.parse_args()
rows = phase_map(R.seeds_for(R.check_mssv(a.mssv))["tuning"], v_ref=a.v_ref)
print(f"v_ref {a.v_ref} m/s, centre line, 5 tuning seeds: goals / 5")
print("W \\ ld " + " ".join(f"{ld:>4}" for ld in PHASE_LOOKAHEADS))
for W in WIDTHS:
    print(f"{W:<6} " + " ".join(f"{sum(r['success'] for r in rows if r['width'] == W and r['lookahead'] == ld):>4}"
                                for ld in PHASE_LOOKAHEADS))
print("worst cte_max (m) at W = 1.6 m: " + ", ".join(
    f"ld {ld}: {max(r['cte_max'] for r in rows if r['width'] == 1.6 and r['lookahead'] == ld):.3f}"
    for ld in PHASE_LOOKAHEADS))
