"""Replay all S04 frames at the production budget and record cold-start rejects."""
import csv
import ctypes as C
import math
import sys
import subprocess
from collections import Counter
from pathlib import Path

from replay import F, Input, Output, Workspace, convert, load


def run_mode(mode):
    library = C.CDLL(str(Path(sys.argv[1]).resolve()))
    solve = library.ctrl_osqp_solve
    solve.argtypes = [C.POINTER(Workspace), C.POINTER(Input), C.POINTER(F), C.POINTER(Output)]
    rows = []
    counts = Counter()
    for corpus in sorted(Path(__file__).with_name("corpus").glob("*.npz")):
        data = load(corpus)
        previous = None
        for index, (case,) in enumerate(data["case"]):
            if case != previous or mode != "warm160":
                state = Workspace(4000 if mode == "cold4000" else 160, 1)
            expected = data["class"][index][0] if "class" in data else "feas"
            problem = convert(data, index, len(rows))
            candidate = Output()
            assert solve(C.byref(state), C.byref(problem), None, C.byref(candidate)) == 0
            assert candidate.tick == problem.tick
            force = torque = gap = 0.0
            if candidate.status == 1:
                assert expected == "feas" and candidate.flags & 1
                x = list(candidate.x)
                for row, (lo, hi) in enumerate(zip(data["l"][index], data["u"][index])):
                    value = math.fsum(data["A"][index][8*row+j]*x[j] for j in range(8))
                    error = max(0.0, lo-value, value-hi)
                    if row % 6 < 4:
                        force = max(force, error)
                    else:
                        torque = max(torque, error)
                if "x_ref" in data:
                    def objective(y):
                        return math.fsum(y[j]*(data["g"][index][j] + .5*math.fsum(
                            data["H"][index][8*j+k]*y[k] for k in range(8))) for j in range(8))
                    gap = abs(objective(x)-objective(data["x_ref"][index]))
                assert force <= .003 and torque <= .0005 and gap <= .001
            else:
                assert not candidate.flags & 1 and not any(candidate.x) and state.cold
            counts[expected, candidate.status] += 1
            rows.append((mode, corpus.name, index, case, expected, candidate.status,
                         candidate.iters, force, torque, gap))
            previous = case
    reference = {("feas", 1): 240, ("infeas", 4): 1, ("invalid", 6): 1}
    if mode == "cold160":
        reference[("feas", 1)] -= 2
        reference[("feas", 2)] = 2
    assert counts == reference, (mode, counts)
    print(mode, dict(counts), file=sys.stderr)
    return rows


def main():
    if len(sys.argv) == 4:
        csv.writer(sys.stdout).writerows(run_mode(sys.argv[3]))
        return
    rows = []
    for mode in ("warm160", "cold160", "cold4000"):
        result = subprocess.check_output([sys.executable, __file__, *sys.argv[1:], mode], text=True)
        rows.extend(csv.reader(result.splitlines()))
    with open(sys.argv[2], "w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("mode", "corpus", "index", "case", "expected", "status", "iterations",
                         "force_violation_N", "torque_violation_Nm", "objective_gap"))
        writer.writerows(rows)


if __name__ == "__main__":
    main()
