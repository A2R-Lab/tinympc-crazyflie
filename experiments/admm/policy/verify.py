"""Check the saturation table and score the desktop policy without an aircraft."""
import csv
from pathlib import Path
import sys
import numpy as np

base = Path(__file__).resolve().parent
table = base / "04-saturation-table.tex"
with (base/"stm32.csv").open() as stream:
    rows = list(csv.DictReader(stream))
assert len(rows) == 340 and sum(int(r["reps"]) for r in rows) == 510
eligible = [r for r in rows if int(r["reps"]) >= 3 and float(r["max_ms"]) < 10]
assert len(eligible) == 52
def best(records, key):
    row = min(records, key=lambda r: float(r[key]))
    return row["method"], int(row["iterations"])
assert best(eligible, "entry_mae") == ("S+R+D", 14)
assert best(eligible, "exit_mae") == best(eligible, "trans_mae") == ("S+R+A", 11)
assert best([r for r in eligible if r["method"].startswith("R31 ")], "trans_mae") == ("R31 S+R", 14)
count = 0
for line in table.read_text().splitlines():
    if not line.startswith(("Taylor &", "Exact &")):
        continue
    fields = line.split(r"\\")[0].replace(r"\textbf{", "").replace("}", "").split("&")
    cache, method, budget, *values = (x.strip() for x in fields)
    method = ("R31 " if cache == "Taylor" else "") + method
    row, = [r for r in eligible if r["method"] == method and r["iterations"] == budget]
    expected = [f"{float(row[k]):.3f}" for k in ("mean_ms", "max_ms")]
    expected += [f"{1000*float(row[k]):.3f}" for k in ("entry_mae", "exit_mae", "trans_mae")]
    assert values == expected + [row["trans_pass"] + "/20"], (method, budget, values, expected)
    count += 1
assert count == 9
print("Table II matches the onboard summaries.")
with (base/"reference.csv").open() as stream:
    cases = list(csv.DictReader(stream))
ref = np.array([[float(r[f"u{i}"]) for i in range(1, 5)] for r in cases])
# Reconstruct active sides from the reference and reset comparisons at clip boundaries.
bits = np.array([1, 2, 4, 8])
state = (ref <= 1e-6) @ bits + (ref >= 1-1e-6) @ (16*bits)
previous = np.roll(state, 1)
starts = [i == 0 or r["window"] != cases[i-1]["window"] for i,r in enumerate(cases)]
previous[starts] = 0
entry = (state & ~previous) != 0
exit_mask = (previous & ~state) != 0
change = entry | exit_mask
phases = np.select([entry,exit_mask,state!=0],["entry","exit","held"],default="free")
assert list(phases) == [r["phase"] for r in cases]
assert [sum(phases==k) for k in ("entry","exit","held","free")] == [11,9,19,34]
path = sys.argv[1] if len(sys.argv) > 1 else base/"policy.csv"
out = np.loadtxt(path, skiprows=1, delimiter=",").reshape(4,73,10)
assert np.all(out[:,:,0] == np.arange(4)[:,None]) and np.all(out[:,:,1] == np.arange(73))
u = out[:,:,6:]
assert np.isfinite(u).all() and u.min() >= 0 and u.max() <= 1
gate = out[3,:,2] != out[3,:,3]
assert not out[3,~gate,4].any()
err = np.linalg.norm(u-ref,axis=2)
for i, label in enumerate(("S", "S+R", "S+R+A", "Active-set policy")):
    print(label, "sweeps", 365+int(out[i,:,4].sum()), "transition error",err[i,change].mean(),
          "all-step error",err[i].mean())
print("On-time triggers", int(sum(gate & entry)), "entries and",int(sum(gate & exit_mask)),"exits")
if len(sys.argv) == 1:
    assert np.flatnonzero(gate ^ change).tolist() == [23,24,55]
    assert out[:,:,4].sum(axis=1).tolist() == [0,0,40,9]
    assert np.allclose(err[:,change].mean(axis=1),[.008122,.008961,.006936,.007389],atol=6e-7)
    assert np.allclose(err.mean(axis=1),[.008139,.009390,.007442,.008910],atol=6e-7)
