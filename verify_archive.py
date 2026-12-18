"""Check the archived V4 data and selected manuscript values with Python 3."""
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "research"


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def check(condition, label):
    if not condition:
        raise ValueError(label)


manifest = json.loads((DATA / "manifest_sha256.json").read_text())
for name, expected in manifest.items():
    path = DATA / name.replace("\\", "/")
    if path == DATA / "results/robustness.mat" and not path.exists():
        print("Optional full trajectory file absent. Skipping its checksum.")
        continue
    digest = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            digest.update(block)
    check(digest.hexdigest() == expected, f"Changed archive file: {name}")

tables = {n: read_csv(ROOT / f"manuscript/tables/table-{n}.csv") for n in range(1, 9)}
results = DATA / "results"
runs = read_csv(DATA / "original/FinalSummary.csv")
controllers = ["PD", "rNSGAII", "AGEMOEAII", "SMPSO"]
check(len(runs) == 15 and all(r["Status"] == "Completed" for r in runs), "Optimizer runs")
for name in controllers[1:]:
    check(sorted(int(r["Seed"]) for r in runs if r["Algorithm"] == name) == list(range(101, 106)), name)
scenarios = read_csv(results / "scenarios.csv")
rows = read_csv(results / "robustness.csv")
check(len(scenarios) == 134 and len(rows) == 536, "Scenario count")
by_key = {(r["Controller"], r["Scenario"]): r for r in rows}
for family, row in enumerate(tables[3], 1):
    ids = [s["Scenario"] for s in scenarios if int(s["Family"]) == family]
    check(len(set(ids)) == int(row["Count"]), f"Table 3 family {family}")
    for i, name in enumerate(controllers):
        group = [by_key[name, sid] for sid in ids]
        check(all(int(r["Family"]) == family for r in group), "Scenario family")
        if family == 4:
            continue
        number = {1: 5, 2: 7, 3: 6}[family]
        for metric in ["Safe", "Feasible", "Recovered"]:
            count = (sum(math.isfinite(float(r["Recovery_s"])) for r in group)
                     if metric == "Recovered" else sum(int(r[metric]) for r in group))
            check(tables[number][i][metric] == f"{count}/{len(group)}", f"Table {number} {name} {metric}")

for row, printed in zip(read_csv(results / "nominal_regression.csv"), tables[4]):
    for key, label in [("OriginalITAE", "ITAE"), ("OriginalEnergy_J", "Energy (J)")]:
        check(format(float(row[key]), ".6f") == printed[label], f"Table 4 {label}")

baseline = {r["Scenario"]: float(r["Energy_J"]) for r in rows
            if r["Controller"] == "PD" and r["Family"] == "4" and r["Feasible"] == "1"}
for name, printed in zip(controllers[1:], tables[8]):
    common = [(energy, by_key[name, sid]) for sid, energy in baseline.items()
              if by_key[name, sid]["Feasible"] == "1"]
    savings = mean(100 * (energy - float(r["Energy_J"])) / energy for energy, r in common)
    check(len(common) == int(printed["Pairs"]), f"Table 8 pairs for {name}")
    check(format(savings, ".2f") == printed["Saving %"], f"Table 8 saving for {name}")
    print(f"{name}: {len(common)} paired cases, {savings:.2f}% mean energy saving")

refined = read_csv(results / "convergence.csv")
check(len(refined) == 20 and all(r["FeasibilityAgrees"] == "1" for r in refined), "Refinement")
print("Passed archive checks, 15 optimizer runs, 536 evaluations and 20 refinement comparisons.")
