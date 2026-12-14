"""Check Section 4.3 using only the distributed data and the Python standard library."""
import csv
import json
import math
import struct
from pathlib import Path
import xml.etree.ElementTree as ET

DATA = Path(__file__).resolve().parents[1]/"results/aggregate/sec43_ikflow"


def rows(stem, unique):
    with (DATA/(stem+".csv")).open(encoding="utf-8", newline="") as handle:
        result = list(csv.DictReader(handle))
    assert result and not any(None in x or None in x.values() for x in result)
    assert len({tuple(r[k] for k in unique.split()) for r in result}) == len(result), stem
    return result


def test_fk():
    data = rows("fig04a_fk", "method K")
    targets = rows("fk_target_counts", "fk_index K")
    assert len(data)==9 and len(targets)==3000
    assert {r["method"] for r in data}=={"Uniform", "Untrained", "Ours"}
    for row in data:
        key, k = row["method"], int(row["K"])
        assert k in (1,10,175)
        counts = [int(r[key]) for r in targets if int(r["K"]) == k]
        assert len(counts)==1000 and all(0<=n<=k for n in counts)
        assert sum(counts)==int(row["valid"])
        assert sum(c>0 for c in counts)==int(row["solved"])
        assert int(row["solved"])/1000==float(row["success_rate"])
        assert sum(counts)/(1000*k)==float(row["valid_rate"])
        for name in ("pre_position_mean_mm", "post_position_mean_mm", "pre_orientation_mean_deg",
                     "post_orientation_mean_deg", "generation_s", "lm_s"):
            value = float(row[name])
            assert math.isfinite(value) and value>=0
    timing = rows("uniform_timing_replay", "K")
    assert len(timing)==3 and all(r["post_identical"]=="True" for r in timing)
    identity = json.loads((DATA/"identity.json").read_text(encoding="utf-8"))
    a,b = identity["initial"],identity["trained"]
    assert a["seed"]==a["steps"]==0 and a["network"]==b["network"]
    assert a["weights_sha256"]!=b["weights_sha256"]==identity["v3"]["weights_sha256"]


def method_times(tasks):
    times = {}
    for x in tasks:
        t, m = x["task"], x["method"]
        times.setdefault(m,{})
        assert x["success"] in ("True","False")
        assert (x["success"]=="True")==bool(x["first_valid_s"])
        if x["first_valid_s"]:
            f = float(x["first_valid_s"])
            assert 0 < f <= 50 and f <= float(x["elapsed_s"])
            times[m][t] = f
    return times


def verify_budgets(times, stats):
    for x in stats:
        scope = x.get("scope","R12")
        tasks = times[x["method"]]
        n = 162 if scope=="All" else 24
        solved = sum(s <= float(x["budget_s"]) for t,s in tasks.items()
                     if scope=="All" or t.startswith("R12_"))
        assert n==int(x["total"]) and solved==int(x["solved"]) and solved/n==float(x["rate"])


def test_paths():
    tasks = rows("path_tasks","task method")
    labels = {"Numeric","Ours","Untrained"}
    assert len(tasks)==486 and {r["method"] for r in tasks}==labels
    for label in labels:
        group = [x for x in tasks if x["method"]==label]
        assert len(group)==162 and sum(int(x["nodes"]) for x in group)==5796
    times = method_times(tasks)
    outcomes = rows("path_outcomes","task")
    assert len(outcomes)==162
    for item in outcomes:
        t = item["task"]
        for m in labels:
            assert (float(item[m+"_s"]) if item[m+"_s"] else None)==times[m].get(t)
        key = (t in times["Ours"], t in times["Untrained"])
        assert item["weight_pair"] == {(True,True):"both", (False,True):"untrained_only",
                (True,False):"trained_only",(False,False):"neither"}[key]
    budgets = rows("path_budgets","scope method budget_s")
    assert len(budgets)==30
    verify_budgets(times,budgets)
    events = rows("fig04b_events","method time_s")
    points = rows("fig04c_pairs","task reference")
    for label in labels:
        seq = [x for x in events if x["method"]==label]
        expected = sorted({0,*times[label].values(),50})
        assert [float(r["time_s"]) for r in seq]==expected
        for r in seq:
            count = sum(t<=float(r["time_s"]) for t in times[label].values())
            assert count==int(r["solved"]) and count/162==float(r["rate"])
        if label=="Ours":
            continue
        pairs = [r for r in points if r["reference"]==label]
        assert {p["task"] for p in pairs}==times["Ours"].keys() & times[label].keys()
        for p in pairs:
            t = p["task"]
            assert float(p["trained_s"])==times["Ours"][t]
            assert float(p["reference_s"])==times[label][t]
    control = rows("r12_same_gpu_tasks","task method")
    assert all(r["raw_identical"]==r["seed_identical"]=="True" for r in control)
    assert len(control)==48 and len({r["gpu"] for r in control})==1
    assert all(x["task"].startswith("R12_") for x in control)
    assert sum(r["order"]=="1" and r["method"]=="Ours" for r in control)==12
    verify_budgets(method_times(control),rows("r12_same_gpu_budgets","method budget_s"))


def test_artwork():
    f = DATA/"Fig04_generative_candidates"
    svg = ET.parse(f.with_suffix(".svg"))
    assert not list(svg.iter("{http://www.w3.org/2000/svg}image"))
    text = "".join(svg.getroot().itertext())
    for term in ("Untrained flow","Trained flow","Paired times","15 LM steps", "10 s"):
        assert term in text
    png = f.with_suffix(".png").read_bytes()
    assert png[:8]==b"\x89PNG\r\n\x1a\n" and struct.unpack(">II",png[16:24])==(4133,2031)
    pdf = f.with_suffix(".pdf").read_bytes()
    assert pdf.startswith(b"%PDF") and b"/Subtype /Image" not in pdf


if __name__ == "__main__":
    test_fk()
    test_paths()
    test_artwork()
    print("OK: 9 FK cells, 3000 target rows, 486 E1 runs, 48 R12 controls, paired times and 3 figure formats.")
