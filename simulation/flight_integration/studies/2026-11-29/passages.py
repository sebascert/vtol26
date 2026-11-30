"""Compare scheduled fly-through phases with the bridge arrival records."""

import json


def passage_counts(case, directory):
    scheduled = case.get("flythrough", [])
    status = directory / "world/waypoints.json"
    arrivals = (
        json.loads(status.read_text()).get("arrivals", []) if status.is_file() else []
    )
    observed = {r["phase"]: r.get("passage", "held") for r in arrivals}
    return {
        "scheduled": len(scheduled),
        "timed": sum(observed.get(k) == "timed" for k in scheduled),
        "held_instead": ",".join(k for k in scheduled if observed.get(k) == "held"),
        "unreached": ",".join(k for k in scheduled if k not in observed),
    }


def audit(out, assets):
    from history import write

    records = []
    for outcome in sorted((out / "flights").glob("*/outcome.json")):
        directory = outcome.parent
        case = json.loads((directory / "case.json").read_text())
        if case.get("flythrough"):
            records.append(
                dict(
                    case=directory.name,
                    repeat_of=case.get("repeat_of"),
                    passed=json.loads(outcome.read_text()).get("passed"),
                    **passage_counts(case, directory),
                )
            )
    if records:
        write(assets / "scheduled-passages.csv", records)


def curve_traces(out, assets):
    from history import rows, write

    records = []
    for directory in sorted((out / "flights").glob("continuous-*")):
        outcome = directory / "outcome.json"
        aligned = out / "comparisons" / (directory.name + "-c1") / "aligned.csv"
        if not outcome.is_file() or not aligned.is_file():
            continue
        case = json.loads((directory / "case.json").read_text())
        passed = json.loads(outcome.read_text())["passed"]
        for sample in rows(aligned):
            if sample["phase"].startswith("arc"):
                records.append(
                    dict(
                        case=directory.name,
                        curve=case["curve"],
                        orientation=case["sign"],
                        passage="Timed" if case.get("flythrough") else "Held",
                        passed=passed,
                        **sample,
                    )
                )
    if records:
        write(assets / "curve-traces.csv", records)
