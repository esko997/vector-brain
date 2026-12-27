#!/usr/bin/env python3
"""Run paired, offline dock benchmarks, preserving raw per-seed results."""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

SUITES = (
    "angled_near_dock", "living_room_drift", "pitch_dark_night",
    "two_room_doorway", "carried_no_crumbs", "narrow_alcove_dock",
    "alcove_4leg_table", "low_battery_366v", "high_latency_slip",
)
DIRECT = "direct_dim_alcove"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize(report, detector, direct):
    if (report["schema"], report["detector"], report["contact_dwell_ms"]) != (1, detector, 5000):
        raise ValueError("wrong schema, detector, or contact verification window")
    suites = (DIRECT,) if direct else SUITES
    trials = report["trials"]
    expected = {(name, group * 100 + i)
                for group, name in enumerate(suites, 10 if direct else 1)
                for i in range(6)}
    actual = {(r["scenario"], r["seed"]) for r in trials}
    if actual != expected or len(trials) != len(expected):
        raise ValueError("wrong suite, missing seed or duplicate trial")
    for r in trials:
        if type(r["docked"]) is not bool or r["docked"] != (r["final_stage"] == "docked"):
            raise ValueError("inconsistent trial result")
        if r["docked"] and r["sim_secs"] < 5:
            raise ValueError("premature contact success")
    successes = [r for r in trials if r["docked"]]
    return {
        "single_spin_no_retry": sum(r["spins"] == 1 and r["retries"] == 0 for r in successes),
        "contacts_outside_nominal_10mm": [
            r["seed"] for r in successes if abs(r["final_y_mm"]) > 10
        ],
        "passed": sum(r["docked"] for r in trials),
        "total": len(trials),
        "by_suite": {name: sum(r["docked"] for r in trials if r["scenario"] == name)
                     for name in suites},
        "failed_seeds": [r["seed"] for r in trials if not r["docked"]],
        "initial_search_ms": sum(r["initial_search_ms"] for r in trials),
        "reacquisition_ms": sum(r["reacquisition_ms"] for r in trials),
        "approach_losses": sum(r["approach_losses"] for r in trials),
        "spins": sum(r["spins"] for r in trials),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--model-sha256", required=True)
    parser.add_argument("--revision", required=True, help="source revision of the supplied binary")
    args = parser.parse_args()
    model_hash = digest(args.model)
    if model_hash != args.model_sha256:
        parser.error("CNN checksum differs from the expected model")
    binary_hash = digest(args.binary)
    args.output.mkdir(parents=True, exist_ok=False)
    results = {}
    ok = True
    for direct in (False, True):
        for detector in ("native", "cnn"):
            label = ("direct-" if direct else "") + detector
            path = args.output / (label + ".json")
            cmd = [args.binary.resolve(), "--report", path]
            if direct:
                cmd.append("--direct-alcove")
            if detector == "cnn":
                cmd.extend(["--cnn", args.model.resolve()])
            subprocess.run(cmd, check=True)
            row = summarize(json.loads(path.read_text()), detector, direct)
            results[label] = row
            if not direct and row["passed"] * 10 < row["total"] * 9:
                ok = False
    if digest(args.model) != model_hash or digest(args.binary) != binary_hash:
        raise ValueError("inputs changed during the run")
    manifest = {
        "schema": 1, "revision": args.revision, "model_sha256": model_hash,
        "binary_sha256": binary_hash, "standard_aggregate_pass": ok,
        "results": results,
    }
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
