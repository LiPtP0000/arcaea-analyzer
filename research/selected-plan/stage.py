"""Stage native demands and frontend inputs from saved dual-view plans."""
import argparse
import gzip
import json
from pathlib import Path
from shutil import copyfile
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from arcaea.app.pipeline import Registry, native
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.execution.corpus_runner import atomic_gzip
from arcaea.execution.signoff_audit import native_signoff_complete


def read_plan(path):
    with gzip.open(path, "rt") as stream:
        return json.load(stream)


def rows_by_chart(run):
    rows = {}
    with (run / "records.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            chart = row["id"]
            if chart in rows:
                raise ValueError(f"Duplicate final result for {chart}")
            rows[chart] = row
    return rows


def demand_layout(plan):
    return {k: plan[k] for k in ("format", "contacts", "supplement", "techniqueInvocations") if k in plan}


def stage_chart(item, result, run, directory, registry):
    chart = item["id"]
    name = chart.replace(":", "--")
    aff = Path(item["path"])
    plan_path = run / "plans" / f"{name}.json.gz"
    plan = read_plan(plan_path)
    signoff = plan["signoff"]
    candidates = signoff["scenarios"]
    if not (native_signoff_complete(signoff) and result.get("softwareAccepted")):
        raise ValueError(f"Missing dual nominal acceptance for {chart}")
    if item.get("supplement", {}) != (plan.get("supplement") or {}):
        raise ValueError(f"Plan Tool configuration differs for {chart}")

    work = directory / "work" / name
    work.mkdir(parents=True, exist_ok=True)
    source, source_key, _ = registry.phase(
        "judgment", aff, [], {}, lambda: native("judgment", aff, work=work))
    # The plan content is a cache dependency. Admission above uses
    # native judgment and motion evidence, independent of cache keys.
    plan_key = str(plan_path.resolve())
    layout = demand_layout(plan)

    def demand_facts():
        facts = native("demands", aff, plan=layout, work=work)
        return {k: facts[k] for k in ("coverage", "executionSemantics", "features", "format",
                                      "judgmentSemantics", "risk", "timeOriginMs")}

    facts, demand_key, _ = registry.phase(
        "demands", aff, [source_key, plan_key], {"input": "native-selected-contacts"}, demand_facts, refresh=True)
    folder = directory / "inputs" / name
    folder.mkdir(parents=True, exist_ok=True)
    copyfile(aff, folder / "chart.aff")
    atomic_gzip(folder / "source.json.gz", source)
    copyfile(plan_path, folder / "execution.json.gz")
    return dict(id=chart, song_id=item["song_id"], status="valid", designantMode=item["designantMode"],
                input=str(folder), artifacts={"judgment": source_key, "demands": demand_key},
                executionSource="fresh-native-dual-view", softwareAccepted=signoff["passed"],
                yellowLineClear=all(case["motion"]["yellowLineClear"] for case in candidates),
                judgmentSemantics=facts["judgmentSemantics"], executionSemantics=facts["executionSemantics"],
                reusedDemandFacts=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--chart", action="append", default=[])
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    run = args.run.resolve()
    items = json.loads((run / "protocol.json").read_text())["inputs"]
    expected = {item["id"] for item in items}
    rows = rows_by_chart(run)
    if len(items) != len(expected) or expected != rows.keys() or not set(args.chart) <= expected:
        raise ValueError("The solve run has an incomplete chart set")
    if args.chart:
        items = [item for item in items if item["id"] in args.chart]
    directory = args.output.resolve()
    directory.mkdir(parents=True, exist_ok=args.resume)
    progress = directory / "progress"
    progress.mkdir(exist_ok=True)
    selection = {"sourceRun": str(run), "charts": [item["id"] for item in items]}
    selection_file = directory / "selection.json"
    if selection_file.exists():
        if json.loads(selection_file.read_text()) != selection:
            raise ValueError("Resume selection differs from the existing dataset")
    else:
        atomic_json(selection_file, selection)
    registry = Registry(directory / "data")
    try:
        staged = []
        for item in items:
            guard_resources()
            chart = item["id"]
            checkpoint = progress / f"{chart.replace(':', '--')}.json"
            if checkpoint.exists():
                saved = json.loads(checkpoint.read_text())
            else:
                saved = stage_chart(item, rows[chart], run, directory, registry)
                atomic_json(checkpoint, saved)
            staged.append(saved)
            print(f"{len(staged)}/{len(items)} {chart}", flush=True)
        atomic_json(directory / "inputs.json", dict(sourceRun=str(run), dataDirectory=str(registry.directory),
                                                    coverage=len(staged), rows=staged))
    finally:
        registry.close()


if __name__ == "__main__":
    main()
