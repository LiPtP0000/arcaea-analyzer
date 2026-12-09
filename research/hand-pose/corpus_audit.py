"""Measure hand posture on saved original-view physical replays."""

import argparse
import bisect
from collections import Counter, defaultdict
from dataclasses import dataclass
import gzip
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
BASE_FINGERS = {"L.index", "R.index"}
METRICS = ("thumb_high_sky", "thumb_above_same_hand", "aux_far_cross", "hands_crossed_chord")
EPS = 1e-7


@dataclass
class Contact:
    id: str
    finger: str
    start: float
    end: float
    times: list
    points: list

    @classmethod
    def read(cls, row):
        return cls(row["id"], row["finger"], row["startMs"], row["endMs"],
                   [k["timeMs"] for k in row["path"]], [k["point"] for k in row["path"]])

    def point(self, t):
        i = bisect.bisect_right(self.times, t)
        if i == 0:
            return self.points[0]
        if i == len(self.times):
            return self.points[-1]
        u = (t - self.times[i - 1]) / (self.times[i] - self.times[i - 1])
        return [a + u * (b - a) for a, b in zip(self.points[i - 1], self.points[i])]


def overlaps(a, b):
    lo, hi = max(a.start, b.start), min(a.end, b.end)
    return lo, hi, hi > lo + EPS


def max_vertical_separation(thumb, peer, lo, hi):
    # The separation is piecewise linear, so a knot or boundary attains its
    # supremum over the period when both fingers touch.
    times = [lo, hi]
    for row in (thumb, peer):
        times.extend(row.times[bisect.bisect_right(row.times, lo):bisect.bisect_left(row.times, hi)])
    return max((thumb.point(t)[1] - peer.point(t)[1], t) for t in times)


def overlapping_wide_transfers(fingers, motion, time_origin):
    speed = motion.get("peakSpeedThreshold", 0) / 1000
    if speed <= 0:
        return []
    per_hand = []
    for finger in ("L.index", "R.index"):
        cores = []
        route = fingers[finger]
        for a, b in zip(route, route[1:]):
            dx = b.points[0][0] - a.points[-1][0]
            if abs(dx) <= 1 + EPS:
                continue
            needed = math.dist(a.points[-1], b.points[0]) / speed
            # In this interval the transfer must have started and cannot
            # have finished at the speed limit. Free movement is unobserved.
            lo = max(a.end, b.start - needed)
            hi = min(b.start, a.end + needed)
            if hi > lo + EPS:
                cores.append((lo, hi, dx, a.id, b.id))
        per_hand.append(cores)
    result = []
    left, right = per_hand
    i = j = 0
    while i < len(left) and j < len(right):
        a, b = left[i], right[j]
        lo, hi = max(a[0], b[0]), min(a[1], b[1])
        if hi > lo + EPS:
            result.append(dict(firstAffMs=lo + time_origin, lastAffMs=hi + time_origin,
                               leftDx=a[2], rightDx=b[2], leftContacts=a[3:], rightContacts=b[3:]))
        if a[1] <= b[1]:
            i += 1
        else:
            j += 1
    return result


def audit(plan, thumb_limit):
    contacts = {row["id"]: Contact.read(row) for row in plan["contacts"]}
    if len(contacts) != len(plan["contacts"]):
        raise ValueError("Duplicate contact ID")
    scenario, = [s for s in plan["signoff"]["scenarios"] if s["view"] == "original"]
    native = scenario["native"]
    downs = {row["source"]: row for row in native["timelineAudit"]["physicalInputConsumptions"]}
    notes = plan["affIdentification"]["freshDownObligations"]
    fingers = defaultdict(list)
    for contact in contacts.values():
        fingers[contact.finger].append(contact)
    previous = {}
    for route in fingers.values():
        route.sort(key=lambda c: c.start)
        previous.update({b.id: a for a, b in zip(route, route[1:])})
    packets = defaultdict(list)
    red_sky = []
    violations = {metric: [] for metric in METRICS}
    for note in notes:
        source = note["source"]
        is_sky = note["kind"] == "sky"
        zero_score_sky = is_sky and note["zeroScoreStillRequired"]
        row = downs.get(source)
        if row is None or not row["targetJudgmentHit"]:
            if zero_score_sky:
                red_sky.append(dict(source=source, affMs=note["nominalTimeMs"] + plan["timeOriginMs"],
                                    hit=False))
            continue
        contact = contacts[row["contact"]]
        t = row["timeMs"]
        p = contact.point(t)
        packets[note["nominalTimeMs"]].append(contact)
        if is_sky and contact.finger.endswith(".thumb") and p[1] >= thumb_limit - EPS:
            violations["thumb_high_sky"].append(dict(source=source, contact=contact.id, timeMs=t, point=p))
        if zero_score_sky:
            active = [dict(finger=c.finger, contact=c.id, point=c.point(t))
                      for c in contacts.values() if c.start <= t + EPS < c.end]
            entry = dict(source=source, affMs=note["nominalTimeMs"] + plan["timeOriginMs"],
                         actualAffMs=t + plan["timeOriginMs"], hit=True, finger=contact.finger,
                         point=p, active=active)
            prior = previous.get(contact.id)
            if prior:
                entry["incomingTransfer"] = dict(fromContact=prior.id, idleMs=contact.start-prior.end,
                                                  fromPoint=prior.points[-1], toPoint=contact.points[0])
            red_sky.append(entry)

    chord_packets = []
    for time_ms, contacts_at_time in sorted(packets.items()):
        if not chord_packets or time_ms - chord_packets[-1][0] > 2:
            chord_packets.append((time_ms, []))
        chord_packets[-1][1].extend(contacts_at_time)
    for t, packet in chord_packets:
        left = [c for c in packet if c.finger.startswith("L.")]
        right = [c for c in packet if c.finger.startswith("R.")]
        largest_cross = None
        for a in left:
            for b in right:
                lo, _, concurrent = overlaps(a, b)
                if not concurrent:
                    continue
                points = [a.point(lo), b.point(lo)]
                gap = points[0][0] - points[1][0]
                if gap > 0.15 and (largest_cross is None or gap > largest_cross["lateralGap"]):
                    largest_cross = dict(nominalMs=t, timeMs=lo, contacts=[a.id, b.id],
                                         points=points, lateralGap=gap)
        if largest_cross:
            violations["hands_crossed_chord"].append(largest_cross)

    for c in contacts.values():
        if c.finger in BASE_FINGERS:
            continue
        extreme = max if c.finger.startswith("L.") else min
        far = extreme(c.points, key=lambda p: p[0])
        if (c.finger.startswith("L.") and far[0] > 1 + EPS) or (c.finger.startswith("R.") and far[0] < -EPS):
            violations["aux_far_cross"].append(dict(contact=c.id, finger=c.finger, point=far, startMs=c.start))

    for hand in ("L", "R"):
        for thumb in fingers[f"{hand}.thumb"]:
            for peer in fingers[f"{hand}.index"] + fingers[f"{hand}.middle"]:
                lo, hi, concurrent = overlaps(thumb, peer)
                if concurrent:
                    distance, t = max_vertical_separation(thumb, peer, lo, hi)
                    if distance > EPS:
                        violations["thumb_above_same_hand"].append(
                            dict(thumb=thumb.id, peer=peer.id, timeMs=t, verticalSeparation=distance))

    transfers = overlapping_wide_transfers(fingers, scenario["motion"], plan["timeOriginMs"])
    return dict(accepted=plan["signoff"]["passed"], peakContacts=native["physicalContactPeak"],
                counts={k: len(v) for k, v in violations.items()},
                violations=violations, zeroScoreSky=red_sky, overlappingIndexTransfers=transfers)


def audit_run(run, chart_ids, thumb_limit):
    with (run / "records.jsonl").open() as stream:
        records = [json.loads(line) for line in stream]
    manifest = json.loads((run / "protocol.json").read_text())
    expected = {row["id"] for row in manifest["inputs"]}
    if chart_ids:
        if chart_ids - expected:
            raise ValueError(f"Unknown charts in {run}: {sorted(chart_ids - expected)}")
        expected = chart_ids
    rows = {}
    for record in records:
        chart = record["id"]
        if chart_ids and chart not in chart_ids:
            continue
        if chart in rows:
            raise ValueError(f"Duplicate record for {chart}")
        file = run / "plans" / (chart.replace(":", "--") + ".json.gz")
        with gzip.open(file, "rt") as stream:
            rows[chart] = audit(json.load(stream), thumb_limit)
    if rows.keys() != expected:
        raise ValueError(f"Run {run} has missing charts {sorted(expected - rows.keys())} "
                         f"and extra charts {sorted(rows.keys() - expected)}")
    return rows


def summarize(rows):
    counts = Counter({metric: 0 for metric in METRICS})
    for row in rows:
        counts.update(row["counts"])
    return {"charts": len(rows), "accepted": sum(row["accepted"] for row in rows), "counts": dict(counts)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--chart", action="append", default=[])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rules = json.loads((ROOT / "rules/execution.json").read_text())
    thumb_limit = rules["profile"]["thumbContactHeightExclusive"]
    current = audit_run(args.run, set(args.chart), thumb_limit)
    baseline = audit_run(args.baseline, set(current), thumb_limit) if args.baseline else current
    cohort = sorted(chart for chart, row in baseline.items() if row["peakContacts"] > 2)
    comparison = dict(baseline=summarize(list(baseline.values())), current=summarize(list(current.values())),
                      multiFingerBaseline=summarize([baseline[c] for c in cohort]),
                      multiFingerCurrent=summarize([current[c] for c in cohort]),
                      observedMultiFingerCurrent=summarize([r for r in current.values() if r["peakContacts"] > 2]))
    report = dict(format="hand-posture-corpus-audit/1", thumbHeightLimit=thumb_limit, chordCrossGap=0.15,
                  multiFingerCohort=cohort, comparison=comparison, charts=current)
    if args.baseline:
        report["baselineCharts"] = baseline
    with args.output.open("w") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(json.dumps(comparison, ensure_ascii=False))


if __name__ == "__main__":
    main()
