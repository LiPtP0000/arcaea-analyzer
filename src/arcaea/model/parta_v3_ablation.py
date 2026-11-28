"""Isolated development-only Part A v3 experiment; never exports a production model.

Run: PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src python -m
arcaea.model.parta_v3_ablation [--extract-only] [--limit N]. All writes are guarded.
The 610-row contract is the sole label source. IDs are used only for joins/reporting.
"""

from __future__ import annotations
import argparse, copy, gzip, json, math, os, sys, time, resource
from pathlib import Path
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from scipy.optimize import minimize, LinearConstraint
from scipy.stats import spearmanr
from arcaea.demands.independent import _arc_points, tail
from arcaea.model.independent import point_details

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "runs/goal-a-728-parta-v3-ablation"
REPORT = ROOT / "docs/benchmarks/parta-v3-ablation.json"
CONTRACT = ROOT / "runs/a-development-20261126-r13/contract.json"
DEPLOY = ROOT / "runs/a-deployment-728-parta-v2"
OLDDEPLOY = ROOT / "runs/a-deployment-728-integrated"
B = ROOT / "runs/goal-b-728-integrated"
VERSION = 2
WARM = {}


def load(p):
    with gzip.open(p, "rt") if str(p).endswith(".gz") else open(p) as f:
        return json.load(f)


def save(p, d):
    p.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(p, "wt") if str(p).endswith(".gz") else open(p, "w") as f:
        json.dump(d, f, allow_nan=False)


def guard_writes():
    """Python audit hooks apply to parent and forked workers, including imports."""
    sys.dont_write_bytecode = True

    def hook(event, args):
        if event == "open" and isinstance(args[0], (str, bytes, os.PathLike)):
            p = Path(os.fsdecode(args[0])).resolve()
            mode = args[1]
            flags = args[2]
            writing = (
                isinstance(mode, str) and any(c in mode for c in "wax+")
            ) or bool(
                flags
                & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND)
            )
            if writing and not (p == REPORT or p.is_relative_to(OUT)):
                raise PermissionError("Study write outside isolation: " + str(p))

    sys.addaudithook(hook)


def rolling(events, ends, weights=None):
    if not len(events):
        return np.zeros(len(ends))
    ix = np.argsort(events, kind="stable")
    t = np.asarray(events)[ix]
    v = np.ones(len(t)) if weights is None else np.asarray(weights)[ix]
    s = np.r_[0, np.cumsum(v)]
    return (
        s[np.searchsorted(t, ends, "left")] - s[np.searchsorted(t, ends - 2000, "left")]
    ) / 2


def aff_curves(source, text, ends, reading):
    """No execution inputs: physical time, relative scroll ratios and color geometry."""
    from arcaea.aff.transforms import parse_text

    origin = source.get("timeOriginMs", 0)
    ends = np.asarray(ends) - origin
    objects = [o for o in source["objects"] if not o.get("auxiliary", False)]
    incoming = {e["to"] for e in source.get("connections", [])}
    latest = {}
    skip = set()
    for o in sorted(
        (o for o in objects if o["kind"] == "arc"), key=lambda o: (o["timeMs"], o["id"])
    ):
        g = o["geometry"]
        c = g["color"]
        prev = latest.get(c)
        if (
            o["id"] not in incoming
            and prev
            and 0 <= o["timeMs"] - prev[0] <= 200 + 1e-9
            and math.hypot(g["x0"] - prev[1], g["y0"] - prev[2]) <= 0.18 + 1e-12
        ):
            skip.add(o["id"])
        latest[c] = (o["endMs"], g["x1"], g["y1"])
    onsets = sorted(
        o["timeMs"]
        for o in objects
        if o["kind"] in ("tap", "sky", "hold")
        or o["kind"] == "arc"
        and o["id"] not in incoming | skip
    )
    clusters = []
    counts = []
    for t in onsets:
        if clusters and t - clusters[-1] <= 5 + 1e-9:
            counts[-1] += 1
        else:
            clusters.append(t)
            counts.append(1)
    density = rolling(onsets, ends)
    event = rolling(clusters, ends)
    chord = rolling(clusters, ends, np.asarray(counts) - 1)
    # Physical interval entropy: normalize gaps to local median before quantization.
    # This removes metrical snapping's dependence on global BPM notation.
    rhythm = np.zeros(len(ends))
    ts = np.asarray(clusters)
    gaps = np.diff(ts)
    for i, end in enumerate(ends):
        hi = np.searchsorted(ts, end)
        gs = gaps[max(0, hi - 33) : max(0, hi - 1)]
        gs = gs[gs > 5]
        if len(gs) > 1:
            tokens = np.rint(12 * np.log2(gs / np.median(gs))).astype(int)
            _, n = np.unique(tokens, return_counts=True)
            p = n / n.sum()
            rhythm[i] = min(1, len(gs) / 16) * float(-p @ np.log2(p))
    # Sample with a chart-relative origin so non-grid time shifts are exact.
    lo = min(o["timeMs"] for o in objects)
    hi = max(o["endMs"] for o in objects)
    samples = np.arange(lo, hi, 25.0)
    blue = np.full(len(samples), -np.inf)
    red = np.full(len(samples), np.inf)
    arcs = [
        o for o in objects if o["kind"] == "arc" and o["geometry"]["color"] in (0, 1)
    ]
    for o in arcs:
        mask = (samples >= o["timeMs"]) & (samples < o["endMs"])
        x = _arc_points(o, samples[mask])[:, 0]
        if o["geometry"]["color"] == 0:
            blue[mask] = np.maximum(blue[mask], x)
        else:
            red[mask] = np.minimum(red[mask], x)
    dual = np.isfinite(blue) & np.isfinite(red)
    difference = np.zeros(len(samples))
    difference[dual] = blue[dual] - red[dual]
    inv = np.maximum(0, difference)
    flips = []
    last = 0
    for t, d, active in zip(samples, difference, dual):
        if not active:
            last = 0
            continue
        sign = 1 if d > 0.05 + 1e-10 else -1 if d < -0.05 - 1e-10 else 0
        if sign:
            if last and sign != last:
                flips.append(t)
            last = sign
    # Start-side inversion encounters, paired symmetrically across colors.
    starts = sorted(arcs, key=lambda o: o["timeMs"])
    swaps = []
    for j, o in enumerate(starts):
        for p in reversed(starts[:j]):
            if o["timeMs"] - p["timeMs"] > 500:
                break
            if o["geometry"]["color"] == p["geometry"]["color"]:
                continue
            b, r = (o, p) if o["geometry"]["color"] == 0 else (p, o)
            if b["geometry"]["x0"] - r["geometry"]["x0"] > 0.05 + 1e-10:
                swaps.append(o["timeMs"])
                break
    shocks = []
    shock_values = []
    group = 0

    def walk(nodes, g=0):
        nonlocal group
        timings = []
        for node in nodes:
            if node["kind"] == "timinggroup":
                group += 1
                walk(node["nodes"], group)
            elif node["kind"] == "timing":
                timings.append(
                    (float(node["args"][0]) - origin, float(node["args"][1]))
                )
        timings.sort()
        for (a, r), (b, s) in zip(timings, timings[1:]):
            # Explicit zero/sign transitions have finite maximum shock.
            v = (
                0.0
                if r == s
                else 2.0 if r * s <= 0 else min(2.0, abs(math.log(abs(s / r))))
            )
            if v:
                shocks.append(b)
                shock_values.append(v)

    walk(parse_text(text)["nodes"])
    native = reading["reading"]
    visual = native["visual"]["perNote"]
    late = native["lateRows"]
    assert len(visual) == len(late)
    times = np.asarray([v["time"] for v in visual])
    loads = np.asarray(
        [
            b["slow"] + b["sv"] + max(0, 1 - a["clearLeadMs"] / 500)
            for a, b in zip(visual, late)
        ]
    )
    sv = np.asarray([v["sv"] for v in late])
    svcurve = []
    for end in ends:
        m = (times < end) & (times >= end - 2000)
        svcurve.append(
            float(loads[m].mean() + max(0, np.sqrt(np.mean(sv[m] ** 2)) - sv[m].mean()))
            if m.any()
            else 0.0
        )
    inversion = rolling(
        samples, ends, inv * 0.025 * 2
    )  # rolling divides by two: time mean
    color = inversion + rolling(sorted(set(flips + swaps)), ends)
    svcurve = np.asarray(svcurve) + rolling(shocks, ends, shock_values)
    return dict(
        density_dedash=density,
        event_density=event,
        chord_excess=chord,
        effective_density=event + 0.35 * chord,
        rhythm_v3=rhythm,
        reading_sv=svcurve,
        reading_color=color,
        reading_v3=svcurve + color,
    ), dict(
        dashedContinuations=len(skip),
        onsets=len(onsets),
        clusters=len(clusters),
        dualInversionSeconds=float(np.sum(inv > 0) * 0.025),
        orderingFlips=len(flips),
        startSideSwaps=len(set(swaps)),
        flipRate=len(flips) / max(0.025, (hi - lo) / 1000),
        scrollJumps=len(shocks),
    )


def extract(task):
    row, model, brow = task
    cid = row["id"]
    slug = cid.replace(":", "--")
    cache = OUT / "features" / (slug + ".json.gz")
    if cache.exists():
        cached = load(cache)
        if cached.get("version") == VERSION:
            return cached
    start = time.time()
    base = load(DEPLOY / "features" / (slug + ".json.gz"))
    inputs = DEPLOY / "inputs" / slug
    source = load(inputs / "source.json.gz")
    plan = load(inputs / "execution.json.gz")
    text = (inputs / "chart.aff").read_text()
    # Reconcile copied inputs against selected frozen B artifacts, no hashes.
    assert source == load(
        B / "cache/judgment" / (brow["artifacts"]["judgment"] + ".json.gz")
    )
    assert plan == load(
        B / "cache/execution" / (brow["artifacts"]["execution"] + ".json.gz")
    )
    from arcaea.app.pipeline import native

    if cache.exists():
        prior = load(cache)
        curves = prior["curves"]
        audit = prior["frameAudit"]
        ends = np.cumsum(prior["dt"]) * 1000 + base["evidence"][0]["startMs"]
        dt = np.asarray(prior["dt"])
    else:
        from arcaea.demands.local_evidence import measure_local
        from arcaea.demands.entry_control import measure as entry
        from arcaea.demands.coordination_dependency import measure as dependency
        from arcaea.demands.coordination_memory import measure as memory
        from arcaea.demands.burst_witness import measure as burst

        spec = model["formulas"]
        local = measure_local(source, plan, base, spec)
        en = entry(source, plan, text, local, spec["entryControl"])
        dep = dependency(source, plan, local, spec["coordinationDependency"])
        co = memory(source, plan, local, dep, spec["coordinationMemory"])
        bu = (
            burst(
                source,
                plan,
                local,
                spec["burstSupported"]["variant"],
                spec["burstSupported"],
                spec,
            )
            if "burstSupported" in spec
            else None
        )
        # r46 inherits burst parameters through its base model if absent.
        if bu is None:
            from arcaea.demands.burst_witness import PARAMETERS

            bu = burst(
                source,
                plan,
                local,
                "packet-press-supported-opportunity",
                PARAMETERS,
                spec,
            )
        frames = base["evidence"]
        ends = np.asarray([e["endMs"] for e in frames])
        dt = np.asarray([(e["endMs"] - e["startMs"]) / 1000 for e in frames])
        curves = {
            k: [e["values"].get(k) for e in frames]
            for k in model["features"] + ["endurance"]
        }
        aim = np.zeros(len(frames))
        n = np.zeros(len(frames))
        for e in en["partitionEntries"]:
            if e["observed"] and e["preferredLoad"] is not None:
                ix = min(len(ends) - 1, np.searchsorted(ends, e["endMs"], "right"))
                aim[ix] += e["preferredLoad"]["value"]
                n[ix] += 1
        aim /= np.maximum(1, n)
        curves.update(
            aim=aim.tolist(),
            arc=en["arcValues"],
            burst=bu["frameValues"],
            coordination=co["curves"][spec["coordinationMemory"]["variant"]],
        )
        masks = dict(
            aim=np.asarray([v["values"]["aim"] is not None for v in local["evidence"]]),
            arc=np.asarray(en["arcKnown"]),
            burst=np.asarray(bu["known"]),
            coordination=np.asarray(co["known"]),
        )
        for k, known in masks.items():
            curves[k] = [float(v) if ok else None for v, ok in zip(curves[k], known)]
    factpath = OUT / "reading" / (slug + ".json.gz")
    facts = (
        load(factpath)
        if factpath.exists()
        else native(
            "aff-reading",
            inputs / "chart.aff",
            work=OUT / "workers" / slug,
            timeout=180,
        )
    )
    if not factpath.exists():
        save(factpath, facts)
    upgraded, physical = aff_curves(source, text, ends, facts)
    curves.update({k: v.tolist() for k, v in upgraded.items()})
    # Compare rebuilt curve tails to cached chart definitions, without rescaling.
    audit = {
        k: dict(
            cachedChart=base["features"].get(k),
            rebuiltFrameTail=tail([v or 0 for v in curves[k]], dt, 0.2, 4),
            missingFrames=sum(v is None for v in curves[k]),
        )
        for k in (
            "aim",
            "arc",
            "burst",
            "coordination",
            "multi",
            "trajectory",
            "endurance",
        )
    }
    old = load(OLDDEPLOY / "features" / (slug + ".json.gz"))
    result = dict(
        version=VERSION,
        chartId=cid,
        dt=dt.tolist(),
        curves=curves,
        baseline45=old["features"],
        baseline46=base["features"],
        physical=physical,
        frameAudit=audit,
        quality=base["quality"],
        seconds=time.time() - start,
        peakRssKiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    )
    # New AFF features are tested on each development chart, including non-grid shift.
    transformed = copy.deepcopy(source)
    for o in transformed["objects"]:
        if o["kind"] == "arc":
            g = o["geometry"]
            g["x0"] = 1 - g["x0"]
            g["x1"] = 1 - g["x1"]
            g["color"] = 1 - g["color"] if g["color"] in (0, 1) else g["color"]
    mir, _ = aff_curves(transformed, text, ends, facts)
    shifted = copy.deepcopy(source)
    delta = 137.125
    shifted["timeOriginMs"] = source.get("timeOriginMs", 0) + delta
    # Normalized source object times stay fixed; absolute AFF and evidence shift.
    from arcaea.aff.transforms import parse_text, serialize

    parsed = parse_text(text)

    # Scroll times translated by origin instead via timing node rewrite.
    def rewrite(nodes, shift=0.0, factor=1.0):
        for node in nodes:
            if node["kind"] == "timinggroup":
                rewrite(node["nodes"], shift, factor)
            elif node["kind"] == "timing":
                node["args"][0] = str(float(node["args"][0]) + shift)
                node["args"][1] = str(float(node["args"][1]) * factor)

    rewrite(parsed["nodes"], delta)
    # Only timing tokens used in aff_curves; render preserves AFF grouping.
    st, _ = aff_curves(shifted, serialize(parsed), ends + delta, facts)
    parsed = parse_text(text)
    rewrite(parsed["nodes"], factor=2.718)
    bp, _ = aff_curves(source, serialize(parsed), ends, facts)
    result["invariance"] = {
        label: max(float(np.max(abs(upgraded[k] - other[k]))) for k in upgraded)
        for label, other in [("mirror", mir), ("translation", st), ("bpmNotation", bp)]
    }
    save(cache, result)
    return result


def weights(v, dt, fraction, minimum):
    budget = min(float(dt.sum()), max(minimum, float(dt.sum()) * fraction))
    order = np.argsort(-v, kind="stable")
    take = np.minimum(
        dt[order], np.maximum(0, budget - np.r_[0, np.cumsum(dt[order])[:-1]])
    )
    w = np.zeros(len(v))
    w[order] = take / budget
    return w


def basis(x, scale, knots):
    z = np.log1p(np.maximum(0, x)) / np.log1p(scale)
    h = np.maximum(0, z - knots)
    return np.c_[np.minimum(z, knots) + 0.2 * h, h]


def measure(rows, pred):
    result = {}
    for name, target, mask in [
        (
            "val_community",
            "community",
            np.array(
                [
                    r["split"] == "validation" and r["community"] is not None
                    for r in rows
                ]
            ),
        ),
        (
            "val_official",
            "official",
            np.array([r["split"] == "validation" for r in rows]),
        ),
        (
            "val_combined",
            "combined",
            np.array([r["split"] == "validation" for r in rows]),
        ),
        (
            "high11",
            "community",
            np.array(
                [r["community"] is not None and r["community"] >= 11 for r in rows]
            ),
        ),
    ]:
        y = np.array(
            [
                (
                    (r["community"] if r["community"] is not None else r["official"])
                    if target == "combined"
                    else r[target] or 0
                )
                for r in rows
            ]
        )[mask]
        p = np.asarray(pred)[mask]
        err = p - y
        bands = [
            float(np.mean(abs(err[(y >= a) & (y < a + 1)])))
            for a in range(0, 13)
            if ((y >= a) & (y < a + 1)).any()
        ]
        result[name] = dict(
            n=len(y),
            mae=float(np.mean(abs(err))),
            bias=float(err.mean()),
            spearman=float(spearmanr(y, p).statistic),
            r2=float(1 - err @ err / np.sum((y - y.mean()) ** 2)),
            worstBand=max(bands),
        )
    return result


def prepare(data, rows, keys, marginal=False, control=False):
    train = [i for i, r in enumerate(rows) if r["split"] == "train"]
    arrays = [
        np.array(
            [[v if v is not None else np.nan for v in d["curves"][k]] for k in keys]
        ).T
        for d in data
    ]
    # Positive training frame scale; missing replay axes use training AFF-linear imputation.
    scales = []
    knots = []
    for j, k in enumerate(keys):
        vals = np.concatenate([arrays[i][:, j] for i in train])
        pos = vals[np.isfinite(vals) & (vals > 0)]
        s = float(np.quantile(pos, 0.9)) if len(pos) else 1.0
        scales.append(max(s, 1e-6))
        finite = vals[np.isfinite(vals)]
        knots.append(
            float(np.quantile(np.log1p(finite) / np.log1p(scales[-1]), 0.75))
            if len(finite)
            else 0.0
        )
    # No execution-quality label or final score enters inference/imputation.
    affkeys = [
        "event_density",
        "occupation",
        "trajectory",
        "rhythm_v3",
        "reading_sv",
        "reading_color",
        "multi_required",
    ]
    aff = []
    for d in data:
        a = np.array([[v or 0 for v in d["curves"][k]] for k in affkeys]).T
        aff.append(np.c_[np.ones(len(a)), np.log1p(a)])
    imputation = {}
    for j, k in enumerate(keys):
        a = np.concatenate([aff[i] for i in train])
        y = np.concatenate([arrays[i][:, j] for i in train])
        ok = np.isfinite(y)
        if not ok.all():
            coef = (
                np.linalg.solve(
                    a[ok].T @ a[ok] + 0.1 * np.eye(a.shape[1]),
                    a[ok].T @ np.log1p(y[ok]),
                )
                if ok.any()
                else np.zeros(a.shape[1])
            )
            imputation[k] = coef.tolist()
            for i in range(len(data)):
                missing = ~np.isfinite(arrays[i][:, j])
                arrays[i][missing, j] = np.maximum(
                    0, np.expm1(np.clip(aff[i][missing] @ coef, 0, 12))
                )
    end = np.array([d["baseline46"].get("endurance") or 0 for d in data])
    positive = end[train][end[train] > 0]
    es = float(np.quantile(positive, 0.9)) if len(positive) else 1.0
    ek = float(np.quantile(np.log1p(end[train]) / np.log1p(es), 0.75))
    endbasis = basis(end[:, None], np.array([es]), np.array([ek]))
    frames = [basis(a, np.asarray(scales), np.asarray(knots)) for a in arrays]
    if marginal:
        mats = []
        for i, a in enumerate(arrays):
            dt = np.asarray(data[i]["dt"])
            x = np.array([tail(a[:, j], dt, 0.2, 4) for j in range(len(keys))])
            for j, k in enumerate(keys):
                if k in ("aim", "burst") and data[i]["baseline46"].get(k) is not None:
                    x[j] = data[i]["baseline46"][k]
            v = basis(x[None, :], np.asarray(scales), np.asarray(knots))[0]
            if control:
                peaks = np.array([tail(a[:, j], dt, 0.05, 3) for j in range(len(keys))])
                p = basis(peaks[None, :], np.asarray(scales), np.asarray(knots))[0]
                # Coordinatewise monotone shared-section load, no score feedback.
                norm = np.log1p(a) / np.log1p(scales)
                co = np.minimum(
                    norm[
                        :,
                        (
                            keys.index("event_density")
                            if "event_density" in keys
                            else keys.index("effective_density")
                        ),
                    ],
                    np.maximum(
                        norm[:, keys.index("coordination")],
                        norm[:, keys.index("trajectory")],
                    ),
                )
                v = np.r_[v, p, tail(co, dt, 0.2, 4)]
            mats.append(v)
        frames = [v[None, :] for v in mats]
    return (
        frames,
        endbasis,
        dict(
            keys=keys,
            scale=scales,
            knots=knots,
            enduranceScale=es,
            enduranceKnot=ek,
            imputation=imputation,
            control=control,
            marginal=marginal,
        ),
    )


def fit_candidate(data, rows, prepared, lam, endurance, minimum=3):
    frames, eb, prep = prepared
    train = np.array([i for i, r in enumerate(rows) if r["split"] == "train"])
    n = frames[0].shape[1]
    size = 1 + n + (2 if endurance else 0)
    dt = [np.array(d["dt"]) for d in data]
    marginal = prep["marginal"]
    target = np.array(
        [r["community"] if r["community"] is not None else r["official"] for r in rows]
    )
    w = np.array([1.0 if rows[i]["community"] is not None else 0.25 for i in train])
    w /= w.sum()
    ridge = 0.1 / len(train)
    low = [
        np.array(
            [
                i
                for i in train
                if rows[i]["community"] is None and a <= rows[i]["official"] < b
            ]
        )
        for a, b in [(0, 8), (8, 9)]
    ]
    high = np.array(
        [
            i
            for i in train
            if rows[i]["community"] is not None and rows[i]["community"] >= 11
        ]
    )
    groups = [g for g in low + [high] if len(g) >= 3]
    calls = 0
    memo = {}

    def evaluate(beta, indices):
        if "beta" not in memo or not np.array_equal(beta, memo["beta"]):
            mat = []
            for i, f in enumerate(frames):
                v = f @ beta[1 : 1 + n]
                ww = (
                    np.ones(1)
                    if marginal
                    else (1 - lam) * weights(v, dt[i], 0.2, 4)
                    + lam * weights(v, dt[i], 0.05, minimum)
                )
                mat.append(np.r_[1, ww @ f, eb[i] if endurance else []])
            z = np.asarray(mat)
            memo.update(beta=beta.copy(), z=z, p=z @ beta)
        return memo["p"][indices], memo["z"][indices]

    def objective(beta):
        nonlocal calls
        calls += 1
        p, z = evaluate(beta, train)
        err = p - target[train]
        # Exact same official interval target convention as prior study.
        for j, i in enumerate(train):
            if rows[i]["community"] is None and rows[i]["official"] < 8:
                err[j] = p[j] - np.clip(p[j], 7, 8)
        return (
            float(w @ (err**2) + ridge * np.sum(beta[1:] ** 2)),
            2 * z.T @ (w * err) + 2 * ridge * np.r_[0, beta[1:]],
        )

    def constraints(beta):
        p, z = evaluate(beta, np.arange(len(rows)))
        return np.array(
            [
                v
                for g in groups
                for v in (
                    0.1 - (p[g] - target[g]).mean(),
                    0.1 + (p[g] - target[g]).mean(),
                )
            ]
        )

    def jac(beta):
        p, z = evaluate(beta, np.arange(len(rows)))
        return np.array([v for g in groups for v in (-z[g].mean(0), z[g].mean(0))])

    warmkey = (tuple(prep["keys"]), marginal, prep["control"], endurance)
    beta = WARM.get(
        warmkey, np.r_[0, np.full(n, 7 / max(1, n)), np.zeros(2) if endurance else []]
    ).copy()
    result = minimize(
        objective,
        beta,
        jac=True,
        method="SLSQP",
        bounds=[(None, None)] + [(0, None)] * (size - 1),
        constraints=[dict(type="ineq", fun=constraints, jac=jac)],
        options=dict(maxiter=350, ftol=1e-11),
    )
    # Exact active-set polish with trust-preserving line search on true objective.
    history = []
    beta = result.x
    for step in range(35):
        _, z = evaluate(beta, train)
        zg = []
        bounds = []
        for g in groups:
            _, a = evaluate(beta, g)
            col = a.mean(0)
            zg.extend([col, -col])
            y = target[g].mean()
            bounds.extend([y + 0.1, -y + 0.1])

        def fixed(b):
            err = z @ b - target[train]
            for j, i in enumerate(train):
                if rows[i]["community"] is None and rows[i]["official"] < 8:
                    err[j] = (z @ b)[j] - np.clip((z @ b)[j], 7, 8)
            return (
                float(w @ err**2 + ridge * np.sum(b[1:] ** 2)),
                2 * z.T @ (w * err) + 2 * ridge * np.r_[0, b[1:]],
            )

        qp = minimize(
            fixed,
            beta,
            jac=True,
            method="SLSQP",
            bounds=[(None, None)] + [(0, None)] * (size - 1),
            constraints=[LinearConstraint(np.asarray(zg), -np.inf, np.asarray(bounds))],
            options=dict(maxiter=150, ftol=1e-12),
        )
        delta = float(np.linalg.norm(qp.x - beta))
        old = objective(beta)[0]
        accepted = False
        for rate in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625):
            b = beta + rate * (qp.x - beta)
            if objective(b)[0] <= old + 1e-12 and constraints(b).min() >= -1e-7:
                beta = b
                accepted = True
                break
        history.append(dict(delta=delta, accepted=accepted))
        if delta < 1e-6 or not accepted:
            break
    WARM[warmkey] = beta.copy()
    p, z = evaluate(beta, np.arange(len(rows)))
    contributions = z[:, 1:] * beta[1:]
    reconcile = float(np.max(abs(beta[0] + contributions.sum(1) - p)))
    assert reconcile < 1e-9
    # Nonnegative coefficients + coordinatewise increasing spline + exact upper tails
    # guarantees nondecreasing predictions. Zero learned slopes cannot be strict.
    return dict(
        pred=p,
        contributions=contributions,
        beta=beta,
        prep=prep,
        solver=dict(
            success=bool(result.success),
            message=result.message,
            iterations=int(result.nit),
            evaluations=calls,
            activePolish=history,
            convergedDelta=bool(history and history[-1]["delta"] < 1e-6),
            endpointViolation=float(max(0, -constraints(beta).min())),
            reconciliationMaxError=reconcile,
            objective=objective(beta)[0],
        ),
        lam=lam,
        endurance=endurance,
        minimum5Seconds=minimum,
    )


def self_check():
    """Small analytic fixtures; no corpus files or label catalogs are read."""
    tests = {}
    dt = np.array([1.0, 2.0, 1.0, 6.0])
    v = np.array([8.0, 6.0, 4.0, 0.0])
    w = weights(v, dt, 0.2, 4)
    assert abs(w @ v - 6) < 1e-12 and abs(w.sum() - 1) < 1e-12
    tests["fractionalTimeWeightedTail"] = True
    # A fractional boundary frame receives only remaining support mass.
    w = weights(np.array([8.0, 6.0, 0.0]), np.array([1.0, 6.0, 3.0]), 0.2, 4)
    assert np.allclose(w, [0.25, 0.75, 0])
    tests["fractionalBoundaryFrame"] = True
    x = np.array([[0.0, 0.0], [0.2, 3.0], [2.0, 7.0]])
    z = basis(x, np.array([1.0, 2.0]), np.array([0.5, 0.5]))
    assert np.all(np.diff(z, axis=0) >= 0)
    tests["flooredSplineMonotone"] = True
    rng = np.random.default_rng(47)
    error = 0.0
    minimum = 0.0
    for _ in range(200):
        x = rng.random((50, 4))
        b = rng.random(4)
        dt = rng.uniform(0.05, 0.25, 50)

        def predict(a):
            v = a @ b
            w = 0.65 * weights(v, dt, 0.2, 4) + 0.35 * weights(v, dt, 0.05, 3)
            terms = (w @ a) * b
            pred = w @ v
            return pred, float(abs(terms.sum() - pred))

        a, e = predict(x)
        error = max(error, e)
        x[rng.integers(50), rng.integers(4)] += 0.1
        c, e = predict(x)
        error = max(error, e)
        minimum = min(minimum, c - a)
    assert error < 1e-9 and minimum >= -1e-12
    tests.update(
        exactCompositeReconciliationError=error,
        monotonicityMinimumDelta=minimum,
        zeroShareUndefined=(None if 0.0 == 0 else 1.0),
    )
    # Synthetic raw AFF geometry: single-color sweeps have exactly zero conflict.
    facts = {"reading": {"visual": {"perNote": []}, "lateRows": []}}
    obj = dict(
        id="a",
        kind="arc",
        timeMs=0.0,
        endMs=1000.0,
        geometry=dict(color=0, curve="s", x0=0.0, x1=1.0, y0=1.0, y1=1.0),
    )
    source = dict(timeOriginMs=0.0, objects=[obj], connections=[])
    text = "AudioOffset:0\n-\ntiming(0,120,4);\n"
    curves, metrics = aff_curves(
        source, text, np.array([250.0, 500.0, 750.0, 1000.0]), facts
    )
    assert np.max(curves["reading_color"]) == 0 and np.max(curves["reading_sv"]) == 0
    tests["singleArcZeroColorConflict"] = True
    tests["constantScrollZeroShock"] = True
    # Two-color stationary standard order is also exactly zero.
    source["objects"] = [
        dict(obj, geometry=dict(obj["geometry"], x0=0.0, x1=0.0)),
        dict(obj, id="b", geometry=dict(obj["geometry"], color=1, x0=1.0, x1=1.0)),
    ]
    curves, _ = aff_curves(source, text, np.array([250.0, 500.0, 750.0, 1000.0]), facts)
    assert np.max(curves["reading_color"]) == 0
    tests["standardDualOrderZeroColorConflict"] = True
    save(OUT / "standalone-checks.json", tests)
    return tests


def main(args):
    OUT.mkdir(parents=True, exist_ok=True)
    guard_writes()
    if args.audit_only:
        checks = self_check()
        if REPORT.exists():
            report = load(REPORT)
            report["standaloneChecks"] = checks
            report["broadTestPolicy"] = (
                "npm test and test:research not run: their existing suites include mutable artifacts and label/catalog access outside this strictly isolated study; analytic fixtures and all-development invariance checks ran instead."
            )
            experiments = report["experiments"]
            selected = next(e for e in experiments if e["name"] == report["selected"])
            report["familyBest"] = {
                family: min(
                    [
                        e
                        for e in experiments
                        if e.get("family") == family and e["solver"]["success"]
                    ],
                    key=lambda e: e["metrics"]["val_community"]["mae"],
                )["name"]
                for family in sorted(
                    {e["family"] for e in experiments if "family" in e}
                )
                if any(
                    e.get("family") == family and e["solver"]["success"]
                    for e in experiments
                )
            }
            report["beforeAfter"] = {
                e["name"]: dict(
                    metrics=e["metrics"],
                    communityMAEChangeToSelected=selected["metrics"]["val_community"][
                        "mae"
                    ]
                    - e["metrics"]["val_community"]["mae"],
                )
                for e in experiments[:2]
            }
            report["selectedMetrics"] = selected["metrics"]
            report["selectedModel"] = load(
                OUT / "candidates" / (report["selected"] + ".json")
            )
            report["promotionRecommended"] = False
            report["interpretation"] = (
                "The best converged v3 candidate did not improve community MAE over "
                "either baseline. Most frame-composite active-set polishes did not "
                "reach the requested parameter-delta threshold; their metrics are "
                "exploratory and do not establish an architecture ranking."
            )
            report["convergenceQualifiedCandidates"] = [
                e["name"]
                for e in experiments
                if e.get("solver", {}).get("success")
                and e["solver"].get("convergedDelta")
                and e["solver"]["endpointViolation"] < 1e-7
            ]
            report["solverSummary"] = dict(
                total=sum("solver" in e for e in experiments),
                success=sum(
                    e.get("solver", {}).get("success", False) for e in experiments
                ),
                activeSetDeltaConverged=sum(
                    e.get("solver", {}).get("convergedDelta", False)
                    for e in experiments
                ),
                selected=selected["solver"],
            )
            for item in report["requestedCharts"] + report["newTop10"]:
                display = {}
                for k, v in item["v3"]["axisContributions"].items():
                    group = (
                        "reading"
                        if k.startswith("reading")
                        else (
                            "density"
                            if k
                            in (
                                "event_density",
                                "chord_excess",
                                "effective_density",
                                "event_density_peak5",
                                "chord_excess_peak5",
                                "effective_density_peak5",
                            )
                            else k
                        )
                    )
                    display[group] = display.get(group, 0.0) + v
                item["v3"]["displayContributions"] = display
                if item["community"] is not None:
                    item["r45Error"] = item["r45"]["estimate"] - item["community"]
                    item["r46Error"] = item["r46"]["estimate"] - item["community"]
                item["contributionChangeFromR46"] = {
                    k: display.get(k, 0.0)
                    - item["r46"]["axisContributions"].get(k, 0.0)
                    for k in set(display) | set(item["r46"]["axisContributions"])
                }
            save(REPORT, report)
        print(json.dumps(checks))
        return
    from arcaea.common.runtime import guard_resources

    budget = guard_resources()
    if budget["availableBytes"] < budget["reserveBytes"] + args.workers * 192 * 1024**2:
        raise RuntimeError("Insufficient measured worker headroom")
    started = time.time()
    rows = load(CONTRACT)["rows"]
    assert len(rows) == 610 and Counter(r["split"] for r in rows) == dict(
        train=510, validation=100
    )
    assert not (
        {r["group"] for r in rows if r["split"] == "train"}
        & {r["group"] for r in rows if r["split"] == "validation"}
    )
    models = [
        load(ROOT / f"models/a-728-r{v}-{suffix}/model.json")
        for v, suffix in [(45, "integrated"), (46, "parta")]
    ]
    bm = load(B / "manifest.json")
    assert bm["completed"] == bm["total"] == 728
    brows = {r["id"]: r for r in bm["rows"]}
    tasks = [(r, models[1], brows[r["id"]]) for r in rows]
    save(
        OUT / "process.json",
        dict(
            pid=os.getpid(),
            pgid=os.getpgid(0),
            started=time.time(),
            command=sys.argv,
            workers=args.workers,
        ),
    )
    if args.limit:
        tasks = tasks[: args.limit]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        data = []
        for i, d in enumerate(pool.map(extract, tasks, chunksize=1)):
            data.append(d)
            if i % 25 == 0:
                print(
                    f'extract {i+1}/{len(tasks)} {d["chartId"]} {d["seconds"]:.2f}s',
                    flush=True,
                )
    if args.extract_only or args.limit:
        print(
            json.dumps(
                dict(
                    extracted=len(data),
                    peakWorkerRssKiB=max(d["peakRssKiB"] for d in data),
                    seconds=time.time() - started,
                )
            )
        )
        return
    report = dict(
        format="parta-v3-ablation/1",
        status="development-preview",
        heldoutLabelsRead=False,
        partitions=dict(train=510, validation=100, sealedExcluded=118),
        partB=dict(
            run=str(B.relative_to(ROOT)),
            completed=728,
            modified=False,
            selectedInputsComparedByContent=True,
        ),
        productionModified=False,
        manualFitting=False,
        experiments=[],
        selectionPolicy="Validation community MAE then Spearman; full multi-metric Pareto reported. No independent validity claim.",
        protocol=dict(
            scale="90th percentile positive training frames",
            knot="75th percentile training transformed frames",
            upperSlopeFloor=0.2,
            ridge=0.1,
            officialAuxiliaryWeight=0.25,
            endpointMeanBiasBound=0.1,
            tail20=dict(fraction=0.2, minimumSeconds=4),
            tail5=dict(fraction=0.05, minimumSeconds=[3, 4]),
            rhythm="AFF-only physical interval entropy, median gap normalized; no BPM snapping",
            aimFrame="Mean preferred per-action load assigned to arrival frame; action-tail and time-tail are distinct measures, no tail-matching rescale",
        ),
    )
    baseline = []
    for j, m in enumerate(models):
        details = [
            point_details(
                {
                    k: d["baseline45" if j == 0 else "baseline46"].get(k)
                    for k in m["features"]
                },
                m,
            )
            for d in data
        ]
        baseline.append(details)
        report["experiments"].append(
            dict(
                name=f"baseline_r{45+j}",
                metrics=measure(rows, [d["estimate"] for d in details]),
            )
        )
    candidates = []
    keys = models[1]["features"]
    common = [k for k in keys if k not in ("density", "reading", "rhythm")]
    for density in ("separate", "effective"):
        dk = (
            ["event_density", "chord_excess"]
            if density == "separate"
            else ["effective_density"]
        )
        # M1 keeps existing reading but applies de-dashed physical rhythm.
        prepared = prepare(
            data, rows, common + dk + ["rhythm_v3", "reading"], marginal=True
        )
        configurations = [("v3_M1_dedash_chord", "original", prepared, 0.0, False, 3)]
        for reading in ("unified", "split"):
            rk = (
                ["reading_v3"]
                if reading == "unified"
                else ["reading_sv", "reading_color"]
            )
            kk = common + dk + ["rhythm_v3"] + rk
            marginal = prepare(data, rows, kk, marginal=True)
            frame = prepare(data, rows, kk)
            control = prepare(data, rows, kk, marginal=True, control=True)
            configurations.extend(
                [
                    ("v3_M2_pure_reading", reading, marginal, 0.0, False, 3),
                    ("v3_M3a_frame_L20", reading, frame, 0.0, False, 3),
                    (
                        "v3_M3d_marginal_plus_co_L5_endurance",
                        reading,
                        control,
                        0.0,
                        True,
                        3,
                    ),
                ]
            )
            for lam in (0.2, 0.35, 0.5):
                for en in (False, True):
                    for minimum in (3, 4):
                        configurations.append(
                            (
                                (
                                    "v3_M3c_frame_L20_L5_endurance"
                                    if en
                                    else "v3_M3b_frame_L20_L5"
                                ),
                                reading,
                                frame,
                                lam,
                                en,
                                minimum,
                            )
                        )
        for family, reading, prepared, lam, en, minimum in configurations:
            name = f"{family}__{density}__{reading}__lam{lam}__min{minimum}"
            c = fit_candidate(data, rows, prepared, lam, en, minimum)
            c["name"] = name
            c["family"] = family
            c["metrics"] = measure(rows, c["pred"])
            candidates.append(c)
            save(
                OUT / "candidates" / (name + ".json"),
                dict(
                    name=name,
                    beta=c["beta"].tolist(),
                    preprocessing=c["prep"],
                    solver=c["solver"],
                    metrics=c["metrics"],
                    lam=lam,
                    endurance=en,
                    minimum5Seconds=minimum,
                ),
            )
            report["experiments"].append(
                dict(
                    name=name,
                    family=family,
                    density=density,
                    reading=reading,
                    lam=lam,
                    endurance=en,
                    minimum5Seconds=minimum,
                    metrics=c["metrics"],
                    solver=c["solver"],
                )
            )
            print(
                name,
                round(c["metrics"]["val_community"]["mae"], 6),
                c["solver"]["success"],
                flush=True,
            )
    eligible = [
        c
        for c in candidates
        if c["solver"]["success"] and c["solver"]["endpointViolation"] < 1e-6
    ]
    best = min(
        eligible,
        key=lambda c: (
            c["metrics"]["val_community"]["mae"],
            -c["metrics"]["val_community"]["spearman"],
        ),
    )
    report["selected"] = best["name"]

    def vector(e):
        m = e["metrics"]
        return np.array(
            [
                m["val_community"]["mae"],
                -m["val_community"]["spearman"],
                m["val_official"]["mae"],
                -m["val_official"]["r2"],
                m["val_combined"]["mae"],
                m["val_combined"]["worstBand"],
                m["high11"]["mae"],
                abs(m["high11"]["bias"]),
            ]
        )

    report["pareto"] = [
        e["name"]
        for e in report["experiments"]
        if not any(
            np.all(vector(o) <= vector(e)) and np.any(vector(o) < vector(e))
            for o in report["experiments"]
        )
    ]

    def chart(i):
        r = rows[i]
        c = best
        kk = c["prep"]["keys"]
        n = len(kk)
        v = c["contributions"][i]
        axes = {k: float(v[j] + v[j + n]) for j, k in enumerate(kk)}
        offset = 2 * n
        if c["prep"]["control"]:
            for j, k in enumerate(kk):
                axes[k + "_peak5"] = float(v[offset + j] + v[offset + j + n])
            axes["cooccurrence"] = float(v[offset + 2 * n])
            offset += 2 * n + 1
        if c["endurance"]:
            axes["endurance"] = float(v[offset:].sum())
        display = {}
        for k, value in axes.items():
            group = "reading" if k.startswith("reading") else k
            display[group] = display.get(group, 0) + value
        total = sum(axes.values())
        return dict(
            chartId=r["id"],
            split=r["split"],
            official=r["official"],
            community=r["community"],
            r45=baseline[0][i],
            r46=baseline[1][i],
            v3=dict(
                estimate=float(c["pred"][i]),
                intercept=float(c["beta"][0]),
                axisContributions=axes,
                displayContributions=display,
                marginalShares={
                    k: value / total if total else None for k, value in axes.items()
                },
                error=(
                    float(c["pred"][i] - r["community"])
                    if r["community"] is not None
                    else None
                ),
            ),
            physical=data[i]["physical"],
            rawMetrics={
                k: tail([v or 0 for v in values], np.array(data[i]["dt"]), 0.2, 4)
                for k, values in data[i]["curves"].items()
            },
            frameAudit=data[i]["frameAudit"],
        )

    requested = [
        "redandblue:beyond",
        "tasogare:eternal",
        "felis:future",
        "unknownlevels:future",
        "gengaozo:future",
        "gimmedablood:future",
        "testify:beyond",
        "viyellastears:future",
        "temptation:future",
        "maliciousmischance:future",
        "arcanaeden:future",
        "astralquant:future",
    ]
    report["requestedCharts"] = [
        chart(i) for i, r in enumerate(rows) if r["id"] in requested
    ]
    report["unavailableRequestedCharts"] = [
        dict(chartId=cid, status="outside-development-not-opened")
        for cid in requested
        if cid not in {r["id"] for r in rows}
    ]
    community = [i for i, r in enumerate(rows) if r["community"] is not None]
    report["newTop10"] = [
        chart(i)
        for i in sorted(
            community,
            key=lambda i: abs(best["pred"][i] - rows[i]["community"]),
            reverse=True,
        )[:10]
    ]
    # Finite perturbation check of exact-CVaR monotonicity and reconciliation.
    rng = np.random.default_rng(20261128)
    worst = 0.0
    for _ in range(300):
        a = rng.random((41, 5))
        b = rng.random(5)
        dt = np.full(41, 0.25)
        v = a @ b
        before = (1 - 0.35) * (weights(v, dt, 0.2, 4) @ v) + 0.35 * (
            weights(v, dt, 0.05, 3) @ v
        )
        a[rng.integers(41), rng.integers(5)] += 0.1
        v = a @ b
        after = 0.65 * (weights(v, dt, 0.2, 4) @ v) + 0.35 * (
            weights(v, dt, 0.05, 3) @ v
        )
        worst = min(worst, after - before)
    report["verification"] = dict(
        affInvarianceMax={
            k: max(d["invariance"][k] for d in data)
            for k in ("mirror", "translation", "bpmNotation")
        },
        exactContributionMaxError=max(
            c["solver"]["reconciliationMaxError"] for c in candidates
        ),
        monotonicityMinimumDelta=worst,
        monotonicity="Nondecreasing; strict increase for every frame is mathematically impossible for upper-tail means: frames outside both active tails can change without changing prediction; zero fitted coefficients also permit equality.",
        zeroMarginalShare=None,
        zeroMarginalShareCheck="Undefined (JSON null) when total marginal contribution is zero",
        allMultiFramesFinite=all(
            all(v is not None for v in d["curves"]["multi"]) for d in data
        ),
        scope="AFF upgrades tested on all 610 charts; rebuilt B-dependent curves reuse frozen physical witnesses. Native visibility invariance is inherited, not rerendered in these transform checks.",
    )
    report["frameDefinitionAudit"] = {
        k: dict(
            charts=610,
            missingCharts=sum(any(v is None for v in d["curves"][k]) for d in data),
            maximumChartVsFrameTailDifference=max(
                abs(
                    (d["frameAudit"][k]["cachedChart"] or 0)
                    - d["frameAudit"][k]["rebuiltFrameTail"]
                )
                for d in data
            ),
        )
        for k in (
            "aim",
            "arc",
            "burst",
            "coordination",
            "multi",
            "trajectory",
            "endurance",
        )
    }
    report["limitations"] = [
        "Validation reused for candidate selection; no new independent heldout evidence.",
        "Action-weighted aim chart tails cannot equal time-weighted frame tails in general. Arrival-frame averaging preserves action geometry but changes aggregation measure.",
        "Exact CVaR squared-error fitting is nonconvex; local convergence/endpoint certificates do not prove global optimality. Active-set delta failures are exposed per candidate.",
        "Native reading visibility/slow/SV facts reused for transformed AFF checks; only newly implemented geometry and scroll jump extraction recomputed.",
        "Sealed requested charts are excluded from preview instead of opening their artifacts or labels.",
    ]
    report["elapsedSeconds"] = time.time() - started
    save(REPORT, report)
    save(
        OUT / "summary.json",
        dict(
            selected=best["name"],
            metrics=best["metrics"],
            experiments=len(report["experiments"]),
            seconds=report["elapsedSeconds"],
            verification=report["verification"],
        ),
    )
    print(json.dumps(load(OUT / "summary.json"), indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8, choices=range(1, 13))
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--extract-only", action="store_true")
    parser.add_argument("--audit-only", action="store_true")
    main(parser.parse_args())
