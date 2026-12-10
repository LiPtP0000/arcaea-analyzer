# Judgment sources and execution-model discrepancies

Retrieved: 2026-11-26. Scope: internal execution-model research. This file records the pre-repair audit. The subsequent offline repair implements the rules below; the selected difficulty model and live service retain their original semantics. Current code is organized under `src/arcaea`. Historical migration records stay in the local workspace.

## Access and provenance

The old `arcwiki.mcd.blue` homepage announces migration to `wiki.arcaea.cn`. Ordinary HTTP requests to the new site's public MediaWiki API returned the parsed body and original wikitext of the technical pages, including their client-side reader challenge. No userscript or external JavaScript dependency was executed.

| Source | Revision | Revision timestamp (UTC) | Use |
|---|---:|---|---|
| [物量与判定机制](https://wiki.arcaea.cn/index.php?title=%E7%89%A9%E9%87%8F%E4%B8%8E%E5%88%A4%E5%AE%9A%E6%9C%BA%E5%88%B6&oldid=92617) | 92617 | 2026-10-23 16:03:50 | Note count, judgment timestamps, connection rules and judgment deadlines |
| [谱面格式](https://wiki.arcaea.cn/index.php?title=%E8%B0%B1%E9%9D%A2%E6%A0%BC%E5%BC%8F&oldid=91526) | 91526 | 2026-10-20 10:04:32 | AFF fields, noinput auxiliary effects, coordinates and special object forms |
| [机制](https://wiki.arcaea.cn/index.php?title=%E6%9C%BA%E5%88%B6&oldid=94870) | 94870 | 2026-11-17 10:33:58 | Discrete judgment priority, touch-coordinate clamping and touch-count behavior |

The hidden judgment article describes original custom-chart/game-mechanism experiments. The site's default content license is CC BY-NC-SA 3.0. Technical pages request isolation from prominent public navigation; this note is not added to the product UI or its public help links.

## 1. Source judgment layer before execution training

The following are reported mechanism rules, not newly fitted model parameters.

For positive timing density, define `B = abs(BPM at object onset)`. Use `B/2` for `B >= 256`, otherwise `B`; multiply by `TimingPointDensityFactor` to obtain the effective judgment BPM `C`. Let `b = durationMs * C / 60000`.

- A zero-duration long object has no long-note count.
- A positive-duration long object has one base judgment for `b < 1.5`; otherwise its base count is `floor(2*b)-1`.
- Base judgment offsets, expressed in beats, are `0` when `b < 0.5`, `(b-0.5)/2` when `0.5 <= b <= 1`, and `n/2-0.25` for `b > 1`, with `n` beginning at one.
- Judgment deadlines depend on the tick, beat duration, later ticks and connected successors. They can extend past the nominal object tail. Geometric presence still limits where the contact is actually usable.

The reported deadline is the minimum of the tick plus a quarter beat plus 500 ms, the tick plus one beat, the second following tick when present, and the successor Arc onset for a connected Arc's final tick.

**Concrete discrepancy:** at BPM 150, density 1 and duration 1000 ms, the reported four base tick offsets are 100, 300, 500 and 700 ms. The current Hold coverage helper constructs four body windows beginning at 200, 400, 600 and 800 ms, and separately forces a nominal head contact. These are different source constraints. The need for an independent mandatory Hold-head judgment must be established from the game mechanism, rather than inferred from the current planner's head action.

Current code locations:

- `backend/src/features.cpp::hold_requests`: Hold windows, density fallback and `bpm >= 255`.
- `backend/src/geometry.cpp::requests`: Arc request timing and deadline approximations.
- `backend/src/arc_simplify.cpp::Context`: onset BPM and judgment interval construction.
- `backend/src/geometry.cpp::inspect`: another `bpm >= 255` interval construction.

## 2. Two separate connectivity graphs

The judgment article reports an Arc connection when types match, the horizontal endpoint difference is strictly below 0.1, vertical endpoints are equal, and the time difference is strictly below 10 ms. Color and intervening timing statements do not prevent this judgment connection. Connected successors can receive an additional tick, and predecessor/successor tick positions can change.

`backend/src/geometry.cpp::chains` currently groups by timing group and color, uses horizontal/vertical tolerances of 0.011 and a five-millisecond time neighborhood, and retains only unambiguous one-to-one continuations. This is an execution-chain heuristic, not the reported judgment-connection relation.

The architecture should therefore maintain both:

1. A **source judgment graph**, used to construct every scoring tick and its window, with connection tests independent of chosen fingers.
2. An **execution control graph**, used for physical finger ownership, color restrictions, shared paths and actual handoffs.

Changing the execution-chain color grouping alone would conflate these two jobs. Source tick changes must remain independent of which plan is selected.

## 3. noinput has more than one role

The AFF-format article reports that noinput objects generate no scoring judgments, while noinput Arcs retain some auxiliary behavior, including color relaxation at different-color intersections.

The current canonical event preparation removes noinput events before `Prepared.arcs` is constructed. This preserves a zero scoring contribution but also removes any auxiliary geometry. The execution model needs separate representations for scoring requests, auxiliary judgment geometry and visual reading content.

Consequently, invariance tests should distinguish inert decorative additions from auxiliary Arcs that alter legal hand exchanges. Requiring the same hand plan after every possible noinput addition would contradict this reported mechanism.

## 4. Capacity and discrete priority

The public mechanism article distinguishes the four displayed touch guide lines from the number of accepted touch contacts. The current four-slot planner limit is an implementation/profile limitation, rather than evidence for a four-touch game limit.

The article also reports selection priority when one touch could hit several objects: earlier discrete objects take priority; simultaneous ground and sky taps prioritize the sky tap; an untouched Hold and sky tap prioritize the Hold. Continuous Hold/Arc behavior has separate sharing rules.

The source-coverage DRC should model which object a touch actually consumes. Spatial overlap alone is not a sufficient certificate for satisfying multiple discrete objects. Boundary clamping of sky touches is another distinct judgment operation and should not be replaced by an arbitrary reach clamp.

## 5. Special cases and an explicit source disagreement

- `BPM == 0` and `TimingPointDensityFactor == 0` are reported to produce different Arc behavior. Replacing both by a positive default loses this distinction.
- The judgment page describes anomalous early tick behavior for negative timing density; the format page says negative density is clamped to zero. These reports should be reconciled with version-specific minimal examples before choosing an implementation.
- A designant Arctap can require an input without contributing to score count. Required physical actions and scoring exposure are therefore different ledgers.
- Your Best Nightmare BYD is the catalog exception for green Arcs. The official input keeps them as visual traces with no judgment, physical contact or load. Its `__anomaly` input replays those Arcs as required for comparison and is available only as a chart and hand-sequence preview. The corpus keeps the ordinary chart ID for model data.
- The format page describes width-scaled sky objects and other special forms. Unsupported forms need explicit handling rather than ordinary-tap defaults.

## 6. Detection fixtures to implement next

| Fixture family | Independent condition | Intended check |
|---|---|---|
| BPM boundary | 254.999, 255, 255.999, 256 | Exact density transition; all request producers agree |
| Short/long note boundaries | Beat lengths around 0, 0.5, 1 and 1.5 | Count, first tick and rounding |
| Connected Arcs | dx around 0.1, dt around 10 ms, exact/unequal y | Strict judgment-graph boundaries |
| Connection ownership | Same geometry with changed colors/groups | Tick relation separated from finger-control relation |
| Tail scheduling | Same tick set with different legal release times | Judgment deadline separated from nominal tail and contact presence |
| Auxiliary noinput | Inert decoration versus a color-relaxing intersection | Zero score exposure with preserved auxiliary effect |
| Discrete competition | Ground/sky/Hold onset at the same or nearby timestamps | Contact consumption and priority |
| Physical/score separation | Ordinary and designant Arctaps | Required input without invented score mass |
| Expanded contacts | More than four accepted source contacts | No silent collapse into four planner slots |
| Density degeneracies | Zero BPM, zero density and negative density | Explicit behavior and unresolved version disagreement |

These fixtures should establish source constraints before rerunning execution DRC, generating automatic teacher plans or training a proposal policy. Existing DRC counts remain measurements under the current native request model; this audit has not recomputed them under the newly gathered rules.


## Repair notes

The single source implementation is `src/arcaea/judgment/source.cpp`; the joint planner and independent replay are `src/arcaea/execution/schedule.cpp`. Judgment, execution and technique rules live in `rules/` and generate `docs/design-rules.md`.

The prerepair candidate used coincident Arc centers. B001 replaces this with the creator-described strict game-plane distance below 200. The analyzer normalization is one unit per850 game units; raw AFF horizontal/vertical scales are850/450. Cached 30fps Testify frames show grey judgment regions while centers remain distinct, contradicting center coincidence. Retained noinput geometry participates. Full dye acquisition, group release and cooldown remain separate B-acceptance requirements. The multi-demand classifier remains distinct from the chosen plan: an extra finger in a heuristic candidate is not alone proof that the source cannot be performed with two contacts.

The source does not reconcile negative timing-density behavior, establish exact zero-density timing windows or provide a normal witness for an Arc starting at zero BPM. Such rows are `unsupported`, with their source objects and counts retained. A one-tick connected predecessor cannot copy a previous tick; that degenerate outgoing adjustment remains unchanged rather than inventing a timestamp. Ordinary normal-corpus multi-tick connection boundaries have independent fixtures.

### Hold activation repair, 2026-12-03

Hold activation now requires an actual down inside the present Hold box. Dragging an existing contact into an untouched Hold cannot score its ticks. Activation persists after release, allowing subsequent coverage or handoff; a single-tick Hold retains its long-note window.

Candidate validation and input priority use the contacts retained after an edit. Replacing an active episode cannot borrow that episode's discarded down. A retained prefix is appended before checking the resumed episode; joint placement and postponed entry follow the same rule. Independent chronological replay enforces activation without consulting the candidate's declared hits.

Native regressions cover mirrored short and long Holds, inactive and activated checkpoint continuation, handoff after release, all four lanes with a one-state beam, and legal excursions that preserve an activating prefix. Fresh full-pipeline validation in `runs/hold-retained-state-20261203/` passed for `csqn:future` and `alterego:eternal`, including independent replay with zero missing Hold judgments. The earlier four missing judgments on csqn are all absent. These software results do not establish human feasibility or prove that every remaining corpus failure is resolved.

The frozen run in `runs/baseline-732-hold-motion-20261203/` predates the retained-state candidate repair. Its results remain evidence of that snapshot, not validation of the repaired search.

### Second-round investigation after aeb1456

Fresh serial full-pipeline runs of `crystalgravity:future` and `goodtek:beyond` both pass red-line, yellow-line and software acceptance under the committed code. Independent replay agrees. Their frozen-snapshot residuals (one Arc judgment and two ground inputs respectively) therefore do not establish current failures. Results are in `runs/baseline-round2-20261203/results.json`.

`eternitybreak:future` still reproduces one E007 wrong-hand acquisition with full score coverage: left contact `contact-50` acquires color 1 from `object-151` at 44227.0000002 ms. The chronological dye trace shows alternating release and acquisition across adjacent short blue/red Arcs. Moving only the left path locally removes this occurrence but creates the same error on the next red Arc; extending that left-only change lets the right contact acquire blue instead. A repair must account for both controllers across the motif, rather than accepting a shifted error.

A diagnostic paired-clearance witness shifts the left/right paths outward by 0.16 analyzer units, ramps in between 44163 and 44183 ms, and ramps out between 44558 and 44578 ms where the contact survives. Whole-chart independent nominal replay passes with coverage 1 and zero issues. The original and three probe results are preserved in `runs/baseline-round2-20261203/eternitybreak-*-clearance-probe.json.gz`. This is a diagnosis, not a song-specific production rule or a completed general repair. Mirror replay, endpoint perturbations and motion admission remain required before promoting such proposals into the automatic search.

The frozen baseline completed all 732 charts: 616 red-line clean, 536 yellow-line clear, 521 software accepted and zero runtime errors. These overlapping counts describe the frozen snapshot. They are not a full-corpus measurement of aeb1456.

| Fresh second-round chart | Issues | Software accepted |
|---|---:|---|
| crystalgravity:future | 0 | yes |
| goodtek:beyond | 0 | yes |
| eternitybreak:future | 1 E007 | no |
| loschen:future | 10 E006, 2 E007 | no |
| magnolia:future | 0 | yes |

All five fresh outputs were checked by a separate native replay. Loschen is a search-quality regression candidate: its fresh output is worse than the frozen plan, whose contacts still replay under the current rules with full coverage and just one E007. This comparison diagnoses selection/proposal quality; frozen contacts were not supplied to fresh generation or substituted for its output. The next implementation work should address paired-controller clearance and investigate why Loschen's search selects the dye/cooldown cascade. No second-round production algorithm change has been made yet.


### Connected-control validation, 2026-12-03

The detector now preserves linear same-color control chains across short Arc boundaries and accumulates conservatively separated prefix/interior/suffix support. Missing Holds with sustained ergonomic evidence receive bounded thumb proposals before broad carrier replacement. The proposals retain all old contacts and independently reconstruct coverage, input consumption, hard constraints, margins, finger applicability and same-hand geometry. Endpoint diagnostics follow the existing configured policy; default nominal admission is unchanged.

Serial build and `npm test` passed, including new mirrored source-splitting, separated-prefix, interrupted-support and adjacent three/four-control regressions. The existing GCC13 RTL block-reordering crash required a policy-translation-unit-only compiler workaround.

Fresh AFF-only validation covered the 29 unresolved charts that used auxiliary fingers in the preceding Hold rerun. Original green charts were excluded. The three pilot charts, three specifically requested complex charts and 23 remaining charts shared a maximum of twelve single-threaded workers, with no duplicate generation. Raw issue counts fell from 599 to 506; runtime errors were zero. Thirteen improved admitted outputs were selected into the mixed baseline, now 651 red-line clean and 549 software accepted. This is not a complete 732-chart rerun.

#1f1e33 and II are red-line clean under independent replay; their motion screen remains unresolved. CHAOS also becomes red-line clean and passes software acceptance. Tempestissimo BYD improves from ten missing judgments to three. Its remaining Holds have sustained evidence, but both thumb alternatives are rejected by the combined same-hand geometry/technique guard against the current contact calendar; detecting the segment does not itself complete its execution.

Cataclysm Cry INS improves from 32 issues to 16, with ten Arc misses and six dye/hand issues remaining. Pragmatism BYD retains 67 issues: registered four-down packets are present, but some complete packet assignments remain stalled; its first incomplete four-down packet has only two active indices. Axium Divergence BYD produces 95 issues versus the selected baseline's 92 and is not promoted. Its 84 Hold misses belong to two long Holds without applicable certificates amid overlapping low Arcs of both colors and multiple timing groups. This remains a sharing/activation/admission investigation, not a proven multi-finger lower bound.

All comparison rows, selected origins and remaining failures are preserved in `runs/multifinger-connected-controls-20261203/`. The active execution baseline reference is `runs/baselines/execution-current.json`.
