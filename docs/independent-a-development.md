# Independent A development after sealing the first holdout

Commands for retired experiments below record the original workflow. Use the historical Git revision to reproduce those experiments.

The original `a-independent-20261126-r1` evaluation remains the once-opened final
candidate audit. Further work uses the original 510 training and 100 validation
charts. It does not read final chart artifacts, fit on their labels, or publish
new estimates on that holdout as independent evidence.

```sh
./analyzer a-refine prepare --parent runs/a-independent-20261126-r1 --directory runs/NEW_DEVELOPMENT
./analyzer a-refine localize --directory runs/NEW_DEVELOPMENT
./analyzer a-refine calibrate --directory runs/NEW_DEVELOPMENT
./analyzer a-refine fit --directory runs/NEW_DEVELOPMENT --replicates 200
./analyzer a-refine aim-audit --directory runs/NEW_DEVELOPMENT
./analyzer a-refine trace-audit --directory runs/NEW_DEVELOPMENT
./analyzer a-refine report --directory runs/NEW_DEVELOPMENT
./analyzer a-study explain --directory runs/NEW_DEVELOPMENT --chart-id CHART_ID --output EXPLANATION.json
```

`a-refine` deliberately has no `finalize` action. Its dataset loader rejects a
row outside train/validation before opening that chart's feature artifact. The
prepared contract records immutable parent input references and unchanged label
provenance. No new B selection, solve, repair, reprice, deployment or shared
database write takes place. New outputs stay under the development directory.

## What local replay support establishes

The fixed report's actual hit IDs, Source IDs, contact IDs and consumption times
are reconciled against the saved Source and contact lifetime. Missing or
inconsistent hits create unknown intervals. Saved hard issues, Source issues,
point or interval dye ambiguities, malformed paths and unadmitted extra contacts
exclude a two-second context on either side. Unlocated unsupported evidence
excludes the whole chart. These are A input reliability masks, not altered game
judgment rules or a new B acceptance proof.

Ordinary precision-risk warnings are reported separately; they are neither a
missing hit nor a prediction input. Reliable local paths can be measured even
when a distant part of the chart fails. This does not establish a human-optimal
hand division or a complete technique explanation.

Unknown samples remain null. A fixed manual comparison clip must have complete
local support to receive a value; a partially known clip is not zero padded or
renamed valid. Aim also checks the previous release/current arrival boundary.
The endurance interaction still requires an entirely known prefix: restoring
local coverage later cannot retroactively invent known fatigue history.

The numerical hand formulas are shared with the original independent extractor.
Their refactor is checked for equality on supported samples. Local evidence
records absolute AFF times, contacts, actual judgment IDs and a contact-to-Source
map. `trace-audit.json` reconciles all 610 development charts. Whole-chart
unknown hand features in the primary total-model input remain unknown; local
clips are used to recover developer comparisons and training-song scale anchors.

## ML changes and attribution

One experiment changes the quality loss weights to uniform weights; quality
flags still never enter inference. One changes the additive basis to a convex
upper hinge in normalised log units. One adds training-only endpoint mean-bias
constraints, with declared combined variants and a looser-bound sensitivity.
Every experiment records a single-factor parent. The density, aim, Arc, rhythm,
reading, coordination and multi definitions are not changed to fit total labels.

For the ordinary two-segment monotone model, each axis uses
`w0 min(z,1) + w1 max(0,z-1)`. For the convex variant it uses
`w0 z + w1 max(0,z-1)`, with both coefficients nonnegative. Thus the latter
cannot lower its high-end log-unit slope. This is an explicit combination
hypothesis, not proof that a physical demand formula is correct. Its observed
regression remains in the report.

Endpoint constraints restrict the mean training residual in official 7/8 bands
and the community high band to the model's declared tolerance. Labels only
construct training loss/constraints and diagnostics. Inference still receives
only physical demand measurements, training-frozen references and common model
coefficients. Original label values are never altered.

The validation choice was declared before fitting: allow at most 0.01 extra
community overall MAE relative to the matched baseline, require lower community
macro MAE, no worse community worst-band MAE, and no worse official low-end MAE.
This development criterion does not guarantee each individual band improves.
The report explicitly retains the official 7-band regression and its small n.

All omissions retrain under identical partitions, loss weights, calibration,
regularisation and endpoint constraints. Infeasible omissions are recorded as
infeasible rather than silently relaxing conditions. Bootstrap resamples only
training song families and refits preprocessing/constraints. Developer prototype
units remain fixed; raw bootstrap weights and contributions are saved. Prediction
rank stability and contribution rank stability are distinct reported results.

## Aim geometry study

The unselected study reads existing Source acceptance geometry. A previous
release point already within the next target's accepted region needs no spatial
relocation, even if the selected B contact centres differ. Multiple Source hits
at the first consumption time use the intersection of their target regions.
Moving Arc targets outside their authored interval remain unknown when their
scroll-dependent post-tail position cannot be reconstructed by this study.

Required distance is the distance to the target region. Directional width uses
an ellipsoid approximation from the finite horizontal/vertical spans; it is not
an exact motor-tolerance model. Movement cost and Fitts-type precision cost are
kept separate. A ground target can have unbounded vertical extent, but moving
down into that region still costs displacement: a precision-only formula fails
this constructed zero-point test even if it fits one more developer comparison.

The current down-time and first-consumption-time budgets are separate variants.
The latter also requires a consistent Arc entry/control boundary before it can
be composed with Arc control. None of these variants was inserted into the
selected development score model. Parameters, rejected variants and per-move
Source witnesses remain in `aim-formula-audit.json`, `aim-witness/` and the
formula catalogue's explicit study exporter.

Software, construct validity, developer comparison agreement and predictive
performance remain separate acceptance claims. Passing a development score rule
is not a publication decision or a new independent final validation.
# Coordination event geometry continuation

`./analyzer a-refine coordination-audit --directory runs/a-development-20261126-r3 --parent runs/a-development-20261126-r2`

This action uses only the parent's frozen training and validation rows. It does
not fit a score model, select B, or access final-heldout chart artifacts. The
protocol is written before chart measurements. `coordination-audit.json` keeps
all charts and existing developer pair results, including unknown clips.

The single changed factor is event geometry: instead of the other contact's
initial point, observe its interpolated path at the current event time. A
recently released contact uses its endpoint within the unchanged recency gate.
The continuous relative-motion proxy, event order, crossing-state history,
aggregation and input masks remain fixed. Coordinates have normalized screen
units; local discrete demand is crossing plus absolute crossing change, with
zero when both are zero. Supported chart summaries keep the parent's upper-tail
time aggregation. Missing intervals remain unknown, and partial chart summaries
are not inserted into a whole-chart prediction dataset.

Parameters come from the audit artifact. `independentCoordinationStudyFormulas`
in the formula catalog renders those values. Changed-event witnesses include
both contact IDs, current and original points, preceding crossing state, and
Source object links. Legacy parity is checked before accepting each chart.
Synthetic checks cover path subdivision, current-time interpolation, release,
rest recency and mirror plus hand swap. A counterexample deliberately retains
positive demand for two uncrossed independently moving hands: it demonstrates
that this geometric repair does not validate the full coordination formula.
Crossing-state memory across a rest also needs a separate single-factor study.

# Supported fresh-press cadence continuation

```sh
./analyzer a-refine burst-audit --directory runs/NEW_BURST_STUDY --parent runs/a-development-20261126-r2
./analyzer a-refine burst-fit --directory runs/NEW_BURST_STUDY --replicates 200
./analyzer a-refine burst-report --directory runs/NEW_BURST_STUDY
./analyzer a-study explain --directory runs/NEW_BURST_STUDY --chart-id CHART_ID --output EXPLANATION.json
```

The burst audit declares four sequential factors before computing measurements:
supported short runs, opportunity aggregation, required fresh-press provenance,
and simultaneous same-hand packets. The semantic primary is the final packeted
tap/sky version; it is not selected by whichever proxy yields the smallest
difficulty error. The copied B plan is never changed. Source task density and
other demand formulas remain unchanged. Missing full-chart hand measurements
remain null even when some local intervals are measurable.

Burst has units of excess activations/s. A single action and rates not above
the declared threshold have a genuine zero. Support and rate must come from
the same contiguous run. Each action uses its greatest supported load, and
the chart uses an upper action tail with a minimum support budget. The model
contains the exact threshold, span/gap limits, support count and packet window;
the formula catalog reads them from `formulas.burstSupported`. Frozen input
feature schema 6 is retained in the source snapshot. Effective reconstructed
feature version 7 and the method override are explicit in the new candidate.

The controlled combination first fits a non-burst base. Its coefficients and
scales remain fixed across all burst variants. A second training stage fits a
common nonnegative gain, offset and two nonnegative burst spline terms using
the same loss and training-only endpoint constraints. This prevents a formula
comparison from silently reassigning weight among the other correlated axes.
Flattening the two stages yields the ordinary interpretable spline candidate;
tests verify exact prediction equivalence, preserved base-axis ratios, and
isolation from validation labels and preprocessing values.

Every omission retrains both stages. Training-family bootstrap also refits both
stages and preprocessing, while existing developer anchor units remain fixed.
The original alternate B snapshot is used for sensitivity without reselection.
The audit includes all original developer pairs and unavailable cases, grade
coverage and required-press provenance failures. These comparisons are used in
development and are not independent validation. `burst/*.json.gz` links each
action to its Source objects, contacts and the exact run that supports its
load. Effective `features/*.json.gz` and action-tail contribution allocation
ensure the English explanation CLI uses the reconstructed input rather than
silently reading the original burst column.

# Bounded endurance continuation

```sh
./analyzer a-refine endurance-audit --directory runs/NEW_ENDURANCE_STUDY --parent runs/a-development-20261126-r2 --limit 3
./analyzer a-refine endurance-audit --directory runs/NEW_ENDURANCE_STUDY --parent runs/a-development-20261126-r2
./analyzer a-refine endurance-fit --directory runs/NEW_ENDURANCE_STUDY --replicates 200
./analyzer a-refine endurance-report --directory runs/NEW_ENDURANCE_STUDY
./analyzer a-study explain --directory runs/NEW_ENDURANCE_STUDY --chart-id CHART_ID --output EXPLANATION.json
```

This study preserves the original B/AFF/labels and development partitions. Its
activity index measures required fresh pressing, union occupation per physical
finger, and fixed path travel. It is invariant to duplicated Source objects,
compatible duplicate contact descriptions and collinear path subdivisions.
Conflicting simultaneous paths for a single finger are unknown. The activity
index is an explicit proxy and does not measure force, free-flight motion or
all positioning precision.

The four controlled formula stages are legacy with bounded unknown history,
new activity pooled across hands, new activity with separate hand states, and
separate histories interacting with each hand's own current activity. No total
label chooses among these semantics. The non-endurance base coefficients and
scales are frozen across formula variants; a common gain, offset and two new
nonnegative coefficients are fitted. Each omission retrains both stages.

Unknown saturated forcing ranges over [0,1]. The asymmetric exponential update
is increasing in its previous state and forcing, so propagating interval bounds
is conservative. Hot and cold histories are the identical variable in the
first fresh window and have zero extra history there. Known local challenge,
hand maximum and monotone time-tail aggregation preserve the bounds. An unknown
local challenge stays unknown. Interval midpoints/endpoints and confidence
widths never become difficulty predictors. Whole-chart points still require a
globally usable frozen replay and complete observation.

For the existing focus-labelled fatigue comparisons, history starts at the
shown `startMs`, and only `focusStartMs` through `focusEndMs` is scored. Activity
is re-extracted for partial boundary bins, excluding hidden pre-clip presses.
The preceding independent continuation used full-chart history for these tasks;
its calibration mismatch is retained in the issue log. Changing alignment and
calibrated comparison units can change developer coverage/agreement without
establishing a better fatigue driver. All reused answers remain development
data, including any task originally named validation.

Effective feature version 8 records `formulas.enduranceBounded`; its parameters
and zero/readout rules are rendered from the candidate by the formula catalog.
`endurance/*.json.gz` preserves per-hand activity components, contact-to-Source
links, history bounds, unavailable intervals and focused context measurements.
The generic explanation CLI reads effective feature records and reconciles
the complete contribution ledger. No active model selection or deployment is
performed.

# Source target acquisition and Arc-control phases

```sh
./analyzer a-refine entry-audit --directory runs/NEW_ENTRY_STUDY --parent runs/a-development-20261126-r2 --limit 3
./analyzer a-refine entry-audit --directory runs/NEW_ENTRY_STUDY --parent runs/a-development-20261126-r2
./analyzer a-refine entry-fit --directory runs/NEW_ENTRY_STUDY --endurance-parent runs/a-development-20261126-r5 --replicates 200
./analyzer a-refine entry-report --directory runs/NEW_ENTRY_STUDY
./analyzer a-study explain --directory runs/NEW_ENTRY_STUDY --chart-id CHART_ID --output EXPLANATION.json
```

Effective feature version 9 reads the frozen Source implementation's rectangular
accepted regions and timing-primitive mapping, including targets consumed after
their authored interval during scroll reversal. The earlier ellipsoid-width
and authored-time-only prototype is retained as a failed control. Actual saved
hits are checked against the frozen acceptance geometry; failures mean unknown
evidence, not a different B rule.

Two positioning hypotheses are explicit: minimum feasible displacement from the
saved release pose, and a preferred transition between canonical Source target
references. The latter is not a required-motion lower bound or a physiological
precision model. Using previous canonical targets prevents arbitrary B parking
positions from creating recentering effort for repeated identical targets.
Both retain separate displacement, tolerance and available-time measurements.

The shared phase hypothesis assigns discrete Source transitions, including
in-contact transitions, to Aim. Continuously contacted connected Arc obligations
form disjoint control spans. Compatible non-fresh zero-gap contact splits are
internally joined for representation invariance, preserving raw contact IDs.
Arc speed/turning stencils stay inside their control span. This is a conditional
measurement of the saved B path, not proof of minimum necessary Arc motion.

All six variants use a fixed non-Aim/non-Arc base and the same common gain,
offset and nonnegative two-piece terms. Endurance has zero weight in every
matched control following the preceding training result; its old hidden
Aim/Arc-based activity cannot leak reconstructed axes into the base. Physical
endurance raw values remain present and traceable even though they do not
contribute. The original candidate is reported separately for attribution.
The joint stage uses a small convex QP with primal/dual/stationarity certificates;
these prove numerical optimality only, not construct validity.

`entry-control/*.json.gz` records Source regions, actual times, preferred and
required displacement/precision, original and joined contacts, target entries,
control spans and their segment ledger. All omissions and family resamples
retrain both stages. Existing manual annotations remain developer evidence;
the preferred phase formula regresses Aim agreement from 4/8 to 3/8. Its improved
validation MAE does not establish valid demand semantics or authorize deployment.

# Inter-hand dependency continuation

```sh
./analyzer a-refine dependency-audit --directory runs/NEW_DEPENDENCY_STUDY --parent runs/a-development-20261126-r6 --limit 3
./analyzer a-refine dependency-audit --directory runs/NEW_DEPENDENCY_STUDY --parent runs/a-development-20261126-r6
./analyzer a-refine dependency-fit --directory runs/NEW_DEPENDENCY_STUDY --replicates 200
./analyzer a-refine dependency-report --directory runs/NEW_DEPENDENCY_STUDY
./analyzer a-study explain --directory runs/NEW_DEPENDENCY_STUDY --chart-id CHART_ID --output EXPLANATION.json
```

Effective feature version 10 changes only coordination relative to the preceding
effective features. Its six factors retain legacy, current-time geometry,
full-rest memory reset, removal of independent relative speed, simultaneous
pose observation, and required-press interleaving phase. Simultaneous pose
updates prevent a common translation from generating false crossings by
comparing one new hand with the other old hand. Raw B contacts remain unchanged.

Temporal phase is `4 phi (1-phi)`, where an own-hand required tap/sky packet lies
within two adjacent opposite-hand packets. It is a bounded structural departure
from synchronous pressing, not a measured physiological timing cost. Per-cycle
means and pointwise overlap means avoid another action-rate multiplier. Exact
integration supplies the timeline, and the candidate controls packet, period,
weight and tail parameters. Unsupported provenance and context stay unknown.
Developer clips omit brackets outside their shown context. Synchronous precision,
role transfer, different continuous tasks and stale memory during prolonged
one-hand work within one joint work episode remain limitations.

Every matched model uses one frozen non-coordination base and a common gain,
offset and nonnegative coordination slopes. Omissions retrain both stages.
An additional conditional study refits both stages and preprocessing on the
208 replay-usable training charts and evaluates the 39 matching validation
charts. This subset has only eight community labels and lacks broad high-end
and necessary-multi coverage. Improved conditional results do not imply a
whole-library improvement. The primary whole-corpus criterion regresses and
is retained as a rejected result.

`dependency/*.json.gz` preserves Source-backed press packets, phase brackets,
contact links, work episodes, spatial events, component curves and reliability
masks. `formulas.coordinationDependency` in the explicit candidate supplies
parameters to the formula catalog. The generic explanation CLI points to this
ledger and exactly reconciles segment and population-imputed contributions.

# Demand-specific local multi evidence

```sh
./analyzer a-refine multi-evidence-audit --directory runs/NEW_MULTI_STUDY --parent runs/a-development-20261126-r7 --limit 3
./analyzer a-refine multi-evidence-audit --directory runs/NEW_MULTI_STUDY --parent runs/a-development-20261126-r7
./analyzer a-refine multi-evidence-fit --directory runs/NEW_MULTI_STUDY --replicates 200
./analyzer a-refine multi-evidence-report --directory runs/NEW_MULTI_STUDY
./analyzer a-study explain --directory runs/NEW_MULTI_STUDY --chart-id CHART_ID --output EXPLANATION.json
```

Effective feature version 11 preserves the exact parent demands except multi.
It fixes point/interval issue localization, separates risk-only strata, verifies
registered Source packet and continuous-control support, uses the proved overlap
for pure continuous certificates, and restricts the intensity to the certified
task's own contacts. The existing physical formula remains an experimental
proxy; recovering data is not a claim of human demand validity.

The old multi gate treated every timeMs-only warning or ambiguity as global.
Correct localization recovers 85 eligible certificates instead of 42, and two
complete positive conditional scalars instead of one in the development set.
Those two charts are both training charts. Of the 249 demand-observed charts,
247 are ordinary replay-usable zero-multi charts. The remaining 361 values stay
null. Other hand demands on a locally complete multi chart can remain missing.
This distinction corrects shorthand about globally unreliable multi charts:
global unreliability does not erase every local component observation.

Continuous support requires one actual contact over the proved Source interval,
unique actual hits and accepted positions. The saved registered Source premise
is not re-proved as a complete global protection-token or necessity algorithm.
Pure three-control overlap is covered by constructs but is absent from this
frozen portfolio; control-plus-down requires an extra finger at the down packet,
not over the entire surrounding two-hand hold.

Each of six matched models shares a fixed other-axis base. Both stages and
preprocessing are retrained for omissions, family bootstrap and the fixed
demand-observed conditional cohort. No positive multi chart is observed in
validation, and no original multi comparison is usable on both sides. All
central multi slopes are zero. The report therefore rejects predictive and
whole-formula acceptance while retaining the data-localization correction.

`multi-evidence/*.json.gz` records Source proofs, contacts, support, risk/hard
localization, all rejected reasons and curves. `formulas.multiEvidence` supplies
every exposed intensity and aggregation parameter to the catalog. The English
CLI reports the explicit registered-family scope, component availability and
original B quality without upgrading global execution status. The initial
untrained narrow-family audit remains under before-control-family/.

# Registered multi geometry without invented hands

```sh
./analyzer a-refine multi-geometry-audit --directory runs/NEW_GEOMETRY_STUDY --parent runs/a-development-20261126-r8 --limit 3
./analyzer a-refine multi-geometry-audit --directory runs/NEW_GEOMETRY_STUDY --parent runs/a-development-20261126-r8
./analyzer a-refine multi-geometry-fit --directory runs/NEW_GEOMETRY_STUDY --replicates 200
./analyzer a-refine multi-geometry-report --directory runs/NEW_GEOMETRY_STUDY
./analyzer a-study explain --directory runs/NEW_GEOMETRY_STUDY --chart-id CHART_ID --output EXPLANATION.json
```

Feature version 12 adds `multi_geometry` while retaining every previous demand,
including actual multi nulls. It reads frozen registered task premises and AFF
Source geometry, not actual B trajectories or quality. For each permitted
abstract two-hand task partition it measures within-hand target extent and
extra target precision beyond one baseline task per hand. The primary minimizes
their sum under a shared partition. Conservative Source acceptance envelopes
give a conditional lower bound on this geometric cost. The descriptor is not
an executed hand plan, simultaneous anatomical span or complete human demand.

No-certificate zero means no positive bound in this registered family; unsupported
premises are null. These meanings stay separate from unavailable actual hands.
Moving-control envelopes deliberately cover the full authored trajectory and
can be loose. The inherited packet footprint is not occupation duration.
Preferred reference and margin variants are explicit sensitivities, not proofs
of necessary positions. Full-multi developer comparisons cannot directly order
a one-sided component and are not used as its numerical scale anchors.

The six variants share the exact preceding count backbone. Each omission and
family bootstrap refits the original stages and training-only preprocessing.
R9 has 17 positive charts, only one in validation. Its primary community MAE
regresses from 0.183920 to 0.187068 and remains rejected. The scoped construct
implementation and prediction acceptance are reported separately. Model-owned
`formulas.multiGeometry` supplies formula parameters; `multi-geometry/` and the
English explanation link all Source tasks, candidate partitions and time curves.

# Fixed-base residual combination

```sh
./analyzer a-refine residual-geometry-prepare --directory runs/NEW_RESIDUAL_STUDY --parent runs/a-development-20261126-r9
./analyzer a-refine residual-geometry-fit --directory runs/NEW_RESIDUAL_STUDY --replicates 200
./analyzer a-refine residual-geometry-report --directory runs/NEW_RESIDUAL_STUDY
```

This combination-only study reuses the identical joint geometric descriptor.
It separates free common calibration, fixed offset/gain and tied geometric
slopes. The predeclared primary fixes offset zero and gain one, and ties both
nonnegative spline slopes. Every zero new demand leaves the full base prediction
unchanged. Every omission and family bootstrap rebuilds the count backbone and
training-only scales before the residual stage. `residualStage`, the explicit
flattened model and `stageSolver` retain its constraints and numerical evidence.
The catalog reads those values and displays the actual fixed/tied equations.
These constraints do not upgrade geometric or human-demand validity.

# Joint-supported coordination memory

```sh
./analyzer a-refine memory-audit --directory runs/NEW_MEMORY_STUDY --parent runs/a-development-20261126-r10 --limit 3
./analyzer a-refine memory-audit --directory runs/NEW_MEMORY_STUDY --parent runs/a-development-20261126-r10
./analyzer a-refine memory-fit --directory runs/NEW_MEMORY_STUDY --replicates 200
./analyzer a-refine memory-report --directory runs/NEW_MEMORY_STUDY
```

Feature version 13 changes only coordination. It separates a joint hand
context from the union of all contacts: extended single-hand work cannot keep
a stale opposite-hand crossing alive. The first newly available joint event
has current crossing depth and no fabricated transition from a zero position.
Visible-context clips also clear state before the shown start. Required-press
phase remains unchanged; cross-only is a declared overlap sensitivity.

R11 preserves all other features and missing actual hands. Its six usable
developer comparisons improve from three to four agreements, which remains
development evidence. The primary whole-library MAE improves from 0.179665
to 0.178960 against its matched architecture, but the worst-grade acceptance
condition fails. Replay-usable retraining improves 0.162027 to 0.159884 on just
eight community validation labels. No independent or full human validity is
claimed. All omissions and group resamples rebuild every fitted stage.
`formulas.coordinationMemory` supplies the actual memory/aggregation parameters;
`memory/` and English explanations retain expiry and event witnesses.

# AFF Arc reference geometry audit

```sh
./analyzer a-refine arc-reference-audit --directory runs/NEW_REFERENCE_STUDY --parent runs/a-development-20261126-r11 --limit 3
./analyzer a-refine arc-reference-audit --directory runs/NEW_REFERENCE_STUDY --parent runs/a-development-20261126-r11 --limit 50
```

Continue pending batches until the fixed development rows are measured. This
audit has no total-fit action. It separates frozen centre sum, reference-role
grouping, window support, maximum pooling and accepted-region geometry. Exact
one-dimensional interval variation gives a conservative planar sampled-path
bound. This reference is in Source coordinates, not a complete legal execution
or a replacement for unavailable actual hand Arc control. Clip windows are
rebuilt inside the displayed context.

The local-only prototype fails the slow-role coverage construct: zero travel
in each one-second window does not imply a stationary solution for the whole
ten-second role. R12 retains that rejection before score fitting. Its 610-chart
reference ledgers and bound/sampling audits remain available. The standalone
formula catalog reads every prototype parameter from its explicit protocol.
An entire-role context factor must be separately tested before promoting this
descriptor to a new total model.

# Whole-role reference context

```sh
./analyzer a-refine role-context-audit --directory runs/NEW_ROLE_STUDY --parent runs/a-development-20261126-r12 --limit 50
./analyzer a-refine role-context-fit --directory runs/NEW_ROLE_STUDY --replicates 200
./analyzer a-refine role-context-report --directory runs/NEW_ROLE_STUDY
```

Feature version 14 adds entire visible-role context to the exact R12 local
descriptor. The average reference travel bound is allocated over role support,
not asserted as necessary instantaneous speed. The primary takes its maximum
with local geometry. Whole-role and local windows both obey displayed clip
context. Actual hand Arc values/nulls remain unchanged. Formula parameters and
variant equations come from the explicit candidate.

R13 fixes slow-role reference coverage but its current staged predictor is
rejected: matched centre MAE 0.194348, primary 0.183235, preceding r11 0.178960.
Moving trajectory into a separate stage also changes architecture, so the
matched control and preceding candidate are both necessary diagnostics. All
omissions, conditional refits and 200 family resamples retain the same inputs.

The A-only TeX formatter corrects mixed command escaping and now has semantic
log-operator/fraction checks in addition to render syntax. This corrects display,
not prediction or B. Native B formula generation is outside this A correction.

# Joint combination after meaning checks

```sh
./analyzer a-refine joint-prepare --directory runs/NEW_JOINT_STUDY --parent runs/a-development-20261126-r13
./analyzer a-refine joint-fit --directory runs/NEW_JOINT_STUDY --replicates 200
./analyzer a-refine joint-report --directory runs/NEW_JOINT_STUDY
```

This comparison changes only the combination architecture within each fixed
feature set. Existing squared loss, spline basis, regularization, auxiliary
target, endpoints and training-only normalization remain. Effective centre and
corrected-reference vectors are saved independently of the live database.
Global fits have an independently checked convex KKT certificate; every omission
and family bootstrap refits the entire model. Coefficient uncertainty is not
recast as proof of physical demand validity.

R14 joint reference improves its staged reference control (MAE 0.183235 to
0.180235, macro 0.272577 to 0.260199, worst grade 0.362391 to 0.311287 and
official low 0.347698 to 0.324960). Its paired reused-validation interval still
crosses zero. R11 remains better in overall community MAE and macro. The matched
report explicitly uses staged-reference, rather than the different centre
features, as the architecture comparator. Neither model is activated.

