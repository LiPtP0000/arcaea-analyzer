# Independent A study

This study measures and fits difficulty without waiting for execution solver B to pass the entire library. The production selector, server, game judgment rules, execution search and execution costs are outside its write path. Candidate inference uses the English `a-study` CLI; this research model is not a production predictor implementation.

## Frozen inputs and provenance

`contract.json` lists every chart, exact captured B artifact ID, AFF copy, Source copy, quality tier, original alternative B artifact, label mapping and connected-family split. `inputs/` contains actual compressed artifacts, not just mutable shared-cache references. The shared artifact SQLite index and review database are opened read-only. `protected-before.json` and `protected-after.json` compare selected model contents, service PID/start time and review-table row counts by ordinary value equality; no hashes or release-integrity gates are used. Content hashes serve only duplicate-family IDs and deterministic split assignment.

B selection precedes label loading. Priority is explained replay, complete unambiguous replay with admitted fingers, otherwise minimum error plus ambiguity count, then coverage, then B's already declared physical cost. Ties use fixed source order. No official/community constants, human hand labels, A residuals or video-reference matches enter that selector. The original baseline is the predeclared alternative; it is never chosen to improve sensitivity results.

A zero-error plan is only `replay-only` unless its full explanation says `trace-complete`. `unreliable` plans retain all their AFF inputs and Source certificates; hand-dependent numerical features stay null. One explicit exception is certified-episode multi intensity: it is observable when every known Source-certified episode already has all certified down-source hits, admitted necessary extra fingers, and no saved error, ambiguity or risk within two seconds. Other hand demands remain null. Partial clean episodes are diagnostic only, with unknown time excluded from their denominator. `explained` is the strict subset. These tiers are not difficulty features. Quality weights enter the training loss only. Missing features are marginalised with observed training-only medians. If a hand-axis median is zero, its observed empirical mean supplies a nonzero expectation; axes without observed variation are disabled, rather than imputing unknown hands as observed zero. There is no missing indicator; their resulting contributions are explicitly labelled population expectations rather than observations. Columns with no training observations are disabled and recorded. No label supplies an input feature.

The two B snapshots share judgment/2 and execution/2. No new solve, repair, replay modification or reprice is performed. A Source certificate is a proven lower bound; absence of a certificate is not a proof of two-finger feasibility. B issues are tracked separately in the run's `b-issues.md`.

## Measurement definitions

The detailed definitions, units, real zeros, local rules, aggregation and boundaries are executable documentation in `config/formulas.json:independentA`. `independentAFormulas` in `formula-catalog.mjs` reads the explicit candidate's parameters, medians and scales; it does not hardcode a released model. This document describes the experimental Python extractor, not the active C++ predictor.

There are nine demand families and twelve measured columns. Density comprises source-onset rate and continuous object occupation. Arc trajectory describes the authored AFF centre path; actual Arc control is a separate hand-dependent measurement. The centre path is not a lower bound on required physical motion because the judgment region has tolerance. Source-onset rate also differs from actual down rate, and summed object exposure is not physical finger occupation. These proxies remain explicit formula-validity limitations. Necessary multi certificates are independent of hand-path reliability; additional multi intensity needs a usable assignment. The remaining columns are burst, aim, rhythm, reading, coordination and endurance interaction.

The original frozen feature version 6 uses a declared 250 ms measurement grid. Time aggregation takes an upper 20% duration mean with at least four seconds of evidence. A brief event has proportionate support, not a standalone maximum. Aim instead aggregates movement opportunities, with a minimum of eight moves, to avoid becoming a note-count proxy. Repetition preserves supported demand intensity while endurance can rise. Evidence stores local values, original AFF time, Source object IDs and contact IDs. Entry/exit time differences, target widths and paths can be traced through the frozen execution artifact.

Effective feature version 7 can explicitly override burst with supported fresh-press cadence, aggregated by action opportunities with a minimum support budget. It separates actual required tap/sky downs from continuous control starts and same-hand simultaneous packet size. Its four-step reconstruction, frozen non-burst combination, developer disagreements and rejected prediction result are documented in the development continuation protocol. The override and all parameters are stored in each candidate; original inputs remain unchanged. It is not silently applied to version 6 models or selected by whichever formula gives lower difficulty error.

Endurance compares full preceding history against an exact integration starting from zero three seconds before each endpoint, under identical recent forcing. Loading and recovery time constants differ. The nonnegative difference multiplies the local physical challenge before time aggregation. Cognitive reading/rhythm terms do not drive this interaction. This is a measured local interaction, not a fixed chart-duration bonus.

Reading reuses the existing AFF-only scroll and projected-visibility engine. It measures lost final clear lead, slow presentation and bounded remaining-time prediction error during the final 500 ms, averaged over note opportunities. Earlier overlap is not added a second time when sufficient final clear lead remains. The discarded overlap/event-count proxy and its failed developer comparisons remain in the round archives. It does not use physical motion difficulty. It is a finite presentation proxy, not an official visual renderer: camera, scenecontrol and unusual group semantics are flagged and stratified. Its failure to model a visual mechanism remains a formula-validity limitation even if adding it reduces MAE. Coordination models crossed geometry and relative joint movement/changes; it does not cover every timing dependency. Design widths, burst threshold and recovery constants are declared assumptions, not established human capacity constants.

## Development annotations and scale

Existing pair labels and prototype-suitability answers are copied with task payloads. A suitability rating is an acceptance filter, never a severity number. Accepted *training-song* high prototypes define one raw reference unit; medium prototypes define half a unit. Only positive observable anchors enter the median reference. Other axes use observed positive training p90, so rare nonzero multi demand does not acquire a near-zero scale merely because it is rare. Rejected anchors, unavailable hand features, zero-valued accepted anchors and disagreements remain in `calibration-audit.json`.

Every pair used in checking or adjusting these formulas is development evidence. It is not an independent validation set. Full historical context is retained when reading a normal endurance clip; explicitly cold comparisons need their own declared start. Historical formulas and manual tasks already saw the corpus. The new split is prospective for this run, not a pristine external holdout.

## Learning and evaluation

The primary response is community subjective constant. Where community data are absent, the original official label enters a downweighted auxiliary loss. Official constant never enters the design matrix. The 177 community rows cover only approximately difficulty 10–12; missing lower-level community labels remain missing. Official diagnostics at the lower end do not establish community accuracy there.

Groups connect song IDs, equal normalised catalog titles, explicit remix/version title families, and statement-equivalent AFFs under time translation or mirroring. A relation audit joined two additional title families whose rows were already all in training, without moving any row between the frozen partitions. Frozen connected components receive 70/15/15 train/validation/heldout assignment. Remixes with different names and non-equivalent arrangements may remain separate when no supplied relation identifies them; this limitation is reported, not silently treated as proven independence.

Preprocessing, observed medians, non-anchor scales and constrained fitting use training groups only. Compared combiners are nonnegative additive log units, two-segment monotone additive functions, a small dominant-demand interaction, and mean versus supported-tail time aggregation. Regularisation and official-auxiliary weight vary one at a time. Models cannot read chart names, quality/error counts, official constants as features, or patch individual chart estimates.

First fit each new demand on the same density backbone; then compare full combinations. Omissions retrain the chosen family, scales and coefficients on identical partitions and settings. Conditional hand models are separately trained on the replay subset, with their full population composition reported. The strict explained subset can be too small to support fitting; that failure is an explicit result.

Rhythm uses an AFF musical-tempo reference that filters purely visual BPM changes, with supported contexts up to order eight and explicit non-dyadic timing demand. The former first-order proxy is retained as a matched refit control.

`develop` selects by validation community MAE and locks the candidate and experiment conditions. `finalize` opens the final holdout once, evaluates the locked candidate and locked baselines, refits declared omissions and runs training-family bootstrap. Final scores are not a tuning feedback loop. It also substitutes the predeclared B baseline with the same A model and records changed estimates and stratified errors. All metrics include sample counts, signed bias, per-band MAE, macro/worst-band errors, endpoints, community-minus-official direction/ranking, techniques, sparse multi, reading, specialist and B-quality subsets. Empty subsets have n=0 and null errors.

## CLI

```sh
./analyzer a-study freeze --directory runs/NEW_A_RUN
./analyzer a-study extract --directory runs/NEW_A_RUN
./analyzer a-study develop --directory runs/NEW_A_RUN
./analyzer a-study finalize --directory runs/NEW_A_RUN --replicates 200
./analyzer a-study explain --directory runs/NEW_A_RUN --chart-id CHART_ID
./analyzer a-study status --directory runs/NEW_A_RUN
```

Extraction resumes only pending rows of the new study. It never resumes old B budgets or background experiments. Before starting a long command, follow the WSL runtime guard and use one CPU job with a recorded process group, bounded runtime/log sizes and input/output budgets. Repeated `finalize` and development after opening heldout are rejected. A failed finalization before writing its report must be investigated; do not treat repeated inspection of heldout outcomes as a new independent test.

Software tests, construct checks/development annotation agreement, and prediction accuracy have separate acceptance results. None authorises deployment, and `models/active.json` is never updated here.

## Continuing after the once-opened final audit

Use the [development-only continuation protocol](independent-a-development.md) for local replay support, endpoint constraints and unselected formula studies. It retains the original train/validation partitions and has no final-heldout evaluation action.

Effective feature version 8 reconstructs endurance from fixed-path activity and
separate hand histories, with explicit unknown-history bounds. It also corrects
the history start for existing focus-labelled developer clips. This candidate
does not automatically inherit prediction acceptance from the original model;
zero fitted endurance weight is reported as absence of predictive support.
The original Source-exposure driver remains in the frozen version 6 baseline.

Effective feature version 9 separately tests frozen Source rectangular target
geometry, preferred target references and disjoint Aim/Arc phases. Its explicit
candidate supplies all geometric and aggregation parameters to the formula
catalog. Numerical optimization, developer formula validity and validation
prediction performance remain separate acceptance decisions. See the continuation
protocol and each run's report; no final holdout is reopened.

Effective feature version 10 reconstructs coordination with separately audited
geometry, full-rest state reset, removal of independent relative motion,
simultaneous hand-pose observation and Source-backed press phase structure.
The phase index has explicit incomplete semantics; both full-library and
trustworthy-hand-only retrained comparisons remain in the study report.

Effective feature version 11 adds demand-specific local multi support under
the frozen Source registered-family premises. It does not require globally
accepted B input to observe a complete local component, and does not treat
other missing hand demands as zero. Task-scoped proxies, no positive observed
multi validation chart and zero central multi coefficients remain explicit.

Effective feature version 12 adds a separate AFF registered-family geometric
bound while preserving missing actual multi. Fixed-base residual combination
can preserve every zero-geometry base prediction; its central tied geometric
coefficient is zero and no predictive benefit is claimed. R9-R10 retain these
negative results and the single positive validation-chart coverage limitation.

Effective feature version 13 clears stale coordination transitions when joint
hand availability breaks, and before a developer clip's visible context. It
retains the rate-free press phase and existing uncertainty. Conditional and
whole-corpus improvements are reported against matched refits, with the failed
worst-grade criterion and incomplete human coordination validity kept separate.

The completed independent experimental delivery is indexed at
[runs/a-delivery-20261126/README.md](../runs/a-delivery-20261126/README.md).
It retains both the corrected-reference joint candidate and the stronger
overall/macro r11 alternative, a standard-library English prediction CLI,
full frozen point vectors and timelines, formula definitions, complete errors,
true refitted omissions, grouped stability, B sensitivity and continuation
checkpoint. The experimental delivery does not claim new independent final
validation or complete human demand validity, and activates/deploys neither model.
