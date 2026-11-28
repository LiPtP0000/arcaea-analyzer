# Automated execution and downstream training

## Independent A difficulty research

An isolated A study can proceed before whole-library B acceptance. It freezes
actual AFF/Source/B copies, selects B using execution quality alone, retains
unreliable hand demands as missing, and trains against community labels with
official auxiliary diagnostics. It writes research candidates only.

```sh
./analyzer a-study freeze --directory runs/NEW_A_RUN
./analyzer a-study extract --directory runs/NEW_A_RUN
./analyzer a-study develop --directory runs/NEW_A_RUN
./analyzer a-study finalize --directory runs/NEW_A_RUN --replicates 200
./analyzer a-study report --directory runs/NEW_A_RUN
```

Read [the input contract and formula protocol](independent-a.md) before opening
the final holdout. Formula validity, endpoint accuracy and software checks have
separate acceptance results. The completed first evaluation is recorded in
`runs/a-independent-20261126-r1/`; its holdout is already consumed and must not be
used for subsequent tuning. The accepted-execution converter entrypoints below
retain their existing whole-B acceptance requirement.

## This implementation

Execution is a rules-based automatic teacher with **zero learned parameters**. The English CLI generates, replays and records plans without human annotations. Its costs are declared in `rules/execution.json`; source judgment constants and stable-technique requirements have their own decks.

A plan is accepted only when all physical inputs and continuous ticks replay, finger timelines are consistent, input consumption matches the intended source, contact capacity holds, and used simplifications retain the required margin. Ordinary low absolute margin is reported as a risk; a shortcut that depends on it is rejected. Unsupported timing/source semantics remain explicit rows.

The current 728-chart manifest contains identities and AFF paths only. Identities label reports and cache rows; they do not change solver decisions. The five-contact regression charts use the same generic rules as every other chart.

```sh
./analyzer run --manifest data/corpus.json --output runs/corpus
./analyzer run --resume runs/corpus
```

No fitting, annotation reading, model selection or publication occurs in these commands.

## Later execution-policy training

Once the source/replay regression set and corpus diagnostics are satisfactory, automatic plans can supervise a proposal policy. Split by song family before generating policy examples. Preserve the same J/E/T checker as the independent acceptance layer. A policy proposes finger assignments, entry/release and technique candidates; a bounded local search repairs proposals, and replay decides acceptance. Labels are solver decisions and fixed physical costs, rather than official difficulty or human hand labels.

Compare teacher-only, policy-only with replay, and policy plus local search using coverage, hard-rule violations, stability margins, contact peak, per-hand tail pressure, total work, runtime and unresolved rate. Keep the same source obligations and search budget. This policy-training loop is deliberately deferred; no trained execution policy is presented by this repair.

## Difficulty calibration

Before refitting A, `execution sensitivity` can measure how much its predictions
depend on B's selected execution:

```sh
./analyzer execution sensitivity --run FROZEN_B_RUN --contract DEVELOPMENT_CONTRACT --model FIXED_A_MODEL --output NEW_AUDIT_DIRECTORY
```

The command uses only the frozen 510/100 development partition. It retains the
incumbent and bounded role, interior-position and departure-time alternatives;
each distinct plan receives a fresh replay under the original rules and public
costs. A stays fixed. `report.json` contains raw demand changes, reconciled
contribution changes, failed attempts and prediction ranges; `candidates.csv`
provides a flat comparison. Ranges cover retained candidates and are not
statistical confidence intervals. Resume with the same arguments. Optional
`--references` reads frozen development logical-hand observations for reporting
only. A scores, constants and reference answers never select B. The recommended
alternative must improve at least one measured burden without worsening the
others or adding a precision-risk judgment. These program measurements do not
establish human effort or a globally optimal hand sequence. The command does
not activate a model or replace the frozen B run.

After accepted execution plans are frozen for an experiment, recalibrate distinct mechanism units and the score converter separately. Explicit CLI entrypoints are:

```sh
./analyzer model fit --run runs/corpus --labels /path/labels.json --calibration /path/calibration.json --output runs/candidate/model.json
./analyzer model evaluate --run runs/corpus --model runs/candidate/model.json --output runs/candidate/predictions.json
```

Calibration and model bundles must explicitly declare matching judgment/execution semantics. Fitting writes a candidate and does not modify `models/active.json`. The fit report is in-sample unless an explicit song-held-out protocol is run; execution-rule acceptance and difficulty accuracy are separate checks. This round leaves the deployed difficulty converter and review database unchanged.
