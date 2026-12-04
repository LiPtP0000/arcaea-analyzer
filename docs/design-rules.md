# Design rules

Generated from the executable rule definitions. Do not edit this table manually.

| ID | Group | Level | Rule | Detection |
|---|---|---|---|---|
| E001 | execution | hard | Complete replayed coverage | Recompute every source hit from the actual contact paths and presence intervals, ignoring claimed hit lists. |
| E002 | execution | hard | Real finger ownership | Require unique contact identities and known physical finger names for every input episode. |
| E003 | execution | hard | Continuous physical path | Paths cover their episode, remain ordered and have no displaced zero-time segment or transfer. |
| E004 | execution | hard | Physical capacity after reduction | Count actual simultaneous contacts after certified sharing; search six source obligations without dropping any input. |
| E005 | execution | hard | Exclusive finger timeline | Each physical finger has one non-overlapping sequence of contact episodes; merged entries cannot rewind across already finalized episodes. |
| E006 | execution | hard | Actual global color ownership and cooldown | Replay actual spatial contact, unique color ownership, proximity release, group completion and touch-up cooldown; declared source ownership cannot replace the common timeline. |
| E007 | execution | hard | Arc hand assignment while native dye is colored | Outside native proximity color release, blue Arc color 0 belongs to the left hand and red color 1 to the right hand. Check every actual colored acquisition and every consumed Arc judgment using its nativeColorReleased bit from the actual replay. During native dye release any finger may consume the Arc; after separation fixed-hand enforcement resumes immediately. Explicit single-hand-dual-arc invocations still require matching witnessed Source/finger/time events. Supplied reports and inferred certificates never authorize release or exemptions. |
| J001 | judgment | hard | Source judgment conservation | Reconstruct all scoring ticks and required physical inputs independently of hand ownership. |
| J002 | judgment | hard | Timing-density boundary | Use onset absolute BPM; halve at 256; multiply by positive timing density. |
| J003 | judgment | hard | Long-note count and tick times | Use beat-count branches, quarter-beat first ticks and connection adjustments from the single judgment module. |
| J004 | judgment | hard | Judgment connection graph | Same Arc type; strict horizontal difference below 0.1, exact vertical match and strict time difference below 10ms; color does not define this graph. |
| J005 | judgment | hard | Contact availability | Intersect judgment deadlines with geometric availability under the signed scroll timeline; retain valid post-tail windows. |
| J006 | judgment | hard | Big-Pure execution target | Actual discrete consumption must fall within the selected +/-25ms target; do not discard other game windows from input selection. |
| J007 | judgment | hard | Input consumption and priority | Replay each down once; prioritize earlier discrete objects, sky over simultaneous ground, and untouched Hold over sky. An actual down inside a present Hold activates it; only activated Holds permit dragged continuation or handoff. Single-tick Holds retain long-note windows. |
| J008 | judgment | unsupported | Unresolved special timing semantics | Preserve zero/negative density and zero-BPM distinctions; report source conflicts instead of substituting positive defaults. |
| J009 | judgment | unsupported | Unsupported source objects | List unmodeled playable objects explicitly; retain the chart in the run denominator. |
| J010 | judgment | hard | Global dye and input timeline | Replay global dye chronologically. Record every actual acquisition ambiguity, deduplicating contact/color pairs only within one replay tick; later gray releases and reacquisitions remain separate evidence. Preserve unknown priority/version parameters. |
| T001 | techniques | hard | Declared discrete technique | Do not reduce a simultaneous discrete packet to an unregistered millisecond one-finger roll. |
| T002 | techniques | risk | Absolute execution margin | Recompute continuous hit witnesses under perturbation; check discrete down timing directly. Ordinary difficult actions retain their precision risk. |
| T003 | techniques | hard | Stable simplification | Require stable concurrent shared/simplified control at each actual hit. Earlier shared prefixes do not turn later ordinary single-source suffixes into shortcuts. Broad-window partial sharing that relies on insufficient margin is unregistered. Ordinary following and intrinsically short windows retain their precision risk. |
| T004 | techniques | cost | Execution effort | Report repeat, movement, extra-control and continuous-travel costs independently of legality. |
| T005 | techniques | policy | Additional-finger admission | Prefer a complete two-index witness. An extra episode requires applicable registered-family evidence or an explicit local optional-technique invocation. An invoked Arc continuation cannot authorize its opening discrete down; that input needs independent evidence. Failed search alone is unresolved. |
| T006 | techniques | acceptance | Traceable technique explanation | Explain actual sources, hands, contacts, paths, timing and constraints. A complete native-reverified alternating counterexample may resolve exactly one three-event repetition; retain all remaining force and reference uncertainty. |


## Multi-finger policy tracks

Track 0 (`necessary`) retains the mathematically strict Source lower bounds.

Track 1 (`ergonomic-concurrent-occupancy`) combines sustained overlap (the existing `ergonomic-sustained-overlap` certificate remains compatible), continuous plus simultaneous discrete occupancy, and same-color carrier closure. Differently colored active Arcs count independently even when their hitboxes overlap: one contact cannot own both colors. Hold/Arc and same-color pairs require whole-interval spatial separation. Discrete packets use the configured Pure window; at least two independent continuous objects and their active judgment obligations must span that complete window. Certificates record both sets of sources and permit `min(3, N_cont + N_disc - 2)` concurrent auxiliary fingers. Expired tails do not count.

An already authorized auxiliary Arc carrier may follow connected same-color Source successors on the same physical episode while replay demonstrates uninterrupted ownership. This does not certify a fresh auxiliary episode or an unrelated discrete down. Full hit/input preservation, margin checks, concurrent quotas and replay remain required. Track 1 retains `basis=ergonomic`, without asserting two-finger impossibility.

Track 2 (`ergonomic-temporal-contention`) retains E2 `ergonomic-chord-alternation` and E3 `ergonomic-fast-roll`, including cost comparisons, the redline veto and phase validation.

### Round 38 ergonomic occupancy and repair

Track 1 builds discrete packets within 25 ms of their first down. A continuous
candidate is a non-auxiliary Arc or Hold with a real judgment, nominal start at
most first-down + 2 ms and nominal end at least first-down + 25 ms. The 2 ms
allowance describes integer-ms onsets and chain seams; judgment windows and
judgment epsilon are unchanged. Arc candidates merge by color; Holds remain
independent when `ergonomic_separate` confirms separation. With C controls and D
downs, `(C >= 1 && D >= 2 && C + D > 2) || (C >= 2 && D >= 1)` grants an ergonomic
occupancy budget `min(3, C + D - 2)`. All packet downs are registered, including
index downs later migrated to an auxiliary episode. This is a preference budget,
not a Track 0 necessary minimum-finger proof. Nominal controls are recorded
separately from strict first/last judgment witnesses. Actual consumption,
concurrent auxiliary quota, color ownership and same-episode successor closure
remain admission requirements.

Stage 2 adds `AdaptiveExclusiveWindowTransaction`, after the established Stage 1
repair search. It tries local paired color corridors with several offset scales
and window paddings; complete replay must retain judgment hits and physical
inputs, add no T002, and preserve scope. Entry/exit shifts are independently
replayed. `CertifiedOwnerContinuation` proposes extending the actual same-color
owner while migrating conflicting downs, and `BifurcatedSkyHeadEntry` tries a
short offset entry prefix for a real sky down. Candidates are admitted only after
full-ledger replay, including predecessor margins. These are bounded searches;
their existence is not evidence that every unresolved chart is solved. Verified
Round 38 outcomes and remaining failures are recorded in `runs/goal-b-react38`.
