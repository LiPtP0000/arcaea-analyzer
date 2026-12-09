# Executable techniques and independent dual-nominal acceptance


## Current final acceptance: original and mirror without perturbation

The native authority is `eda-signoff/2`, protocol `dual-nominal-native/1`.
Exactly two mandatory scenarios independently replay the actual physical
contacts: the original AFF and its reflected AFF/trajectory. Both must have
complete native judgment coverage, every real discrete input (including
zero-score inputs), all Hold activations, legal dye/cooldown and E007
responsibility, valid finger/Tool authorization, consistent contact clocks and
paths, and clear existing motion yellow-line checks. Producer pass flags,
claimed hits and claimed Source ownership cannot certify a plan.

`scenarios` contains the two detailed results; `views.original` and
`views.mirror` point to them. `softwareAccepted` is their joint native decision.
Fixed time/space offsets, the TA disk floor of 0.995 and phase margin probes
are not final acceptance conditions, including through intermediate fields.
E007 checks the hand that actually consumes each colored Arc judgment.
Native release still allows either hand. An acquisition without a colored
judgment stays in the dye ledger, where it can cause an E006 block, a missed
judgment, or an acquisition ambiguity. These timeline checks still decide
whether the acquisition disrupts execution.

A certified four-down chord with two ground taps and two sky downs may
identify an exact same-onset pair between each ground tap and its matching
Arc. Replay can authorize the carry when the matching thumb consumes the
ground tap and continues the paired Arc on the same contact, and both indices
consume the two sky downs. The carry ends within its paired Arc. It adds no
down or quota and cannot authorize extra simultaneous contacts after the
existing chord window closes.

The chord-alternation ergonomic check also covers a run of at least four
alternating pairs at the outer lanes when one or two isolated taps separate
successive pairs. It compares the two-index and same-hand costs at the
paired inputs. Thumb eligibility applies to the paired ground downs named
in the evidence. The route search includes the intervening taps and uses
dual-view replay to verify every original input and the resulting hand poses.

`includeRobustnessDiagnostics: true` in native solve settings or the native
signoff request enables the former multicorner checks under
`robustnessDiagnostics`. Their original parameters are retained for comparison;
`requiredForAcceptance` is false, and failed or incomplete diagnostics do not
change the two nominal decisions. `diagnosticRobustness: true` in a native
`check` request explicitly requests the older margin diagnostics. Their
parameters, justification and applicability remain a separate discussion.

Historical reports below and in existing `runs/` retain their original
acceptance policy and failure evidence. A higher pass rate under the new
protocol cannot all be credited to solver improvements. The fixed acceptance
set has 88 AFFs; failures, timeouts and incomplete samples remain in its
denominator. Performance records generation, Legality ECO, Motion ECO and Signoff separately.


### Physical ownership, unused auxiliaries and continuous entry poses

Continuous judgment consumers follow physical replay order; a contact's declared
`sources` cannot move a judgment to another finger. Finger admission reconstructs
Source and real-down identities from the fresh native ledger, including zero-score
inputs. Declared `sources` and `pressSource` remain planning diagnostics and cannot
supply authorization evidence. This agrees with the label-stripped independent
Signoff; native timing, geometry, E007 and finger grants are unchanged.

Legality ECO checks for unused auxiliary episodes on entry and after a committed
repair. It may remove an episode when its actual admission duties, incidental
continuous judgments, Hold activations and color acquisitions are all empty.
Each removal receives fresh physical replay and must
preserve all old judgments/real inputs and avoid new rule, dye or motion defects.
Explicit partial-write refinement does not perform this global cleanup.

Legality ECO preserves every actual judgment, real input (including zero-score
inputs), and Hold activation during scope correction. If independent replay
still finds an unsupported episode, Signoff rejects the layout and reports
the episode's actual scope.

A stationary continuous Hold has a searchable entry pose within its native box
and an activation clock within native support. ECO jointly offers these choices
against the preceding airborne transfer. Real input consumption, full Hold support,
finger authorization and motion remain native replay/commit conditions; no game
window or additional-finger permission is widened.


### ECO release-only edits of existing auxiliary contacts

When an existing auxiliary episode has no full-contact physical write grant,
ECO can expose `release-only` instead of allowing arbitrary movement. This
permission only removes a suffix: the contact ID, actual down, finger, metadata
and the complete surviving piecewise linear path remain exactly unchanged.
It cannot add an episode, extend occupancy, move a point or change a Tool/source
binding. An explicitly `remove-only` domain remains remove-only.

The commit authority independently verifies that prefix identity and performs
fresh full native replay, all prior judgment/input preservation, finger/Tool
admission and the existing same-hand and motion checks. A producer's claim is
insufficient. This lets a completed Arc lift before the next real down without
turning an enlarged preparation window into extra-finger authorization.

An already granted `physical-edit` domain covering an entire auxiliary contact
uses strict scoped admission at commit: full native replay must be red-clean,
the freshly reconstructed finger policy must accept it, and geometry outside
existing certificate spans remains frozen. The legacy frozen-extra comparison
does not override that explicit write grant. `scopedPhysicalAuxiliaryEdit` in
the component result records which admission path was used.


### Hold detours inside a musical Macro

The Notes beam may temporarily release an existing base index, activate a Hold
with a real down, then return to the old continuous duties. A second Hold may
use the same index before its deferred return, or use the late side of its
unchanged native window. Completed Hold ticks permit an earlier up; no scoring
window or finger entitlement is expanded. Previously frozen Macro prefixes
remain immutable.

Admission replays actual contacts and preserves the old physical down and
judgment inventories, including incidental gray-Arc credits absent from the
generator's assigned tick list. Actual auxiliary scope and hand responsibility
remain mandatory. A speculative auxiliary carry may surrender only its tail,
retaining its existing real opening down; fresh replay must retain every hit
and input after that release. Motion yellow lines still require final Signoff.

Legality ECO can reopen a base-index contact with a real down in a missed
multi-tick Hold. The proposal uses the native regions of previously consumed
Arc judgments to find a nearby return pose. Its Hold visits use native tick
windows and allow travel around existing duties. The unchanged prefix and
continuation enter the same replay transaction.
For a shorter repair, ECO can first recover the real Hold down and its first
tick, then use later windows to recover ticks of the already activated Hold.
It can place the activation at either feasible edge between two observed
duties. The contact rejoins the original path at the next duty.
When a base index serves two adjacent active Holds, the visit scheduler can
place both sets of ticks inside their native windows while keeping actual
downs, dye events, and unrelated judgments at their observed anchors. Arc
visits can share a legal region with one of those Holds.

A local path-only write can move an already authorized auxiliary contact
inside an Arc box to make room for a recovered base down. The auxiliary
episode retains its identity, clocks, input and certificate witnesses.
Both chart views replay the new duty and recheck scope, motion, and same-hand
limits. When a new base contact only serves the recovered short input, the
existing contacts' coordination is also checked separately from the added
input's necessary overlap.

Missing judgments attributed to one missing physical down or Hold activation
share its ECO target. After a commit, the queue is rebuilt from actual replay
and the scan resumes after the previous target at the same search stage and
window scale. This gives later independent defects a turn within the existing
window allowance.

Native replay records the actual contact and clock of each Hold activation
in `timelineAudit.holdActivations`. A later scoring contact may be a
different finger. Legality ECO can move an unlicensed activation to an idle
base index while preserving the existing Hold and its judgments.

Consecutive missed ticks on an activated Hold form one coverage target. An
existing index can cover them between its observed duties and follow a
same-hand Arc wherever the native Arc and Hold boxes intersect. Other
consumed duties split the gap into separately reachable spans. Fresh replay
checks the full route and the previously activated Hold.
An index may also make an Arc visit between its own observed duties without
sharing a Hold box. The splice keeps those duties as clock and position
anchors and uses the missed judgment's native window.

When a missed Arc is in reach of its designated index but the dye ledger
shows that index carrying the opposite color, Legality ECO may end the old
contact before the unwanted acquisition or after the last consumed duty.
The index re-enters within the missed Arc's native window. At an Arc-group
boundary, the re-entry may continue into the next same-finger contact when
that contact has no consumed down or Hold activation. The continuous route
lets replay determine when the color releases and when protection is spent.
A wrong-hand judgment can move to the correct hand after the offending
contact releases. Both chart views must retain all judgments and inputs and
pass the same dye, finger-scope, and motion checks.
When a short base down causes an unwanted capture, it can move earlier
within its own native scoring window so the full dwell ends before the
capture. The replay checks both the real down and the new Arc owner.

At a simultaneous color-priority event, a moving index may enter the portion
of its own native Arc box outside the competing box. The candidate joins the
prior and following actual witnesses on the same contact. Both chart views
must clear the ambiguity without losing existing duties.

If a real ground down and the other index's sky down coincide at an Arc
head, Legality ECO can place the ground down earlier inside its native
window. The same index then reaches its Arc before the sky contact can
acquire it. The replay retains both actual input sources.

A certified four-down packet with paired ground taps and Arc heads also has
an index-carrier layout. The thumbs take stationary poses inside the ground
boxes and outside the Arc heads. The same-hand indices take their real sky
downs inside the corresponding Arc boxes and keep the color through the
continuous duty. The short thumb episodes and the base-index continuation
are checked together under the original certificate and native replay.

If an early up starts a cooldown and the following contact also carries a
discrete input, ECO can keep the original color owner through the later Arc
and move the discrete down to the other idle index at its original clock and
position. The join must be reachable before any retained judgment. The
combined edit commits only after fresh full replay.

Uncovered auxiliary episodes tied to the same activated Hold can form one
authorization target. A base index may take over its scored ticks in an idle
span or across successive actual gaps between the base indices' existing
downs. An auxiliary contact with an established discrete down retains that
down and its exact path up to the proposed release. Replay checks the actual
consumers and recomputes auxiliary scope for the whole transaction.

An unauthorized Arc tail can move to the base index while the certified
Hold down and its scored prefix remain on the auxiliary contact. If the
base index's preceding release blocked that Arc color, the same transaction
can keep the original owner down through the transferred tail. An
overlapping Hold-only contact can move to the other base index if it is idle.
Replay checks the original Hold activations, color ownership and scope.

Local motion ECO may interpolate a Corridor between actual native judgment
and down witnesses surrounding a yellow region. Witness clocks/positions and
exterior path knots stay fixed. All-source replay, scope checks and independent
component commit must still pass; authored curve claims do not certify it.

Motion ECO can reduce the travel in a straight approach to a stationary
Arc tail, or use part of an existing dwell to spread a short movement over
more time. The candidate keeps the consumed duties within their native
boxes and passes the unchanged motion ruler and fresh replay.
At a fast base-index departure, the available approach can span several
stationary path samples. The endpoint and subsequent route stay fixed.
When the departure starts at an actual discrete down, the down may instead
move earlier within that Source's native scoring window and available finger
time. Replay must retain every consumed input, activation and judgment.

For an airborne transition into a Hold, an actual activation can land
later when time is available before the first required score. The original
landing pose and following path stay fixed. An isolated preceding down
can move to the other base index if that index is available.

An isolated stationary down on a yellow airborne transition may move to the
other base index if it has an empty writable interval. Its clock, pose and
dwell stay fixed. The adjacent continuous episode retains its route, and
fresh replay checks all actual downs, Hold activations and scored judgments.

For a fast auxiliary transfer into an already activated Hold, motion ECO may
release the auxiliary contact at its existing overlap certificate boundary.
A base index can then cover the remaining Hold ticks inside their native
windows between its original judgment, down and dye anchors. The auxiliary
path before release is unchanged and no auxiliary interval is extended.

For two continuously crossing, level Arc chains, motion ECO can fit both
indices in a narrower horizontal band and prepare their vertical position
before the crossings. Near the native box boundary each finger enters only
when its own Arc is spatially distinct from the competing color. The pair
uses the original Arc geometry, native replay and the existing motion ruler.

A separate native-box Dwell/Corridor proposal may move an interior witness
within its unchanged native region. It retains real down positions, clocks,
and exterior knots, and includes actual dye-acquisition anchors with the old
exclusive side of competing unreleased colors. Bounded forward/backward motion
projection constructs candidates only; full native replay, actual scope and
the unchanged final motion meter still decide admission. TA margins do not
supply an acceptance condition or change any native hit box.

A stationary Hold entry may move later within its native presence and explicit
write cone, extending its own up when necessary for an incoming airborne
transfer. The generator's old short episode is not a Hold deadline. Following
finger occupancy stays fixed; full replay must retain every judgment, actual
input, Hold activation and finger grant before the candidate can commit.

Incidental gray-Arc credits can move to the opposite base index in one of its
actual free intervals. Existing occupancy is subtracted from explicit empty
base-finger write domains; an earlier occupied interval does not reserve all
later gaps. Only actually credited opposite-hand Arc duties are proposed, and
both the added route and original route are fitted together. These edited
planning credits are candidate inputs only; full native replay and independent
component commit reconstruct the actual consumers and retain all old duties.

After a complete common-horizon Native replay of a Notes-beam cohort, its
observed prefix defects rank ahead of motion and posture estimates. Descendant
proposals retain the last observed defect count as a risk heuristic, alongside
their hand history. Edited children are checked afresh; mutable defects do not
become impossibility certificates. At most two additional checkpoints per Macro
prioritize color re-entry after a gap containing opposite-color geometry, then
simultaneous opposite-color heads with overlapping native boxes, before
the next input group can evict the required carrier/Hold alternatives. Existing
global work limits and the Macro's final boundary replay remain mandatory.

Three or more simultaneous discrete downs, nearby continuous entries, and
Hold activations that compete with a running Arc are expanded as joint packets.
A packet visits complete branches depth first, scheduling distinct allocations
before extra phase variants and merging identical states. The existing probe
and checkpoint limits bound the search. The resulting cohort is ranked after
a common-horizon native replay.
An existing real down can continue into the next Arc without creating another
press, subject to actual per-episode finger scope and native judgment.

Acquisition ranking and Macro exit completeness also reconstruct actual finger
scope from the observed contact prefix and its native consumption ledger.
Incidental gray judgments count against the actual auxiliary episode's scope;
full score coverage cannot certify an unauthorized carrier. Prefix evaluation
does not certify unexecuted suffix geometry, and final Signoff still replays
the complete original and mirrored trajectories independently.

Expired active slots inherited from a Macro boundary retain their original
native up. Once that up lies in the immutable replayed prefix, retiring the
slot is bookkeeping and cannot reserve every future Source in its color
chain. An already constructed overlapping peer may take a successor chain;
the old episode need not reserve descendants after that handoff. These are
proposal conditions, with actual dye/cooldown, all old duties and existing
finger scope checked again at the Macro exit.

At a shared opposite-color head, a local Corridor may keep the existing down,
retain completed duties and the immutable prefix, then enter the separated
body using the real tick window. Its constructed path participates in beam
identity; identical path proposals are cached, rather than merging different
physical histories. Every candidate still needs fresh dye and actual scope
checks, including incidental gray credits.

For an extension of the same base-index episode, the coarse occupancy quota
estimate evaluates only the newly added tail. Reapplying one minimum quota to
the entire historical episode incorrectly mixes earlier three- and four-control
intervals. This changes proposal filtering only: actual full-prefix and final
whole-chart finger admission keep the original certificate and time limits.

Within a Notes beam, a decision packet can contain the original onsets within
one native replay quantum. A packet with two Arc controls and a Hold retains
at most twice the configured beam until its own alternatives are expanded,
then restores the original width. Lookahead keeps such a packet together.
Only search grouping changes: every contact and native judgment retains its
real clock, and no packet creates a finger permission or scoring window.

### Continuous Global PnR and Legality ECO

Global Placement & Routing advances a single frontier through the owned Notes
in clock order. At each Macro boundary, every retained alternative carries its
actual contact history and incremental replay checkpoint. A defective prefix
keeps its physical history and outstanding obligations. Reports identify
budget exhaustion or an empty frontier and indicate whether every Macro was
visited.

`PnrContext` builds the congestion index once per solve from opposite-color
Arc proximity, dye cooldown and re-entry, Hold duties, finger grants and
explicit tools. With the congestion switch enabled, low-risk packets use a
beam of four or six and skip the expensive joint proposals. Full search
resumes on high-risk packets. ECO uses the full policy. The search report
records packet counts and the underlying risk flags. Candidate checks query
the overlapping authored Arc spans and the Sources with explicit tool
bindings from the same context.
Tool witnesses index actual hit and dye-acquisition events by their bound
Source and clock. An invocation still requires both named controllers to be
physically down together within its declared interval.

### Arc lockings and Hold handoffs

An arc-locking candidate pairs a tap or ArcTap with a scoring Arc. The
discrete note is at or before the authored Arc head, within one
`bigPureMs` interval. At least one generated down placement must fall
inside both the discrete note's own region and the Arc's native region
at its head. Region overlap alone cannot create the relation. A qualifying
down gets priority over simultaneous continuous controls when opposite-color
heads at distinct positions can both use it. Coincident heads use the
usual Arc-first ordering and native dye replay.

To use the lock, the actual down point must pass the same head check and
its clock must fall within the interval leading up to the head. One finger
consumes the discrete input and carries the Arc in the same physical
episode without lifting. At a two-color fork each down can carry one head,
and either head can enter independently. Replay uses the actual contact age,
color ownership and hand.

Hold activation comes from the original down. For a two-index handoff, PnR
checks the native windows of the Hold's ticks against the other index's
stationary or moving Arc path. A candidate with competing head geometry or
an earlier opposite-color duty can transfer consecutive ticks onto that
path. The original index keeps its real down and earlier duties. A later
ground contact can cover the remaining ticks using the original Hold
activation. The search tries releases before the incoming Arc and uses
native replay to verify the transfer, retain earlier judgments and inputs,
and check for a concrete improvement in Arc coverage, wrong-hand hits or
dye ambiguity. A cut can also free an index for a specific upcoming duty
that overlaps the occupied interval. The same global dye and cooldown
timeline spans the handoff. When two ongoing Holds cross under simultaneous
Arcs, PnR can propose both Arc continuations together and exchange the Hold
ticks each path actually covers. The path through each existing down stays
in the replay.

The two base indices can exchange Hold coverage inside a partition that
already has independent extra-finger authorization. A thumb with grants
for both Hold duties can hand its first Hold to an existing same-hand
index Arc before activating its next Hold. This is the case considered
for the opening of vicious [ANTi] heroism. Every extra contact still
requires its existing AFF grant or explicit tool scope.

When simultaneous gray Arcs separate, the search can steer the two already
down indices into their respective Arc regions before dye returns. It
preserves the downs and retains the route only when native replay recovers
an Arc tick or reduces wrong-hand hits while keeping earlier judgments.

A closed Macro can contribute a template after its interior has been routed.
An identity template shifts contact clocks. A mirror template also reflects
horizontal coordinates and swaps hands. Both require a bijection of owned
Notes, clocks, native windows and Arc connectivity. The transformed contacts
replay at the receiving Macro's actual entry, including dwell, acquisition,
outstanding obligations and the incoming transfer. A rejected template leaves
the normal search to route the target Macro.

DRC defects provide clock windows and affected Sources for Legality ECO.
The local search reuses the PnR kernel. It closes the right edge over Arc
and Hold duties that start inside the window and fit within its span limit.
Its probe allowance is 262,144 for up to eight owned Notes, 524,288 for up to
24 and 1,048,576 for larger windows, subject to the remaining chart budget.
Directed repair candidates run before window search consumes the shared
replay allowance. The widest attempt can include entire
base-finger episodes and eligible auxiliary episodes crossing a window edge
if they were down at the defect and fit together within the configured span.
Frozen auxiliary episodes starting after the window stay in the suffix used
for full replay. The window prefilter advances native contacts from the
entry checkpoint and rejects candidates that lose a closed judgment, consumed
input or activated Hold. Up to three locally ranked exits per search get full
replay. Identical native layouts can reuse an oracle report within the same
ECO run. High-frequency lost Sources can expand the next bounded window, and
the same failed window and writable scope run once per unchanged layout.
E006 and E007 defects with the same observed acquisition or cooldown start
share a window that reaches back to that event. When a tail acquires the other
color and starts cooldown on release, a single edit can trim that tail and
route the correct index from its last observed duty into its next episode.
The commit replay checks the earlier gray hit, all consumed inputs and the
later color judgments together. E006 also follows an active
owner whose acquisition earned no wrong-hand judgment. An observed E007
capture and the E006 defects from its uninterrupted owner's subsequent
cooldown share one target, retaining the exact release clock for proposals.
A certified discrete down can move inside its native press box to avoid
the incidental capture. The original down and its authorization survive
and any Arc judgment from that capture must replay on the correct index.
A dye repair can split an opposite index that has an observed duty gap
covering the window. The suffix returns before its next credited duty.
Full native replay checks both pieces and the newly assigned downs together.
A failed splice can
extend from several beam exits within their shared window budget. The join
checks the active contacts, cooldown expiries, protection origins, live Hold
activations and the free fingers' transfers to their next downs. An incidental
acquisition can use a release and re-entry between observed duties or avoid
the blocking color within a long contact's local write window. When the
required index is already in the box, ECO can route the wrong-hand
contact outside it. An adjacent color-released judgment must still
replay. If the required index is holding the other color, ECO can trace
back to that uninterrupted acquisition and try the handoff there. These
proposals also apply to a combined E006/E007 window. If a contact reacquired
its color between its final observed duty
and the up that started a blocking cooldown, ECO can instead replay an up
after that duty and before the reacquisition. An up can also wait until
the next native color-group release or protection, if the same finger has
time before its next down. If this exposes a later wrong-hand acquisition,
ECO can repair that acquisition in the same transaction. A cooldown caused by a lift can use one
continuous episode when the next
episode has no required down. Both edits retain the existing trajectory
outside the gap. Dye repairs also pass a fresh replay of the reflected
layout before commit. Scope failures enter the same queue from actual
auxiliary episodes. An unauthorized short down can move to a base finger
between its observed duties while preserving the physical input and judgments.
The proposal beam checks discrete-only auxiliary episodes against the
registered quota at each occupied clock and uses thumb-only ergonomic
evidence only for thumbs. A paired ground-down Arc can offer an up within
its certified Arc so a base index can take later duties. For an unresolved
long auxiliary episode, ECO can shorten the unchanged contact prefix and
route the uncovered tail on its same-hand index. For a single witnessed
color-released judgment with no discrete down, either index can offer the
nearest point inside the native Arc box before removing the unsupported
contact. An offloaded down needs its own applicable certificate and an
actual replayed consumption.
A missing discrete input can use a gap between actual duties. The proposal
uses the native input window and preserves the original episode's judged
prefix and any required re-entry. If the re-entry point is inside the
input box, the real down can continue directly on the retained Arc path.
For a single-judgment Hold, ECO can
release a base finger on a retained trajectory knot after the last observed
duty, then place a separate down in the Hold box between existing
contacts. The shortened contact and new down are checked together against
the original input, judgment, motion and finger-policy ledgers.
Independent causes receive local
attempts before the search widens their windows. Each changed auxiliary
episode needs its own Source or tool grant. A scoped step can commit while
unresolved episodes outside that step retain their existing witnesses.
Contact changes are atomic. Each commit
replays the whole chart with the retained suffix present, preserves the
previous judgment, real input and Hold activation ledgers, admits no new red
defect, and requires progress on the target. Motion ECO starts once this
legality gate clears. For airborne transfer defects it can test an earlier up
after the last native duty. The projected distance between that up and the next
down supplies a speed lower bound. A topology proposal that needs to change a
read-only episode is skipped before replay. The retained touch trajectory and
all judgment and input duties are verified on the complete route. A fast
in-contact ingress can move its down within the native judgment window and
box. When an airborne transfer ends at an observed Hold activation, a
candidate down point can balance the incoming and outgoing distances
inside the Hold box while keeping its clock. A sharp reversal can use
points within the native box at the affected
clocks. Both edits must preserve all input and judgment duties on replay.

The corpus runner calls the native `solve` flow once per AFF. The native command
measures `generation` from before parsing through the initial full-chart route,
then records `legalityRepair`, `motionOptimization` and `finalSignoff` on the same steady
clock. The summary keeps unfinished and failed charts in the original
denominator. Each worker and its native subprocess inherit the worker's fixed
CPU assignment and thread limits.

With `preservePassingRoutes`, the mapped-release search stops on dual nominal
acceptance. A failed run also tries source-end Arc dwell. If both fail, the better live layout gets a directed repair pass. A further
search prioritizes motion inside multifinger regions and sends continuous
quota proposals through native prefix Scope checks. A phrase with new missed
duties or defects can retry from its actual entry, changing release placement,
continuous preclipping and acquisition priority. Each profile receives its
own bounded work allowance. Among complete plans the driver prefers acceptance,
then red clearance, fewer rule violations plus ambiguities and missing ticks,
supported finger scope, and fewer yellow regions. Ties retain the incumbent.
If the first local portfolio is still unresolved, its other Arc release policy
can run with the same physical admission checks. An improved portfolio seed
gets a bounded directed repair before further search. The attempt records
include each profile's work and stage timings.

Ordinary same-hand geometry allows a lower-ranked digit up to 0.05
floor-to-sky distances above a higher-ranked digit. The order is thumb,
index, middle, ring. The limit applies at the path knots and boundaries of
each overlap. A simultaneous pair of moving Arcs that exchange vertical
order can use the 0.50 allowance for its thumb and index during the overlap.
Beam scoring charges positive inversion even inside that allowance.
Every thumb contact starts below game-plane `y=0.50`. It can rise during
the same contact when independent replay credits it with an Arc duty.

A necessary certificate must register five distinct fingers to grant a
ring, or prove a four-down packet whose input boxes all exclude the other
hand's auxiliaries. The latter grants a ring on the crowded hand only.
Scope checks the actual duties and their certificate windows. A middle or
ring performing an isolated down needs its index engaged, or a transfer
to the down box that exceeds the motion-review speed from a neighboring
index contact. Auxiliary trajectories stay at `x <= 0.75` for the left
hand and `x >= 0.25` for the right hand. Explicitly bound tool spans and
the concurrent moving Arc pair described above can authorize far reach.

A red-clear layout with residual motion defects first receives a bounded
directed pass for local duty transfer, timing and path changes. Deep
trajectory refinement and macro window search are available after that pass.
A resumed layout with up to three residual judge or replay defects gets a
small legality window allowance before broader portfolio search. Each
repair still uses the complete original and mirrored timelines for signoff.
The plan records directed, deep and macro timings separately.
`routePreservation.totalStageSeconds` and `routePreservation.totalWork` sum
all attempted profiles. The top-level `stageSeconds` and `workBudget` describe
the selected profile.

During the local portfolio search, Legality ECO bounds replay spending per target and
expansion. A reduction below the best remaining defect count replenishes
part of the stage allowance, up to one additional stage or 1024 replays,
whichever is smaller. A quota violation records its earliest observed clock
so ECO can try a prefix release or an index handoff. An uncovered Arc tick
can also use an idle index inside its native contact window. Macro search can
exchange a whole group of episodes with a route generated earlier in this
solve when both routes have idle boundaries. Both nominal views replay the
suffix before the macro commits. For a quota drop inside an active Hold the
directed pass can keep the original thumb until the edge, then fit the
remaining native tick windows between an index finger's existing duties.
A same-hand index can receive those ticks while already tracking an Arc.
The router fits each visit between observed hit, input, activation and dye
clocks, then replays the whole layout. Macro admission preserves each view's
existing same-hand geometry even when other quota violations remain open.
It can also move a stationary Hold contact within its permitted box to share
an Arc. Full Scope is rebuilt on the resulting physical contacts. For a
proximity release followed by acquisition, the router can join two episodes
on the same finger and move reentry into the exclusive part of the correct
color box. A motion ECO can transfer a duty to an idle eligible finger or
contract a local path within the intersected constraints from its native hits.
The committed layout must preserve the duties in both nominal replays.

A base index carrying a Hold can visit disconnected short Arcs by fitting
one path through their native contact windows and its credited Hold ticks.
The fit also preserves observed downs and Hold activations. Motion ECO can
retime a run of discrete downs together or simplify a continuous path around
a yellow region using its credited hit clocks. Release, smoothing and timing
candidates use the same physical replay and Scope checks as other ECO edits.

For ECO development, run `python3 -m arcaea.execution.eco_replay_runner` with
`--baseline` pointing to a completed corpus run. The default cohort is the
failed formal charts with at most five reported issues. Run with `--capture`
once to save their complete initial drafts. Subsequent runs use that output
as `--seeds` and run repair, any eligible motion refinement, and fresh dual
Signoff. `--saved-layout` uses the saved post-ECO contacts as the development
seed. Both replay modes publish separate development results.

Local Legality ECO uses the same congestion classification as Global PnR.
If the local probe budget runs out after visiting some Notes, the search can
retry from its original entry using the observed probe cost and the existing
per-kernel ceiling. An incomplete exit cannot write contacts. For a base
index that crosses the write window, a split may retain the exterior path
and offer a new down after the gap. The Notes search can also extend a
retained prefix while preserving its original down. Full replay checks the
exterior judgments and the resulting dye state. The local beam prefers
retaining previously judged ticks once their windows have closed. The
remaining lost judgment Sources guide the next expansion. A candidate can
keep a previously credited episode outside the target defect if the
overlapping replacement episodes are entirely local. The combined
contacts still pass the same replay gates.

Legality ECO first tries red-line repairs that leave the yellow region
count unchanged or lower. It can fall back to an admitted repair with a
timed yellow transfer. The exit still rejects route structure defects and
untimed displacement. Motion ECO and dual Signoff keep their existing
yellow-line checks.

When a dye window clears its local defects, the remaining suffix can change
dye events if the first suffix defect moves later or the total defect count
decreases. The original and mirror commit gates retain all prior judgments,
real inputs and Hold activations, and check the frozen prefix and non-dye
rules. If a candidate collides with the immediate suffix, search can
continue from its actual exit to a bounded join. The join compares live
contacts, color owners, cooldown, protection and Hold state, and checks
the geometry or airborne transfer into the retained suffix. The suffix
search uses the staged exit as its entry and the original layout as its
admission reference. It can replace a missing input or Hold activation
in the suffix after proving the earlier duties remain protected. The
combined write passes fresh replay.

Use `--congestion` and `--no-congestion` with separate output directories for
paired runs. Both arms record generation probes, the draft's actual replay
coverage, the counts of real inputs and activated Holds, and the independent
Signoff verdict.
An AFF input can carry a `supplement` object in the manifest. The runner also
accepts `--supplement CHART_ID=FILE` to attach one explicitly before shard
selection. The resolved inputs and switch are recorded in `protocol.json`.

The Notes kernel may propose an uninterrupted ergonomic thumb carrier's
same-color successor chain under the Oracle's existing closure rule. The
candidate must extend the very same contact from an existing certified root;
this path cannot create a fresh auxiliary down. Proposal quota estimates
inherit that root's existing certificate, while the unchanged Oracle rebuilds
the actual root, uninterrupted ownership, quota and support on replay.
References retained by a split/restarted Hold do not establish ownership of a
root whose complete native support ended before the new down. Such historical
roots cannot lend their carrier closure to the new episode.

A continuous base-index extension also keeps a separate real up/down option
when all prior duties, the immutable prefix and existing handoff checks allow
an air transfer. Accepting the continuous proposal does not remove this choice;
fresh replay compares actual acquisition, cooling and scope before admission.

## Explicit local single-hand dual Arc

`single-hand-dual-arc` is an optional execution technique. It is invoked explicitly,
never enabled by a chart identity or by an inferred ergonomic certificate. Like a
scoped EDA exception, it changes only one named constraint: E007. Game color
ownership, release/cooldown, physical capacity, same-hand geometry, input
consumption and score coverage remain checked by full native replay.
T002 margin observations remain available as optional diagnostics. T003 has
been removed: stationary and shared controls are checked by actual native
judgment, input, dye, hand and physical constraints, without an additional
perturbation-margin veto. Historical T003 records retain their original meaning.

Use `execution invoke --file chart.aff --plan plan.json --invocations local.json
--output invoked.json`. `local.json` is an array, for example:

```json
[
  {
    "id": "dual-arc-local-1",
    "technique": "single-hand-dual-arc",
    "startMs": 1000,
    "endMs": 2000,
    "bindings": [
      {"source": "object-12", "finger": "L.index"},
      {"source": "object-13", "finger": "L.thumb"}
    ]
  }
]
```

These are illustrative times and Source IDs. Use `judgment inspect` and the
actual plan to select them. Times use the normalized ExecutionPlan clock; subtract
`timeOriginMs` from AFF times. Bind exactly one blue and one red scoring Source
to an index and a distinct thumb on the same hand. A binding can instead use
`"sources": ["object-12", "object-14"]` for multiple same-color pieces inside
the interval; list the actual connected pieces explicitly. Declarations are stored in
`techniqueInvocations` and persist when the full plan is saved or independently
checked. Removing them restores ordinary E007 outside actual native color
release. Native released Arc judgments already permit any finger without an
invocation; they do not create a Tools witness or waive other constraints.
Merely supplying a report, `e007LocalExemption`, or an inferred `single-hand-dual-arc` certificate never
activates the exception.

`invoke` generates the named hand alternative from actual replay controllers,
preserving every path and clock. Each affected episode must be wholly inside the
explicit interval; split a longer episode before invoking it. A single contact
cannot fill both bindings. No missing input is silently added. Rejected physical
plans remain unresolved. This command does not prove Pragmatism or any entire
chart solved, search an optimal split, or automatically enable exceptions during
ordinary `solve`.

To enable the tool before automatic generation, use the chart-local optional
`solve` input field `supplement.tools`, or CLI `--supplement supplement.json`.
Each list item has `tool: "single-hand-dual-arc"` and a nonempty `segments` list;
each segment contains the invocation fields above except `technique`. This is
an explicit human execution declaration. No chart-name dispatch or automatic
exception inference is used. Unknown tool names, conflicting Source bindings
and segment intervals that do not contain whole bound Sources are rejected.
The solver binds those Sources to the declared fingers, generates their paths
and clocks, and includes the expanded invocations in independent replay.
The optional candidate capacity does not create a Source necessity certificate.
Auxiliary generation checks the same whole-contact interval as independent
admission, including a proposed carry from an earlier discrete down. A carry
that starts before its tool segment or ends after it is rejected before beam
pruning. The earlier down remains a separate episode; an available fresh down
at the Arc entry can start the bound controller and its connected continuations.
Ordinary index carries retain event-scoped E007 checking. The Notes beam
resumes the same native Timeline checkpoint for base and auxiliary histories.
A Source-indexed tool binding needs both actual named contacts and their
judgment or acquisition witnesses inside its declared interval. A previous
auxiliary contact remains in native history and does not change the replay
representation used by later packets.
The returned plan retains the supplement; independent checks accept the
supplement alone, or verify that it agrees with expanded invocations.

`config/execution-supplements/pragmatism-byd.json` records the six manually
enabled dual-Arc intervals of 白魔王. It supplies permission and Source/finger
bindings only. It does not supply a trajectory, guarantee solver success or
enable any exception at the terminal stationary-cover passage.

Independent replay revalidates Source IDs, colors, fingers and intervals, and
requires actual overlapping controller witnesses for both bindings. Only matching
Source/finger/time Arc judgments are exempt from E007. Another Source of
the same color, another finger, and judgments outside the interval still receive
E007 when their color is not natively released. `report.arcHandExemptions` retains
declarations, witnessed invocations and each actual exempt event, including its Source/contact/time. Auxiliary admission
is limited to the bound Arc-only episode and one extra contact beyond two; it
does not authorize a discrete down, an arbitrary carrier extension or a claim of
two-index impossibility. Accepted plans use `optional-technique-certified`, with
`basis=optional` rather than a necessity proof. Pure role optimization preserves
explicitly named invocation fingers.

An invoked Arc controller may also retain an actual opening discrete down when
that down has its own independently applicable input certificate. The invocation
authorizes the bound Arc continuation only; it never supplies the discrete
certificate. Independent refinement preserves invocation metadata and reflects
both Source bindings and physical finger names for mirror replay.

The chart-local Pragmatism BYD (白魔王) repair is recorded in
`runs/pragmatism-local-repair-20261203/summary.json`, with the replayable full plan
in `final-plan.json`. The main quartet passage uses explicit dual-Arc invocation
intervals. Its terminal Hold/low-Arc passage instead uses two stationary index
contacts at analyzer x=.35/.65, with actual blue/left and red/right control
assignments; it needs no E007 exception or extra finger. Both positions cover the
complete required judgment regions with margin. The regression fixture tests
this two-index cover directly. This is a manually constructed local alternative,
not evidence that the earlier `solve` independently discovered the cover. The
joint AFF identification stage now computes complete inset common regions and
offers stationary shared Source unions to beam search, including moving
Arc/Hold pairs. This does not permit arbitrary single-source snake flattening,
bypass independent dye and input replay. Low margin may be reported as T002;
it does not generate a T003 issue. Tests for automatic
discovery provide separate evidence from this historical manual repair.

Technique labels describe the selected physical execution and are kept separate from source layout. Neither a high predicted constant nor a high movement cost establishes a technique or necessity.

| Term | Positive witness | Boundary / counterexample | Required evidence |
|---|---|---|---|
| Alternation (交互) | A run of at least four single-down packets with L/R/L/R or R/L/R/L roles | Simultaneous chords are not sequential alternation; a gap splits a run; same-lane alternation is an alternating jack, not forced same-hand repetition | Source/actual down times, hand sequence, points, transitions |
| Jack (纵连) | Repeated source targets at the same lane or overlapping same-kind target region, with an explicit selected hand sequence | Position repetition is layout; alternating hands and one-hand jacks are different executions; moving across lanes is not a stationary jack | Layout targets, actual fingers, rates and inter-down release gaps |
| Arc plus discrete work (蛇与单键) | A verified continuous Arc episode overlaps discrete downs on the other hand | A nominal Arc tail after actual legal release does not prove continuing occupation; a down sharing an Arc entry is distinguished from later repeated downs | Arc sources, actual episode, hit windows, free/occupied hand and path |
| Ground/sky alternation (天地交互) | Alternating ground/sky kinds together with alternating hand roles | A simultaneous ground+sky chord is not alternation; one down cannot consume both; mixed kinds with one hand are mixed repetition | Exact consumed objects, kinds, hand sequence and input-priority replay |
| Forced mixed repetition (混杂硬抗) | The same hand performs consecutive mixed targets because the other index has an independently certified continuing obligation | Same-hand output alone does not prove force; failed alternative search is unresolved; extra fingers cannot remove difficulty without necessity evidence | Blocking obligation/cooldown/joint-window witness, actual repeated inputs and transfer costs |
| Transition / handoff (衔接、换手) | Two explained runs connect through a concrete release, transfer and acquisition | A name change or intersecting windows do not prove a common schedule; displaced zero-time motion is invalid | Previous release, next entry, path, color state and common timeline |

Initial implementation thresholds (run boundaries, target-region comparisons) must be stored in the techniques deck and tested with positive, boundary and counterexamples before adoption. An explanation includes source IDs, actual hand/finger episodes, paths, intervals, applicability, necessity status and uncertainty. Unknown reference hand identity is retained; color channels do not count physical fingers.

Two-index policy conclusions are separate: `two-index-witness`, `necessary-chord-certified`, `two-index-search-unresolved`. A lawful extra-finger candidate without necessity proof remains unaccepted under B.

A necessary AFF certificate with a local lower bound above two selects the scoped multi-finger beam for the first native draft and the full solve. The beam carries competing contact histories through a single chronological traversal. Overlapping duties (holds, connected color groups, control locks and jointly planned peers) extend a search region. Each region receives 500 ms of preparation on both sides. Individual source and episode quotas still govern new downs and continuations. Ergonomic-only evidence uses the ordinary index-first search; explicit tools keep their declared scope.

The first pass is recorded in `nativeInitialDraft.search.firstStrategy`. For a required region, `search.segmentedCoarse.windows` reports its bounds, certificate IDs and prefix replay status. Candidates carry their physical history even when a boundary is unchecked. An incomplete checkpoint contributes no new ranking evidence. A failed segmented result retains its physical report. The earliest necessary certificate with a missing physical down or a source-matched replay issue in its interval is recorded in `unresolvedSelection.firstUnmetCertificate`. This field can be null when the remaining errors have no such match. Use `execution solve --compare-two-index` for a separate index-only coarse comparison under the remaining work budget. `twoIndexSearch` and `twoIndexCandidate` are optional. A clean comparison witness lists the local certificates for review. The comparison is skipped when an explicit tool binds the fingers or the work budget is exhausted.

In a search routed by necessary multi-finger evidence or explicit tool
bindings, the role-exchange and conservative pools extend their own contact
histories through the same Source timeline from the first certified window.
The conservative pool gets an allowance of one quarter of the motion-first
width, with a minimum of one slot for beams wider than one.
This pool favors low acquisition risk, index control and sustained separation
of ground and aerial duties. The role-exchange pool ranks projected motion
first in scoped multi-finger windows. Both pools group episodes by physical
digit, assigned Source judgments, down and up order relative to AFF and
judgment boundaries, and prefix dye history. Each group keeps at most two
proposals. If the same topology fills the current slots,
both pools can extend it from one shared parent at the next Source.
Each retained state carries its own clocks and replay checkpoint across
boundaries. Both pools use the same scope checks, authorization and full replay.
`search.beamRetention` reports the selected pool and retention counts.

**Undying Macula ETR, 2026-12-04.** A fresh AFF solve at beam width 12 visited all 1,265 objects on the segmented first pass. The 21 necessary three-finger packets cover 63 distinct downs; the physical consumption ledger contains all 63. The two padded search windows span 109,976–125,897 ms and 138,522–141,451 ms on the normalized clock. Both boundary replay cohorts completed. Rechecking just the format and contacts reproduced the complete report: 1,432 of 1,438 judgments hit, six E001 misses, one T003 margin issue and zero dye ambiguities. The plan remains unresolved. The earliest issue is T003 at 17,194 ms on `object-140` and `contact-35`. The default solve produced no index-only comparison. Use the individual replay issues for the next placement or repair investigation. Route and failure regressions are in `tests/execution/test_schedule.py`.

Direct no-roll packets and conservative contiguous-color bounds are implemented in `execution/policy.cpp`; scope and unmodeled families are serialized with every certificate. The contiguous-color family keeps one physical episode through a connected obligation, allowing continuous detours and stable sharing; stored end-protection swaps are outside this family. A source-bound lower limit and an actual episode witness are both required. `execution audit` retains unknown force/reference evidence and every corpus row.

Source-derived same-color group endings are shared by replay and necessity. If an earlier end could have left unconsumed next-up protection, the uninterrupted-lock proof is rejected with its source and end event. Independent fresh-packet cores remain usable when an unrelated conditional control proof has no actual witness. Only applied proofs authorize actual extra episodes; entry and per-proof quotas prevent optional fingers from borrowing a smaller necessary chord.

Necessary packet completion adds only missing source-proved fresh downs to a replayed automatic seed with supported finger scope, with all old hits retained. The default tablet profile tries thumbs first and a middle for a necessary fifth down. Explicit middle/ring trajectories keep their actual finger identities; changing the default never relabels saved contacts. Generation and proposal ties follow the rule profile, while necessity, full physical replay and the five-contact scope remain independent. Thumb-specific biomechanical reach limits are not calibrated or invented by this preference. A short stationary necessary press may incidentally satisfy a continuous score judgment; all such hits stay in the score ledger, and extending that finger into a controller needs its own proof. The standalone completion command reports skipped packets and exhausted budgets.

Physical down consumption has a separate native ledger, `report.timelineAudit.physicalInputConsumptions`, with the actual Source, contact, time, target-judgment outcome and zero-score flag. A consumed input outside the target big-Pure window remains a J006 error and a missing target judgment; it is not a missing physical input. Planned `pressSource` never replaces actual consumption, and Hold priority can leave a planned sky input unconsumed. Extra-finger scope and frozen-extra boundaries include this ledger in addition to actual score hits and all dye events. Legacy frozen reports use explicitly identified hit/J006 evidence; an unavailable actor remains unknown.

Six required downs do not become a supported five-contact execution by dropping an input. A Source-certified no-roll six-down family can retain its one missing input from an already replayed five-of-six diagnostic, on an unused physical finger, without changing any old contact, input, judgment or dye event. The native E004 profile-capacity issue stays, scope stays five, and the complete physical diagnostic remains unaccepted. If the scoped search cannot supply five of the six downs, the unrestricted diagnostic search may supply the five-down seed for retention. The retention audit records the physical inputs present in the diagnostic. Bounded partial retention reports every required and still-missing Source. `fingerPolicy.registeredRequirementScope` distinguishes registered local demand bounds from the selected plan's actual finger scope; an absent bound does not establish a known two-index chart. No global two-index impossibility is claimed.

`measurements.ergonomics.contactMotion` reports contact path length in analyzer coordinates, segment speed in coordinates/second, and `sum(distance² / segmentSeconds)` in coordinates²/second. Moving time, stationary time and base-index/extra-finger accounts are separate. Collinear constant-speed subdivision, mirroring and time translation preserve the measurement. Untimed nonzero motion is unmeasurable rather than cheap. This raw measure adds no work coefficient or game-illegal speed threshold.

`execution refine --file CHART --plan PLAN --strength normal` is the single legal post-trajectory stage. Static/chord simplification, bridge shortcuts, stationary-departure retiming and isolated discrete placement share a physical objective and complete nominal plus six relative probes in both independently reconstructed AFF orientations. Fingers, contacts and down/up clocks stay fixed. Strength changes only work budgets. See [the refinement contract](execution-refinement.md).

The optional public `motion_tie_break` appends the dimensioned raw motion value only after all prior hard/input/scope/risk, fixed W/tail, initial known color roles, lateness, side and W criteria. Candidate-provided color anchors are ignored. Native actual-state proposals use fresh candidate acquisition events with the original known anchor map; unknown anchors remain unknown. Raw strict-control alternatives may fail the stronger complete-window protocol and stay diagnostic instead of entering new-B selection. Software, reference matching, measured motion and human convenience remain separate acceptance dimensions.

The default-disabled English command `execution boundary-state --file CHART --plan PLAN --time-ms T` observes an existing event in the full normalized replay clock. It never inserts a new sampling event. The result retains active and future contacts, actual color holders, cooldowns, protection origins, finger carry, physical consumption, completed/unfinished judgments and noinput geometry, with prefix evidence separately recorded. Unsupported observation times are not chart-impossibility claims. The initial observer explicitly marks cost history and planning-boundary completeness pending and composition uncertified; matching visible positions alone cannot authorize joining independently optimized segments.

For forced repetition, a source lock uses the latest possible first hit and earliest required last hit as its mandatory span, with a conservative no-proximity-release bound. Actual first and last hits must belong to the same index episode. Every repeated down's full Pure window must lie strictly inside an opposite-hand lock before the explanation reports `forced: true`, scoped to the registered two-index contiguous-color family. A window crossing the span boundary, a possible gray release or selected occupation alone leaves the force unresolved. The lock and per-event evidence are included in the explanation.

An independently verified alternative can instead disprove the unavoidability of one complete maximal three-event run. The middle isolated press moves to the opposite index through an actual protected release and return, while the full chart still replays every original input and score judgment. All nine independent release/down phases must alternate the three events, preserve margins and dye, and stay within the existing work allowance. The selected execution remains unchanged. Compact recipes are reverified in C++ on every check; claimed verification, partial subruns and stale parent contacts cannot resolve necessity. The explanation links the exact motif to the accepted native evidence. Each alternative is a complete separate execution; joint composition is not asserted.

A colour-free held contact can lift without an Arc end-protection token. The complete up ledger must show no unprotected coloured cooldown start at that release; an actual protected-up is recorded separately. The same nine full-source phase checks apply. A ground hold may therefore have a stable lift/press/return alternative while an unprotected coloured Arc does not. This changes neither judgment windows nor the original selected contacts.

Legality ECO uses replay to locate missing judgments and incorrect dye
acquisitions. Its local Placement & Routing window may include the upstream
acquisition or release that caused an error. The transaction retains actual
downs and preserves the full chart’s credited judgments and activations.

Dye ambiguity accounting is per acquisition event. Deduplicate an owner/color pair only within one replay tick; the same pair becoming ambiguous after a later gray interval is a new episode. The audit keeps each event and its sources rather than suppressing later occurrences of an already seen pair.

A held index with an actual unconsumed group-end protection token can instead release, perform a fresh down and return. Every accepted proposal must replay an actual protected-up and preserve old and new hits under nine independent up/down phase variants. The nominal plan must pass all spatial/phase margin checks. A deliberately shifted new stationary down is not shifted a second time in variant risk comparison; the original warnings and those judgment IDs remain in the audit. Other risks, structural failures, capacity and dye-order checks remain active.

`execution entries` is a coupled contact-topology and index-role phase. On a complete, unambiguous two-index parent, it may separate an opening discrete press from much later continuous control. The original down and prefix remain; the new episode follows the exact original suffix. It examines at most two largest actual hit gaps and selects at most one split per plan lineage. Global index-role optimisation then uses the newly exposed idle boundaries. A split may add activation cost temporarily; the final result must improve the existing tail/work objective within the original input's fixed work allowance. All nine release/entry phases are replayed **after applying the final nominal role map**. Unprotected coloured lifts, new precision risk, lost scores, overlap, dye ambiguity and contact-peak growth reject the proposal. Historical search metadata does not certify necessity or extra-finger admission. The standalone stage is disabled by default and can be enabled with `search.entryOptimization`.

The optional `search.pathLegalization` family keeps existing contact times and adds a local path detour to a missing Hold or constant-position Arc score. Its target comes from native Source geometry inside the complete contact window. Two fixed outer bridge points preserve the old prefix and suffix; nine independent plateau endpoints retain at least the ordinary short dwell in both bridges. Every old and final nominal new score must survive after the final role map, with no new precision, structural, dye or contact-peak failure and no new fingers. The initial work allowance remains fixed. Failed optimized-role variants may fall back to the same detour with original roles. This is ordinary motion, without a nominal-tail cutoff or precision waiver. Curved targets remain outside this initial family.

An optional final bridge polish tries width factors 2, 4 and 8 around the same target plateau. Outer points follow the current path beyond the old local interval, with actual contact buffers. For target point `q`, plateau times `a,b` and outer times `L,R`, bridge speed is `max(distance(p(L),q)/(a-L), distance(q,p(R))/(R-b))`, in analyzer coordinate units per second. A candidate must lower this speed, keep work nonincreasing and tail pressure within the fixed initial near-tie tolerance, and preserve all current and nominal new hits under nine independent plateau endpoint shifts. Downs, ups and final finger roles remain fixed. Source target/window/point checks and full native replay validate the historical recipe; its claims alone do not authorize a result. Repeated calls retain the selected proof. This adds no physical speed cap or difficulty-model feature.

Discrete targets use actual input boxes. The main beam keeps its original center routes. A later pass can move an isolated stationary press to an interior point only when no continuous or auxiliary geometry is available in its phase neighborhood. Input consumption, continuous judgments, risks and the complete dye timeline must remain identical. The original plan remains an option.

Hand roles can change only across common idle boundaries; overlapping controls and nominal no-roll packets stay together. Within the declared work budget, near-equal tail pressure favors fewer horizontally crossed fresh packets. A bounded pass tests whole-component flips against one fixed tail limit, so tolerance cannot accumulate across changes. It preserves the first global hand anchor and independently replays the result. Crossing remains legal, including crossing inside an anchored continuous component.

Optional frozen-extra role planning removes the whole-chart extra-finger exclusion only after fresh Source certification. Every extra contact and all actual judgments it consumed remain fixed. The base-index overlap graph and no-roll packet closure are optimized while the whole common timeline is replayed unchanged; extra-finger entry quotas and consumption are rederived. Same-hand pair overlap is measured in pair-seconds. For piecewise linear pair separation vectors `a,b` over `dt` seconds, squared-span exposure is exactly `dt*(dot(a,a)+dot(a,b)+dot(b,b))/3`. Peak span occurs at one of the union path knots. All three measures must stay within the input values. A geometry gate may reject a legal but less convenient proposal; it never certifies additional fingers or changes game rules.

Optional global orientation planning permits the first component to flip. For midline `m` and hand sign `s` (`L=+1`, `R=-1`), side exposure is `sum integral(max(0,s*(x(t)-m))^2) dt`, in analyzer-coordinate squared seconds. Integration includes exact midline roots; path subdivision, time shift and mirror with exchanged hands preserve the result. At fixed existing work allowance and fixed minimum-tail near-tie band, the role selector minimizes side exposure, crossed packets, then work. The beam retains both work and side-oriented proposals within the same total state count. This is a posture tie break, not a new W coefficient or force proof. Contact travel, segment speed, precision risk and simultaneous coordination remain separately reported. A stale counterfactual handoff recipe may become rejected after final roles change; that remains explanation uncertainty rather than a physical coverage error.

Direct demands extraction repeats the source, finger-admission and dye-order checks. A claimed accepted policy cannot authorize optional extra fingers. Dye-parameter uncertainty is inapplicable to sources without playable Arc objects; Arc-bearing sources retain the unresolved mechanism parameters.

Idle-window recovery searches existing index gaps for missing Arc or Hold judgments. Gaps come from actual contact presence, including held contacts with no recent score hit. Candidate controls remain within full Source windows under independent start/end phase changes and retain ordinary release gaps to neighboring episodes. Nominal candidates are ranked by actual remaining constraints and current work; every accepted episode preserves all old and nominal new judgments, precision margins, structural checks, dye episodes and physical peak. No later missing source is removed: it remains unresolved until an actual contact hits it. Search and per-call episode limits remain explicit.

Counterexample evidence revision2 uses the complete maximal same-hand run under actual hand, no-roll packet and run-gap boundaries. The presentation maximumRunMs never cuts a proof comparison: a three-input tail of a longer uninterrupted run is rejected. Reports link bounded motif chunks to complete comparisonSegments, with missing discrete sources explicit. Moving versus stationary snake descriptions come from Source geometry; actualPathMoves and full contact paths separately describe the chosen physical execution. No descriptive label resolves force necessity. Scoring weight and physical input consumption have separate ledgers, including zero-score downs and contacts with no judgment hits.

Scoped entry, path and polish phases can retain necessary extra fingers while changing ordinary base-index regions. Their separate frozenCertifiedExtras switches require fresh Source certification. No extra contact is a split/detour target. Each of the nine final-role endpoint variants includes every original extra, keeps its complete contact record and actual consumed judgments exactly fixed, rechecks applicability/quota, and admits no increase in same-hand pair overlap, squared span exposure or peak span. This includes incidental continuous hits and zero-score downs. A legal variant can fail this ergonomic gate; it remains game legal and does not acquire an extra-finger necessity proof. Existing work, pressure, risk, color/protection and one-structural-change lineage limits still apply.

The independent `execution recover-inputs` operator is default OFF (`search.discreteInputRecovery`). It replays the complete Source, then considers at most eight eligible missing discrete judgments and twelve nominal base-index contact insertions in actual free gaps. All old contacts remain unchanged; zero-score sky inputs remain obligations. The ordinary48ms episode is `2*phase20ms+dwell8ms`; nine independent opening/release shifts retain every old and nominal-new hit, risk, structural/dye limits and frozen-extra boundaries within the fixed work budget. Only one episode may be inserted in a lineage. This finite grid does not establish arbitrary timing robustness or composition with other accepted perturbations. Failed recovery is search-unresolved, never necessity evidence.

The separate default-OFF `discreteInputRecovery.occupiedControllers` branch uses the same shared proposal budget when no index is free. It retains an existing controller prefix, then puts the missing down and a return to the old path on its same index. All other contacts remain fixed. Three registered release leads use only existing phase/dwell/minimum-transfer constants. The actual global timeline must log no unprotected colored cooldown at the new up in each of nine up/down variants. A color-free Hold can lift without a stored color token. This is one new episode with the prior timeline fixed; it does not assert combined perturbation robustness for previous structural edits. New mandatory contact work can increase W; it remains within the fixed budget and is reported separately from coverage and explanation quality.

`roleOptimization.frozenCertifiedExtras.diagnosticOnly` is an additional default-OFF diagnostic switch, dependent on frozenCertifiedExtras. It allows base-index roles to be studied in a plan with existing unresolved extras while freezing every extra record and every actual consumed judgment. The entire freshly reconstructed fingerPolicy must remain exactly equal, including accepted=false, scope=false, all certificates and all unresolved extra episodes. Same-hand geometry and full common replay remain unchanged/nonincreasing under the original limits. This never authorizes, repurposes or proves an unproved extra finger; entries/path/recovery still require their normal certified boundary. Diagnostic hand improvements are separately reported and cannot promote B or feed accepted A/B integration.

Discrete interior placement is part of the single local yellow-triggered refinement loop; it edits only an audited initial yellow neighborhood and must preserve actual consumption under full mirrored replay. Normal motion outside that neighborhood stays frozen. Role assignment precedes refinement and never changes inside it. Extra records and their actual contributions, dye, fresh Source applicability and quotas remain frozen under every full replay.


Experimental `execution route-windows --file CHART.aff --plan PLAN.json` adds a C++ two-route structural phase, with `search.routeWindowOptimization.enabled` OFF by default. Use an isolated application/rule profile. Source windows, actual color events and actual geometry generate candidate cut/rejoin times; declared source owners and reports do not choose the routes. Window mode retains all original contact identities, fingers, opening/closing events and paths outside the chosen interval. The suffix control mode exchanges complete future base-index tracks under the same candidate/check ceilings. Blend and phase durations are milliseconds; no velocity or reach threshold is added to game legality, and W coefficients are unchanged.

Each candidate must recover its target while retaining every old actual judgment, including zero-score inputs, and avoid new structural/source/color issues, precision risks, ambiguity or physical peak. Entire extra contacts, actual consumption and extra dye events are frozen; diagnostic extra policies remain exactly unaccepted and unchanged. Fresh input W and tail establish one fixed native budget before all proposals. Joint start/rejoin phase combinations rebuild both routes and replay the complete final-hand plan. Original episode clocks stay fixed, so earlier structural-clock proofs are explicitly not certified jointly. Admitted alternatives retain contact modifications against the same complete input; reconstruct and independently check every alternative before use. The explanation includes this audit and the actual per-Source consumption, while unresolved motifs/necessity remain unresolved. This branch is under software and pilot validation; it does not assert a whole-B improvement or acceptance.


The additional default-OFF `balancedCutPairs` option traverses the same finite cut-pair set diagonally, covering both start/rejoin axes before exhausting a failed requirement's allocation. Nominal/replay ceilings stay24/216. Detailed rejection evidence separates lost judgments, new risk/structural/color signatures, ambiguity, peak and frozen-extra boundary failures; a bounded set of improving rejected trajectories is retained as contact modifications. This is search feedback, not a hand/reference lookup.

Historical `identityInvariantMargins` experiments compared T003 witness identities. T003 is no longer emitted or registered, so current native reports do not trigger this margin-specific branch. Existing archived reports and their original failure evidence are unchanged.


Sustained ergonomic overlap is derived from linear connected same-color control tracks. A non-branching Arc continuation remains one track across source boundaries; concurrent branches remain separate. The detector partitions track/hold support at geometry cells, conservatively verifies complete-cell separation, and accumulates eligible prefixes, interior intervals and suffixes. The minimum accumulated span and partition step come from `techniques.ergonomicSustainedOverlap`; short Arc pieces do not individually have to meet the span threshold. Stable shared macro-cells still reduce control count. Three- and four-control intervals retain separate ergonomic evidence, without asserting global two-index impossibility.

Before broad ergonomic carrier replacement, a bounded completion pass offers missing Hold objects that already have sustained-overlap evidence to the thumbs. Existing downs remain intact. A preceding contact may surrender only a completed-source tail, or the new down may move into the next actual free gap. Every changed calendar is independently replayed. The real down starts within the Hold's presence rather than before onset. Each accepted contact preserves all prior judgments, physical input consumption, hard constraints and precision risk, and passes full Source finger admission and same-hand geometry. Configured opening/closing diagnostics preserve the nominal recovered hits: nominal-only by default, with independent endpoint combinations when legacyEndpointDiagnostics is explicitly enabled. This pass cannot create an extra-finger entitlement from failed search; its proposals require evidence from the detector and remain within the shared work budget. `certifiedHoldCompletionAudit` records proposals, rejections and phase checks separately from final whole-chart acceptance.


An untouched Hold requires a new down inside its native box. A Legality ECO
window may reroute an existing base-index episode to supply that down. The
independent commit gate verifies the activation and preserves existing physical
inputs, credited judgments and auxiliary permissions.

## Fixed Hold and Arc hands

`fixed-hold-arc-hands` declares one Hold and a set of scoring Arcs inside its
authored interval. The first binding names the Hold and its index finger.
The second binding names the Arcs and the opposite index finger. Generation
keeps these roles even when Arc colors alternate. Independent replay exempts
all E007 events for those named Arcs inside the interval, using their actual
judgment clocks. The tool supplies no additional finger grant and replay
still checks the Hold activation, every tick, dye, cooldown and motion.

The Qualia FTR supplement declares only the opening Hold at 0–9791 ms and
the ending Hold at 136666–142500 ms, on the normalized timeline. The opening
uses the right index for the Hold and the left index for the Arcs. The ending
swaps those roles. Use `--supplement config/execution-supplements/qualia-ftr.json`
when solving the chart.
