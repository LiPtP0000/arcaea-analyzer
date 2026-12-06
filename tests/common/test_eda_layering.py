"""Read-only architecture boundaries for EDA authority and operations."""
from pathlib import Path
import re

ROOT=Path(__file__).resolve().parents[2]
EDA=ROOT/'src/arcaea/execution/eda'
OPERATIONS={'global_pnr','pnr_context','pnr_proposals','pnr_beam','pnr_candidates','pnr_constraints','eco_pnr','eco_generators','eco_closure','eco_commit','flow_driver','macro_eco','macro_routes','phrase_macros','phrase_actions','phrase_pnr'}
RULES={'techfile','finger_grants','drc_oracle','support_witness','elaboration','layout_dependencies'}
INCLUDE=re.compile(r'^\s*#include\s+"([^"]+)"',re.M)


def includes(path, seen=None):
    seen=set() if seen is None else seen
    if path in seen or not path.is_file():return set()
    seen.add(path);result=set()
    for name in INCLUDE.findall(path.read_text()):
        target=ROOT/'src'/name
        result.add(Path(name).stem)
        result.update(includes(target,seen))
    return result


def test_rule_leaves_do_not_include_search_or_commit_authority():
    checked=0
    for path in EDA.iterdir():
        if path.suffix not in {'.hpp','.cpp'} or path.stem not in RULES:continue
        checked+=1
        assert not (includes(path)&OPERATIONS),(path,includes(path)&OPERATIONS)
    assert checked>=8


def test_signoff_never_includes_candidate_generators():
    for name in ('signoff','corner_suite'):
        for path in EDA.glob(name+'.*'):
            assert not (includes(path)&OPERATIONS),(path,includes(path)&OPERATIONS)


def test_timeline_and_native_source_do_not_depend_on_eda():
    for name in ('src/arcaea/execution/timeline.cpp','src/arcaea/execution/timeline.hpp',
                 'src/arcaea/judgment/source.cpp','src/arcaea/judgment/source.hpp'):
        path=ROOT/name
        assert not any('/execution/eda/' in i for i in INCLUDE.findall(path.read_text()))


def test_oracle_support_queries_do_not_call_planners_or_python():
    forbidden=re.compile(r'\b(?:solve|refine_trajectory|invoke_techniques|repair_arc_hand_controls|repair_dye_tracks|plan_joint_conflict_windows|replan_window|stage2_transactions_pass|PyRun_SimpleString)\s*\(')
    for name in ('drc_oracle.cpp','support_witness.cpp','elaboration.cpp','finger_grants.cpp'):
        assert not forbidden.search((EDA/name).read_text()),name
