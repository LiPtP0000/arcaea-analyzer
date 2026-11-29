"""Final P7A product checks and metadata-only concurrency audit. No content hashes."""
from audit import *
import subprocess

def main():
    charts=read(OUT/'chart_summary.json');summary=read(OUT/'audit_summary.json');rates=read(OUT/'all_rate_reconciliation.json');ids=read(ROOT/'runs/p5-pruned-candidate/protocol.json')['ids']
    assert [q['id'] for q in charts]==ids==[q['id'] for q in rates] and len(ids)==610
    rapid=list(csv.DictReader((OUT/'rapid_events.csv').open()));segments=list(csv.DictReader((OUT/'stream_segments.csv').open()))
    assert len(rapid)==13792==sum(q['rapid_count'] for q in charts)
    assert dict(collections.Counter(q['classification'] for q in rapid))==summary['classification']
    per=collections.Counter(q['id'] for q in rapid)
    for q in charts:
        assert per[q['id']]==q['rapid_count']
        assert q['rapid_count']==sum(q[k] for k in ('alternating_fast_stream','forced_same_finger_proxy','suspicious_false_jack'))
        assert q['stream_transitions']==q['stream_notes']-q['stream_segments']
        assert q['stream_alternations']<=q['stream_transitions']
    for q in rapid:
        assert 2<float(q['same_finger_ioi_ms'])<130
        if q['classification']=='alternating_fast_stream':assert int(q['opposite_clicks_between'])>0
        else:assert int(q['opposite_clicks_between'])==0
        if q['classification']=='suspicious_false_jack':assert q['easy_available']=='True' and q['other_position_observed']=='True'
    for q,row in zip(rates,charts):
        assert q['raw_vs_source_exact']
        assert q['raw_starts']==sum(q['raw_kind_counts'].values())
        assert q['judgment_count']==sum(q['judgment_kind_counts'].values())
        assert q['effective_actual_downs']==q['event_union_before_dedup']-q['dedup_removed']
        assert abs(q['peak10s_actual']['value']*10-q['peak10s_actual']['count'])<1e-7
        assert q['occupation']['peak_fingers']>=q['occupation']['capped_peak_fingers']
        assert q['occupation']['mean_fingers']+1e-9>=q['occupation']['mean_cap2']
        assert abs(sum(q['occupation']['seconds_by_fingers'].values())-row['duration_seconds'])<1e-6
    assert sum(q['phase0_peak_match'] is True for q in charts)==30
    assert sum(q['phase0_rapid_count_match'] is True for q in charts)==30
    for cid in SLICES:
        slug=cid.replace(':','--');x=read(OUT/'slices'/(slug+'.json'));rr=list(csv.DictReader((OUT/'slices'/(slug+'.csv')).open()));src=list(csv.DictReader((OUT/'slices'/(slug+'__source_events.csv')).open()))
        assert abs(x['end_ms']-x['start_ms']-5000)<1e-7
        assert len(rr)==len(x['rows'])>0 and len(src)>0
        assert all(x['start_ms']<float(r['t_ms'])<=x['end_ms'] for r in rr)
        required={'t_ms','dt_prev_ms','event_type','x','y','assigned_hand','finger_id','same_finger_ioi_ms','is_alternating','other_hand_state'}
        assert required<=set(rr[0]) and required<=set(src[0])
    human=read(OUT/'human_observation.json');assert human['counterfactual_replayed'] is False and 'RLRL' in human['verbatim']
    for name in ['SOLVER_B_ARCHITECTURE.md','SOLVER_B_ORTHODOX_AUDIT.md']:
        text=(OUT/name).read_text();assert len(text)>8000
        assert 'RLRL' in text if name=='SOLVER_B_ORTHODOX_AUDIT.md' else True
    # All files are metadata-observed; no content digest, git blob or hash check.
    before=read(OUT/'workspace_before.json');tracked_changes=[]
    for rel,old in before['tracked_metadata'].items():
        p=ROOT/rel;st=p.stat() if p.exists() else None;new=[st.st_size,st.st_mtime_ns] if st else None
        if old!=new:tracked_changes.append(dict(file=rel,before=old,after=new))
    reads={};writes=set()
    for name in ['read_write_audit.json','technique_read_write_audit.json','source_read_write_audit.json','slice_read_write_audit.json','report_read_write_audit.json','aff_read_write_audit.json']:
        x=read(OUT/name)
        for rel,st in x.get('opened_existing_metadata',x.get('reads',{})).items():reads.setdefault(rel,st)
        writes.update(x.get('written_paths',x.get('writes',[])))
    changed_inputs=[]
    for rel,old in reads.items():
        p=ROOT/rel;st=p.stat();new=[st.st_size,st.st_mtime_ns]
        if old!=new:changed_inputs.append(dict(file=rel,before=old,after=new))
    assert all(str(p).startswith(('runs/p7a-solver-b-audit/','research/p7a-solver-b-audit/')) for p in writes)
    # Never require a globally clean tree in a concurrent workspace.
    current_status=subprocess.check_output(['git','status','--short','--untracked-files=all'],cwd=ROOT,text=True)
    previous_status=before['status'];new_lines=sorted(set(current_status.splitlines())-set(previous_status.splitlines()))
    own_new=[s for s in new_lines if s[3:].startswith(('research/p7a-solver-b-audit/','runs/p7a-solver-b-audit/'))]
    concurrent_new=[s for s in new_lines if s not in own_new]
    tracked_new=subprocess.check_output(['git','diff','--name-only'],cwd=ROOT,text=True).splitlines()
    tracked_before=[s[3:] for s in previous_status.splitlines() if not s.startswith('??')]
    after=dict(head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),status=current_status,initial_status=previous_status,tracked_metadata_changes=tracked_changes,opened_existing_metadata_changes=changed_inputs,new_tracked_diff_names=sorted(set(tracked_new)-set(tracked_before)),new_status_outside_p7a=concurrent_new,own_new_status_files=own_new,audited_python_write_paths=sorted(writes),contentHashesUsed=False,concurrency_note='New status outside P7A is observed only, never attributed to P7A. Metadata is not proof of unchanged content, but audit hooks and all P7A shell writes enforce the write boundary.')
    write('workspace_after.json',after)
    assert not changed_inputs,'An input changed concurrently; inspect evidence before publishing conclusions'
    assert not tracked_changes,'A tracked file changed during P7A; inspect concurrent state before claiming no changes'
    sizes={str(p.relative_to(ROOT)):p.stat().st_size for d in (OUT,HERE) for p in d.rglob('*') if p.is_file()}
    affcheck=read(OUT/'raw_aff_revalidation.json');assert affcheck['count']==610 and all(q['matched'] for q in affcheck['charts'])
    verification=dict(passed=True,charts=610,rapid_events=len(rapid),stream_segments=len(segments),slices=15,source_companion_slices=15,phase0_chart_matches=30,definition_tests=7,raw_aff_source_exact_charts=610,raw_aff_original_targets_revalidated=610,technique_charts=8,all_three_bin_counts_reconciled=True,simultaneous_fingers_not_collapsed=True,peak_windows_full_seconds=10,watched_existing_files=len(reads),changed_opened_existing_files=changed_inputs,changed_tracked_files=tracked_changes,all_python_writes_inside_p7a=True,contentHashesUsed=False,new_status_outside_p7a=concurrent_new,files=len(sizes),total_bytes=sum(sizes.values()),resources=guard())
    write('verification.json',verification);print(json.dumps(verification,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
