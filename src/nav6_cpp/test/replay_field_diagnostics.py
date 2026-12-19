"""Summarize recorded candidates and return feedback, without contacting a vehicle.
Old records lack raw scans and paired scan poses. Candidate body positions use
logged control poses; initial stationary samples support the first-choice check.
This is an evidence timeline, not a claim to reproduce unrecorded sensor data.
"""
import argparse
import json
import math
from pathlib import Path


def summarize(directory, margin=.05, x_margin=.05, window=8., minimum=.005, wheel_threshold=.06):
    events=[json.loads(line) for line in (directory/'events.jsonl').read_text().splitlines()]
    base=events[0]['monotonic']
    start=next((e for e in events if e['event']=='return_start_ack'),None)
    feedback=[e for e in events if e['event']=='return_feedback' and start and e['monotonic']>=start['monotonic']]
    initial=next((e['data']['pose_head_map'] for e in reversed(events) if e['event']=='actual_pickup_stop'),None)
    rows=[];first_multi=None;old_ambiguity=0
    for e in events:
        if e['event']!='pickup_feedback':continue
        data=e['data'];p=data['perception'];sample=data['sample'];pose=sample['pose_head_map']
        old_ambiguity+=p['state']=='ambiguous_beams'
        candidates=[]
        for c in p.get('selection_candidates',[]):
            if c['reason']!='associated' or 'goal' not in c:continue
            gx,gy,_=c['goal'];a=pose[2]+math.pi
            x=math.cos(a)*(gx-pose[0])+math.sin(a)*(gy-pose[1])
            y=-math.sin(a)*(gx-pose[0])+math.cos(a)*(gy-pose[1])
            candidates.append(dict(goal=c['goal'],x_goal_body_m=x,y_goal_body_m=y,abs_y_goal_body_m=abs(y)))
        candidates.sort(key=lambda c:(c['x_goal_body_m'],c['abs_y_goal_body_m']))
        if len(candidates)>1:
            nearest_x=candidates[0]['x_goal_body_m']
            row_candidates=[c for c in candidates if c['x_goal_body_m']-nearest_x<=x_margin+1e-10]
            row_candidates.sort(key=lambda c:c['abs_y_goal_body_m'])
            chosen=None if len(row_candidates)>1 and row_candidates[1]['abs_y_goal_body_m']-row_candidates[0]['abs_y_goal_body_m']<=margin else row_candidates[0]
            row=dict(time_s=e['monotonic']-base,candidates=candidates,selected=chosen,
                estimate_basis='logged control pose; exact scan pose unavailable',
                stationary=sample.get('linear_mps')==0 and not sample.get('movement'))
            if first_multi is None:first_multi=row
    if start and initial:
        for e in feedback:
            sample=e['data'];wheel=abs(sample['motion_feedback_raw'][0]);pose=sample['pose_head_map']
            displacement=math.hypot(pose[0]-initial[0],pose[1]-initial[1])
            rows.append(dict(time_s=e['monotonic']-start['monotonic'],wheel_mps=wheel,displacement_m=displacement,
                motion=wheel>wheel_threshold or displacement>minimum,status_age_s=e['monotonic']-sample['status_received'],
                pose_age_s=e['monotonic']-sample['pose_received'],motion_age_s=e['monotonic']-sample['motion_received'],safety=sample['safety']))
    first_motion=next((r for r in rows if r['motion']),None)
    no_motion=next((r for r in rows if r['time_s']>=window),None) if first_motion is None else None
    states=[dict(time_s=e['monotonic']-start['monotonic'],**e['data']) for e in events if start and e['event']=='return_route_state']
    result=json.loads((directory/'result.json').read_text())
    return dict(run=directory.name,replay_level='recorded_candidates_and_return_feedback',raw_scan_replay=False,
        old_ambiguous_frames=old_ambiguity,first_multiple_candidates=first_multi,
        return_start_time_s=start['monotonic']-base if start else None,
        return_feedback_samples=len(rows),first_motion=first_motion,
        max_displacement_m=max((r['displacement_m'] for r in rows),default=0),
        max_wheel_mps=max((r['wheel_mps'] for r in rows),default=0),
        would_stop_without_motion_at_s=no_motion['time_s'] if no_motion else None,
        route_states=states,return_timeline=rows,recorded_result=result)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records',type=Path,nargs='+');parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();reports=[summarize(p) for p in args.records]
    args.output.write_text(json.dumps(reports,indent=2))
    for r in reports:
        print(json.dumps({k:v for k,v in r.items() if k not in ('return_timeline','route_states','recorded_result')}))


if __name__=='__main__':main()
