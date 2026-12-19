"""Generate read-only parity fixtures from an explicitly supplied Python nav6 tree."""
import copy
import json
import math
from pathlib import Path
import random
import struct
import sys

root = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(root))
from unified_config import load_project_config
from vendor_lidar.beam_geometry import estimate_beam, scan_to_points
from vendor_lidar.c4_pickup_point import solve_pickup
from control import SteeringController, PrealignmentPath
from speed_profile import plan_speed, plan_adaptive_speed
from simulator import run_simulation
bundle = load_project_config(root / 'config.yaml')
cfg = bundle['mission']
lidar = bundle['lidar']

def float32(x):
    return struct.unpack('f', struct.pack('f', x))[0]

def rays(edges, noise=0):
    step = float32(math.radians(.15))
    start = float32(-math.pi)
    rng = random.Random(711)
    ranges = []
    for i in range(2400):
        theta = -(start + i*step)
        dx,dy = math.cos(theta), math.sin(theta)
        hits = []
        for a,b in edges:
            ex,ey = b[0]-a[0],b[1]-a[1]
            det = dx*ey-dy*ex
            if abs(det)<1e-9:
                continue
            distance=(a[0]*ey-a[1]*ex)/det
            fraction=(a[0]*dy-a[1]*dx)/det
            if distance>0 and 0<=fraction<=1:
                hits.append(distance)
        ranges.append(float32(min(hits)+rng.uniform(-noise,noise)) if hits else None)
    return dict(ranges=ranges,angle_min=start,angle_increment=step,range_min=float32(.01),range_max=30.)

def edge(center, angle, length):
    a=math.radians(angle)
    tangent=(-math.sin(a),math.cos(a))
    return [[center[i]-length*.5*tangent[i] for i in (0,1)],
            [center[i]+length*.5*tangent[i] for i in (0,1)]]

geometries=[]
for angle in (-35,-15,0,20,38,60,75):
    front=edge([3,0],angle,.954)
    a=math.radians(angle)
    side=[front[1],[front[1][0]+1.33*math.cos(a),front[1][1]+1.33*math.sin(a)]]
    for noise in (0,.001):
        for corner in (False,True):
            geometries.append((f'front_{angle}_noise_{noise}_corner_{corner}',rays([front,side] if corner else [front],noise)))
geometries.extend([('long_wall',rays([edge([3,0],0,2)])),
                   ('ambiguous',rays([edge([3,-.8],0,.954),edge([3,.8],0,.954)])),
                   ('missing',rays([]))])
geometry_cases=[]
for name,scan in geometries:
    raw=scan_to_points(**scan)
    points=[[p[0],-p[1],p[2]] for p in raw]
    full=abs(abs(scan['angle_increment'])*len(scan['ranges'])-2*math.pi)<.03
    fit,reason,_=estimate_beam(points,lidar['beam'],len(scan['ranges']),full,lidar['extrinsics'])
    expected=None
    pose=[1.2,-.3,1.12]
    if fit:
        target=solve_pickup(fit,pose,lidar)
        expected={k:fit[k] for k in ('center','normal','length','rmse','coverage')}
        expected['goal']=target['pickup_map_pose_head']
    geometry_cases.append(dict(name=name,scan=scan,pose=pose,expected=expected))
# Exercise rolled/pitched extrinsics with the same original geometry.
for roll,pitch in ((-15,20),(15,-20)):
    custom=copy.deepcopy(lidar)
    custom['extrinsics'].update(roll_B_from_Lu_deg=roll,pitch_B_from_Lu_deg=pitch)
    scan=rays([edge([3,0],15,.954)])
    points=[[p[0],-p[1],p[2]] for p in scan_to_points(**scan)]
    fit,_,_=estimate_beam(points,custom['beam'],2400,True,custom['extrinsics'])
    target=solve_pickup(fit,[0,0,math.pi],custom)
    geometry_cases.append(dict(name=f'tilt_{roll}_{pitch}',scan=scan,pose=[0,0,math.pi],lidar=custom,
       expected=dict(center=fit['center'],normal=fit['normal'],length=fit['length'],rmse=fit['rmse'],coverage=fit['coverage'],goal=target['pickup_map_pose_head'])))
speeds=[]
for remaining in (-.1,0,.001,.12,.5,.500001,1.5,2,3,3.5,5,6,8):
    for boost in (False,True):
        base=plan_speed(cfg,remaining,boost)
        for quality in (0,.3,1):
            adaptive=plan_adaptive_speed(cfg,remaining,quality,boost)
            speeds.append(dict(remaining=remaining,boost=boost,quality=quality,
              cap=adaptive['braking_speed_cap_mps'],scheduled=adaptive['scheduled_speed_mps'],
              base_cap=base['braking_speed_cap_mps'],stage=base['speed_stage_index']))
paths=[]
for pose in ([0,.05,math.pi+.02],[0,.5,math.pi+.2],[0,1.5,math.pi+.5],[0,-.5,math.pi-.3]):
    path=PrealignmentPath(cfg)
    goal=[6.063,0,math.pi]
    entry=lidar['pickup']['insertion_depth_m']+cfg['entry_front_clearance_m']
    diag=path.configure(pose,goal,entry+cfg['prealignment']['gate_margin_m'],entry)
    paths.append(dict(pose=pose,goal=goal,entry=entry,prepoint=path.prepoint_remaining_m,
       feasible=path.curvature_feasible,curvature=path.maximum_curvature_per_m))
controls=[]
controller=SteeringController(cfg)
controller.configure_prealignment([0,.05,math.pi+.02],[6.063,0,math.pi],paths[0]['entry']+.1,paths[0]['entry'])
for i in range(80):
    pose=[i*.07,.05*math.exp(-i/20),math.pi+.02*math.exp(-i/15)]
    out=controller.update(pose,[6.063,0,math.pi],.1,allow_speed_boost=i>50)
    controls.append(dict(pose=pose,goal=[6.063,0,math.pi],boost=i>50,speed=out['fork_speed_mps'],steering=out['steering_rad'],cap=out['speed_cap_mps']))
traces=[]
for name,options in [('normal',{}),('slow_fork',dict(lowering_delay_s=15)),('sensor_gap',dict(source_failure_windows=((2,2.4),)))]:
    records=[]
    result=run_simulation(cfg,sample_callback=records.append,lidar_config=lidar,**options)
    steps=[]
    for record in records:
        sample=record['sample']; action=record['action']; event=record.get('event')
        if event:
            event={k:event[k] for k in ('valid','pickup_map_pose_head','map_name','sequence','scan_measurement_monotonic','received_monotonic') if k in event}
        steps.append(dict(now=sample['received_monotonic'],sample=sample,event=event,
          healthy=record['source_healthy'],speed=action['fork_speed_mps'],steering=action['steering_rad'],
          freeze='freeze_sequence' in action,done=action.get('done',False)))
    traces.append(dict(name=name,status=result['status'],steps=steps))
out=Path(__file__).with_name('oracle.json')
out.write_text(json.dumps(dict(geometry=geometry_cases,speeds=speeds,paths=paths,controls=controls,traces=traces),ensure_ascii=False,allow_nan=False)+'\n')
print('wrote',out,'geometry',len(geometry_cases),'speed',len(speeds),'controls',len(controls),'traces',[(t['name'],len(t['steps']),t['status']) for t in traces])
