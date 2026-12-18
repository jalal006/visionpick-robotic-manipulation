"""Read-only observer of Gazebo block and finger poses. Never publishes or sends goals."""
import argparse
import itertools
import json
import math
from pathlib import Path
import threading
import time
import numpy as np
from scipy.spatial.transform import Rotation
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from manipulation_scene import TASK
from workcell_logic import ROOT


def evaluate(samples,events,size,center=None):
    times={}
    for e in events:
        key=e.get('label') if e['event']=='settled' else e['event']
        times[key]=e['sim_ns']
    stages=['acquired','grasp','lift','carry','release','retreat','cycle_complete']
    stamps=[times[k] for k in stages]
    if any(b<=a for a,b in zip(stamps[:-2],stamps[1:-1])) or stamps[-1]<stamps[-2]: raise ValueError('Invalid event order')
    def window(a,b):
        rows=[s for s in samples if a<=s['t']<=b]
        if (len(rows)<2 or rows[0]['t']-a>300_000_000 or b-rows[-1]['t']>300_000_000 or
                max(y['t']-x['t'] for x,y in zip(rows,rows[1:]))>300_000_000):
            raise ValueError('Insufficient continuous Gazebo samples')
        return rows
    if not samples or any(not np.isfinite(s[k]).all() for s in samples
                          for k in ('block','mid','block_q','pad_q')):
        raise ValueError('Missing or non-finite simulator measurements')
    initial=window(samples[0]['t'],times['acquired'])[-1]
    carried=window(times['grasp'],times['carry'])
    def rel(row):
        return Rotation.from_quat(row['pad_q']).inv().apply(np.array(row['block'])-row['mid'])
    offsets=np.array([rel(s) for s in carried])
    drift=float(max(np.linalg.norm(offsets-offsets[0],axis=1)))
    relative_q=[Rotation.from_quat(s['pad_q']).inv()*Rotation.from_quat(s['block_q']) for s in carried]
    angular_slip=max((q*relative_q[0].inv()).magnitude() for q in relative_q)
    cruising=window(times['lift'],times['carry'])
    lift=min(s['block'][2]-initial['block'][2] for s in cruising)
    if lift<TASK['min_verified_lift'] or drift>TASK['retention_tolerance'] or angular_slip>math.radians(12):
        raise ValueError(f'Payload retention failed: lift={lift}, drift={drift}, rotation={angular_slip}')
    stable=window(times['retreat'],samples[-1]['t'])
    if stable[-1]['t']-stable[0]['t'] < TASK['stable_seconds']*1e9: raise ValueError('Short stability window')
    corners=np.array(list(itertools.product(*[(-v/2,v/2) for v in size])))
    sorting = center is not None
    if center is None: center=TASK['tray_center']
    for row in stable:
        pts=Rotation.from_quat(row['block_q']).apply(corners)+row['block']
        up=Rotation.from_quat(row['block_q']).apply([0,0,1])
        if (up[2]<math.cos(math.radians(5)) or np.any(abs(pts[:,:2]-center)>np.array(TASK['tray_inner'])/2) or
                abs(pts[:,2].min()-(.300+TASK['floor_thickness']))>.002 or
                math.dist(row['block'][:2],center)>TASK['placement_tolerance'] or
                math.dist(row['block'],stable[0]['block'])>.001):
            raise ValueError('Block is outside the tray or unsettled')
    release=window(times['release'],stable[-1]['t'])
    if max(math.dist(s['block'],release[0]['block']) for s in release)>.005:
        raise ValueError('Released block followed retreat')
    # Measure retreat before any subsequent approach.
    retreat=window(times['retreat'],times['retreat']+300_000_000) if sorting else stable
    separation=math.dist(retreat[-1]['mid'],release[0]['mid'])
    if separation<TASK['min_verified_lift']: raise ValueError('Insufficient measured retreat')
    return dict(lift_m=lift,relative_drift_m=drift,relative_rotation_rad=angular_slip,
                initial=initial['block'],final=stable[-1]['block'],retreat_m=separation,
                elapsed_sim_s=(times['cycle_complete']-times['acquired'])*1e-9,
                stability_s=(stable[-1]['t']-stable[0]['t'])*1e-9,samples=len(samples))


def score_sort(rows, events, size, bins):
    # Score the first payload through the end of the second placement.
    results = {}
    previous = 0
    for color, center in bins.items():
        subset = [e for e in events if e.get('color') == color]
        acquisition = next((e for e in subset if e['event'] == 'acquired'), None)
        if not acquisition or not previous < acquisition['stamp_ns'] <= acquisition['sim_ns']:
            raise ValueError('Missing fresh acquisition for ' + color)
        stages = {e['label']: e['checks'] for e in subset if e['event'] == 'execute_requested'}
        required = {'approach','pregrasp','descend','lift','carry','place','retreat'}
        if not required <= stages.keys() or min(stages.values()) <= 0:
            raise ValueError('Incomplete checked stages for ' + color)
        if not any(e['event']=='grasp' and e['mode']=='contact' for e in subset):
            raise ValueError('No contact grasp for ' + color)
        samples = [dict(t=r['t'], mid=r['mid'], pad_q=r['pad_q'],
                        block=r[color]['position'], block_q=r[color]['orientation']) for r in rows]
        try:
            metrics = evaluate(samples, subset, size, center)
        except (ValueError, KeyError) as exc:
            raise ValueError(f'{color}: {exc}') from exc
        previous = max(e['sim_ns'] for e in subset if e['event']=='cycle_complete'
                       or (e['event']=='settled' and e['label']=='camera_clear'))
        results[color] = dict(metrics, bin=center, stamp_ns=acquisition['stamp_ns'],
                              method='contact', checked_states=stages, released=True, stable_inside=True)
    return results


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run-dir',type=Path,required=True)
    parser.add_argument('--timeout',type=float,default=540.)
    parser.add_argument('--sort',action='store_true')
    args=parser.parse_args()
    if args.sort:
        from manipulation_scene import BINS
    names = ['left_pad','right_pad','block_red'] + (['block_green'] if args.sort else [])
    folder=args.run_dir
    lock=threading.Lock()
    rows=[]
    def receive(msg):
        t=msg.header.stamp.sec*10**9+msg.header.stamp.nsec
        poses={p.name:p for p in msg.pose if p.name in names}
        if len(poses)!=len(names): return
        def pos(p): return [getattr(p.position,k) for k in 'xyz']
        def quat(p): return [getattr(p.orientation,k) for k in 'xyzw']
        left,right,obj=[poses[k] for k in ('left_pad','right_pad','block_red')]
        with lock:
            if rows and t-rows[-1]['t']<40_000_000: return
            row = dict(t=t, pad_q=quat(left), mid=((np.array(pos(left))+pos(right))/2).tolist())
            if args.sort:
                for color in BINS:
                    model = poses['block_'+color]
                    row[color] = dict(position=pos(model), orientation=quat(model))
            else:
                row.update(block=pos(obj),block_q=quat(obj))
            rows.append(row)
    node=Node()
    result={'status':'FAIL'}
    events=[]
    try:
        if not node.subscribe(Pose_V,'/world/visionpick_workcell/dynamic_pose/info',receive):
            raise RuntimeError('Gazebo pose subscription unavailable')
        deadline=time.monotonic()+args.timeout
        event_path=folder/'cycle.jsonl'
        offset=0
        while time.monotonic()<deadline:
            time.sleep(.15)
            if rows and not (folder/'observer.ready').exists(): (folder/'observer.ready').touch()
            if not event_path.exists(): continue
            with event_path.open() as f:
                # Read only complete rows; the cycle writer can append concurrently.
                f.seek(offset)
                while line := f.readline():
                    if not line.endswith('\n'): break
                    offset=f.tell()
                    if '"event": "feedback"' not in line:
                        events.append(json.loads(line))
            if events and events[-1]['event']=='FAIL': raise RuntimeError(events[-1]['reason'])
            if events and events[-1]['event']==('sort_complete' if args.sort else 'cycle_complete') and rows and rows[-1]['t']>events[-1]['sim_ns']+1e9:
                with lock: samples=list(rows)
                size=json.loads((ROOT/'config/camera.json').read_text())['block_size']
                if args.sort:
                    result['objects'] = score_sort(samples, events, size, BINS)
                else:
                    result.update(evaluate(samples,events,size))
                result['status']='PASS'
                break
        else: raise TimeoutError('Observer wall deadline')
    except (ValueError,RuntimeError,TimeoutError,KeyError) as exc:
        result['reason']=str(exc)
    finally:
        node.unsubscribe('/world/visionpick_workcell/dynamic_pose/info')
        with lock: (folder/'truth.json').write_text(json.dumps(rows))
        (folder/'verdict.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    return int(result['status']!='PASS')


if __name__=='__main__': raise SystemExit(main())
