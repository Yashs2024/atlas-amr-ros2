"""Offline timestamp matching with one frozen, map-feature alignment."""
import csv
import json
import math
from pathlib import Path
import numpy as np

out=Path('/home/yash_surve/amr_ws/docs/results')
runtime=json.loads((out/'m5_validation_runtime.json').read_text())
cal=json.loads((out/'m5_map_world_alignment.json').read_text())
a=cal['world_to_map']
tx,ty,theta=[a[k] for k in ['tx_m','ty_m','yaw_rad']]
poses=list(csv.DictReader((out/'m5_amcl_measurements.csv').open()))
gt=list(csv.DictReader((out/'m5_ground_truth_measurements.csv').open()))
times=np.array([float(x['stamp']) for x in gt])
xs=np.array([float(x['x']) for x in gt])
ys=np.array([float(x['y']) for x in gt])
angles=np.unwrap([float(x['yaw']) for x in gt])
def wrap(x):return (x+math.pi)%(2*math.pi)-math.pi
rows=[]
for p in poses:
 t=float(p['stamp'])
 if t<times[0] or t>times[-1]:continue
 nearest=float(np.min(abs(times-t)))
 if nearest>.10:continue
 gx=float(np.interp(t,times,xs));gy=float(np.interp(t,times,ys));ga=float(np.interp(t,times,angles))
 mx=tx+math.cos(theta)*gx-math.sin(theta)*gy
 my=ty+math.sin(theta)*gx+math.cos(theta)*gy
 row={k:(v if k=='phase' else float(v)) for k,v in p.items()}
 row.update(world_x=gx,world_y=gy,world_yaw=ga,reference_map_x=mx,reference_map_y=my,position_error_m=math.hypot(row['x']-mx,row['y']-my),yaw_error_rad=abs(wrap(row['yaw']-ga-theta)),sigma_xy_m=math.sqrt(max(0,row['cov_x']+row['cov_y'])),sigma_yaw_rad=math.sqrt(max(0,row['cov_yaw'])),nearest_gt_sample_s=nearest)
 rows.append(row)
with (out/'m5_aligned_errors.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
summary={}
for name in dict.fromkeys(x['phase'] for x in rows):
 r=[x for x in rows if x['phase']==name]
 end=r[-1]
 summary[name]={k:end[k] for k in ['stamp','position_error_m','yaw_error_rad','sigma_xy_m','sigma_yaw_rad','cov_x','cov_y','cov_yaw']}
 summary[name]['samples']=len(r)
 summary[name]['xy_rmse_m']=math.sqrt(sum(x['position_error_m']**2 for x in r)/len(r))
 print(name,summary[name])
criteria={'stationary_convergence':(.10,.08,.10,.10),'heading_restore_settle':(.10,.08,.10,.10),'straight_settle':(.10,.08,None,None),'turn_90_settle':(.12,.10,None,None),'turn_180_settle':(.12,.10,None,None),'combined_settle':(.12,.10,None,None),'recovery_final':(.15,.12,None,.12),'restart_0':(.10,.08,.10,.10),'restart_1':(.10,.08,.10,.10)}
failures=[]
for name,limits in criteria.items():
 if name not in summary:
  failures.append(name+' missing');continue
 r=summary[name]
 good=all(lim is None or r[key]<=lim for key,lim in zip(['position_error_m','yaw_error_rad','sigma_xy_m','sigma_yaw_rad'],limits))
 r['pass']=good
 if not good:failures.append(name)
convergence={}
for event in runtime['phases']:
 if 'offset' not in event:continue
 limit=(.15,.12,None,.12) if event['name']=='incorrect_initialpose' else (.10,.08,.10,.10)
 candidates=[r for r in rows if r['stamp']>=event['stamp']]
 end=next((e['stamp'] for e in runtime['phases'] if 'offset' in e and e['stamp']>event['stamp']),float('inf'))
 candidates=[r for r in candidates if r['stamp']<end]
 hit=None;stable=0
 for r in candidates:
  okay=all(lim is None or r[key]<=lim for key,lim in zip(['position_error_m','yaw_error_rad','sigma_xy_m','sigma_yaw_rad'],limit))
  stable=stable+1 if okay else 0
  if stable>=3:
   hit={'sim_s':r['stamp']-event['stamp'],'wall_s':r['receipt_wall']-event['wall']};break
 convergence[event['name']]=hit
relative={}
for name in ['straight','turn_90','turn_180','combined']:
    seq=[r for r in rows if r['phase'] in [name,name+'_settle']]
    if len(seq)<2:continue
    p,q=seq[0],seq[-1]
    relative[name]={'matched_start_stamp':p['stamp'],'matched_end_stamp':q['stamp'],'amcl_displacement_m':math.hypot(q['x']-p['x'],q['y']-p['y']),'ground_truth_displacement_m':math.hypot(q['world_x']-p['world_x'],q['world_y']-p['world_y']),'relative_yaw_error_rad':abs(wrap((q['yaw']-p['yaw'])-(q['world_yaw']-p['world_yaw'])))}

result={'final_phase_metrics':summary,'convergence_three_updates':convergence,'relative_motion':relative,'failed_criteria':failures,'matched_samples':len(rows),'excluded_samples':len(poses)-len(rows),'max_nearest_gt_sample_s':max(r['nearest_gt_sample_s'] for r in rows),'map_unchanged':len({x['hash'] for x in runtime['maps']})==1,'alignment':cal,'limitations':['5 cm map raster and static-map distortion limit alignment accuracy','No-motion update service requested during stationary holds','Controlled initialpose injections use one fixed alignment, ground truth is isolated from TF and filter inputs','Recovery trajectory is shorter than the proposed 2–3 m corner route','Full corridor loop not run']}
(out/'m5_localization_summary.json').write_text(json.dumps(result,indent=2))
print('FAILURES',failures)
print('CONVERGENCE',convergence)
print('RELATIVE',relative)
