import json, math, hashlib
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from PIL import Image
import yaml
base=Path('/home/yash_surve/amr_ws/src/amr_navigation/maps')
meta=yaml.safe_load((base/'warehouse.yaml').read_text())
a=np.array(Image.open(base/meta['image']))
rows,cols=np.where(a<50)
p=np.column_stack((meta['origin'][0]+(cols+.5)*meta['resolution'],meta['origin'][1]+(a.shape[0]-rows-.5)*meta['resolution']))
groups=[]
for axis,face in [(0,-4),(0,4),(1,-3),(1,3)]:
 mask=(abs(p[:,axis]-face)<.20)&(abs(p[:,1-axis])<(2.65 if axis==0 else 3.6))
 groups.append((axis,face,p[mask]))
def residual(v):
 tx,ty,th=v;c,s=np.cos(th),np.sin(th)
 out=[]
 for axis,face,q in groups:
  centered=q-np.array([tx,ty])
  w=centered@np.array([[c,-s],[s,c]])
  out.extend(w[:,axis]-face)
 return np.array(out)
fit=least_squares(residual,[0,0,0],loss='soft_l1',f_scale=.025)
tx,ty,th=fit.x
q=(p-[tx,ty])@np.array([[np.cos(th),-np.sin(th)],[np.sin(th),np.cos(th)]])
# Independent interior edge cross-check using known shelf bounds.
rects=[(-2.4,-.4,1.05,1.65),(.8,2.4,1.05,1.65),(-2.2,1.8,-1.65,-1.05),(-4,-3.7,.5,1.1)]
interior=q[(abs(q[:,0])<3.6)&(abs(q[:,1])<2.7)]
dist=[]
for point in interior:
 values=[]
 for xmin,xmax,ymin,ymax in rects:
  for axis,face,lo,hi in [(0,xmin,ymin,ymax),(0,xmax,ymin,ymax),(1,ymin,xmin,xmax),(1,ymax,xmin,xmax)]:
   other=np.clip(point[1-axis],lo,hi)
   values.append(math.hypot(point[axis]-face,point[1-axis]-other))
 dist.append(min(values))
report=dict(world_to_map=dict(tx_m=tx,ty_m=ty,yaw_rad=th),method='Robust least squares to four perimeter inner faces, independent of AMCL and robot trajectories',perimeter_samples=[len(x[2]) for x in groups],perimeter_rmse_m=float(np.sqrt(np.mean(residual(fit.x)**2))),heldout_shelf_median_m=float(np.median(dist)),heldout_shelf_p95_m=float(np.percentile(dist,95)),map_sha256=hashlib.sha256((base/meta['image']).read_bytes()).hexdigest(),resolution_m=meta['resolution'])
Path('/home/yash_surve/amr_ws/docs/results/m5_map_world_alignment.json').write_text(json.dumps(report,indent=2))
print(report)
assert report['perimeter_rmse_m']<.06
assert report['heldout_shelf_p95_m']<.10
