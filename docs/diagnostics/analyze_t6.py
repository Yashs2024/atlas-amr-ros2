"""Correlate the recorded Atlas traces with the world obstacle geometry."""
import csv
import gzip
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

root = Path('docs/results/m64_t6')
align = json.loads((root.parent/'m5_map_world_alignment.json').read_text())['world_to_map']
tx, ty, theta = align['tx_m'], align['ty_m'], align['yaw_rad']
rects = [(-1.4,1.35,1.,.3),(1.6,1.35,.8,.3),(-.2,-1.35,2.,.3),
         (-3.85,.8,.15,.3), (0,3.1,4.2,.1),(0,-3.1,4.2,.1),
         (4.1,0,.1,3.),(-4.1,0,.1,3.)]
box = (.20,1.35,.55,.20)


def transform(points, tr):
    x,y,a = tr
    c,s = math.cos(a),math.sin(a)
    px,py = points
    return x+c*px-s*py,y+s*px+c*py


def inverse(tr):
    x,y,a=tr
    c,s=math.cos(a),math.sin(a)
    return -x*c-y*s,x*s-y*c,-a


def clearance(x,y,a,rect,l=.18,b=.15):
    # Separating axes of the oriented chassis and obstacle. Positive implies separation.
    X,Y,hx,hy=rect
    dx,dy=X-x,Y-y
    c,s=math.cos(a),math.sin(a)
    u,v=abs(c),abs(s)
    return max(abs(dx)-hx-l*u-b*v,abs(dy)-hy-l*v-b*u,
               abs(dx*c+dy*s)-l-hx*u-hy*v,abs(dy*c-dx*s)-b-hx*v-hy*u)


def robot_gap(x, y, yaw, obstacle):
    # Caster, pedestal and laser housing lie within the chassis projection.
    gaps = [clearance(x, y, yaw, obstacle)]
    for side in (-.17, .17):
        wx, wy = transform((0., side), (x, y, yaw))
        gaps.append(clearance(wx, wy, yaw, obstacle, .05, .002))
    return min(gaps)


def analyze(folder):
    d=defaultdict(list)
    try:
        for line in gzip.open(folder/'events.jsonl.gz','rt'):
            t,phase,topic,stamp,p=json.loads(line)
            if t is not None:
                d[topic].append((t,phase,stamp,p))
    except (ValueError,EOFError) as error:
        raise RuntimeError(f'Partial trace in {folder}') from error
    print(folder, {k:len(v) for k,v in d.items()})
    insert=d['insert'][0][0] if d['insert'] else math.inf
    tf=d['map>odom']
    # Use sensor stamps for physical comparisons, including queued scans during spawn.
    gt=sorted((stamp, phase, stamp, data) for _, phase, stamp, data in d['/m64_ground_truth'])
    if not gt or not tf:
        return
    def nearest(series):
        ts=np.array([a[0] for a in series])
        def at(t):
            i=int(np.searchsorted(ts,t))
            return min(series[max(0,i-1):i+1],key=lambda r:abs(r[0]-t))[3]
        return at
    world=nearest(gt)
    map_odom=nearest(tf)
    odom=nearest(sorted((stamp, p, stamp, val) for _,p,stamp,val in d['/odom']))
    output=[]
    results=[]
    for phase in dict.fromkeys(p for t,p,s,g in gt):
        if phase=='startup':
            continue
        case=[(t,g) for t,p,s,g in gt if p==phase]
        min_static=min(robot_gap(*g[:3],r) for t,g in case for r in rects)
        active=[(t,g) for t,g in case if t>=insert and phase.startswith('T6')]
        box_gap=min((robot_gap(*g[:3],box) for t,g in active),default=None)
        result = next((r for _, p, _, r in d['terminal'] if p == phase), None)
        if result:
            results.append(dict(test=phase, static_gap_m=min_static, box_gap_m=box_gap,
                                passed=bool(result['passed'] and min_static>0 and
                                            (box_gap is None or box_gap>0))))
        print(phase,'static separation',round(min_static,5),'box',box_gap)
        if not phase.startswith('T6'):
            continue
        for t,g in case:
            x,y,a=g[:3]
            o=odom(t)
            m=map_odom(t)
            mx,my=transform(o[:2],(m[0],m[1],m[3]))
            gx,gy=transform((x,y),(tx,ty,theta))
            output.append([t,'gt',x,y,robot_gap(x,y,a,box),g[3],o[3],
                           math.hypot(mx-gx,my-gy), (o[2]+m[3]-a-theta+math.pi)%(2*math.pi)-math.pi])
    (folder/'geometry.json').write_text(json.dumps(results,indent=2)+'\n')
    # Compare the two actual command streams with the box for one command interval.
    # Include a second, deliberately conservative constant-twist 1.5 s lookahead.
    for topic in ('/cmd_vel_nav', '/cmd_vel'):
        commands = [row for row in d[topic] if row[1].startswith('T6')]
        for row, following in zip(commands, commands[1:]):
            t, phase, stamp, (v, w) = row
            if t < insert:
                continue
            x, y, yaw = world(t)[:3]
            def gap_after(dt):
                heading = yaw + w * dt
                if abs(w) < 1e-8:
                    dx, dy = v*dt*math.cos(yaw), v*dt*math.sin(yaw)
                else:
                    dx = v*(math.sin(heading) - math.sin(yaw))/w
                    dy = v*(math.cos(yaw) - math.cos(heading))/w
                return robot_gap(x+dx, y+dy, heading, box)
            interval = min(.1, max(0., following[0] - t))
            gap = min(gap_after(dt) for dt in (0., interval/2, interval))
            projection = min(gap_after(i*.05) for i in range(31))
            output.append([t, topic, int(gap<=0), gap, t, projection, v, w])
    for topic in ['/scan','/global_costmap/costmap','/local_costmap/costmap','/plan','/local_plan']:
        for t,p,stamp,entry in d[topic]:
            if not p.startswith('T6') or not math.isfinite(insert):
                continue
            g=world(stamp)
            tr=map_odom(stamp)
            o=odom(stamp)
            if topic=='/scan':
                _,amin,inc,rs=entry
                angle=amin+np.arange(len(rs))*inc+g[2]
                rng=np.asarray(rs,dtype=float)
                x,y=g[0]+rng*np.cos(angle),g[1]+rng*np.sin(angle)
                hits=np.where((abs(x-.2)<.59)&(abs(y-1.15)<.045)&(g[1]<1.10))[0]
                output.append([t,topic,len(hits),np.nanmin(rng),stamp])
                continue
            if topic.endswith('costmap'):
                frame,w,h,res,ox,oy,ang,values=entry
                iy,ix=np.where(np.asarray(values).reshape(h,w)==100)
                xx,yy=ox+(ix+.5)*res,oy+(iy+.5)*res
                x,y=transform(transform((xx,yy),inverse(o[:3])),g[:3])
                # Restrict to the center of the shelf opening, away from static ends.
                # Use fixed M5 registration for static map cells even during wheel slip.
                if frame=='map':
                    x,y=transform((xx,yy),inverse((tx,ty,theta)))
                hits=((abs(x-.20)<.39)&(abs(y-1.35)<.31))
                output.append([t,topic,int(hits.sum()),len(ix),stamp,frame])
            elif entry[1]:
                pts=np.asarray(entry[1])
                u,v=pts[:,0],pts[:,1]
                if entry[0]=='map':
                    u,v=transform((u,v),inverse((tr[0],tr[1],tr[3])))
                if entry[0] in ('map','odom'):
                    u,v=transform((u,v),inverse(o[:3]))
                xx,yy=transform((u,v),g[:3])
                heading=pts[:,2]+g[2]-(o[2] if entry[0]!='base_link' else 0)-(tr[3] if entry[0]=='map' else 0)
                margin=min(clearance(x,y,a,box,.20,.21) for x,y,a in zip(xx,yy,heading))
                output.append([t,topic,int(margin<=0),margin,stamp,entry[0]])
    output.sort()
    with (folder/'timeline.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['sim_s','signal','x_or_hit_count','y_or_min_scan_or_total_lethal_or_path_gap','box_gap_or_stamp','gt_v_or_frame','odom_v','xy_tf_error','yaw_tf_error'])
        w.writerows(output)
    for k in sorted(set(x[1] for x in output)):
        a=[x for x in output if x[1]==k and (x[0] if k=='gt' else x[4])>=insert]
        if not a:
            continue
        if k=='gt':
            print('closest',min(a,key=lambda x:x[4]),'end',a[-1])
        else:
            print(k,len(a),'hits',sum(x[2]>0 for x in a),'first',next((x for x in a if x[2]>0),None),'last',next((x for x in reversed(a) if x[2]>0),None))
            if k.endswith('costmap'):
                print('lethal range',min(x[3] for x in a),max(x[3] for x in a))
            if k.startswith('/cmd'):
                print('projected overlap', sum(x[5]<=0 for x in a),
                      'last',next((x[0] for x in reversed(a) if x[5]<=0),None))
    print('terminal',[(t,p,d['status'],d['gt_xy_err_m'],d['gt_yaw_err_rad']) for t,p,s,d in d['terminal']])


if __name__ == '__main__':
    for label in sys.argv[1:]:
        analyze(root/label)
