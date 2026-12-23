"""Swept planar disks in the common 10 m square. All gaps in metres."""
from math import hypot

def clearance(start, end):
    bodies = [('follower', 'f', .2), ('target','t',.25)]
    paths = [(name,start[key],end[key],r) for name,key,r in bodies]
    paths.extend((f'object{i}',a['xy'],b['xy'],a['radius'])
                 for i,(a,b) in enumerate(zip(start['objects'],end['objects'],strict=True)))
    gaps = {}
    for i,(name,a,b,r) in enumerate(paths[:2]):
        gaps[name+'/boundary'] = min(min(x,y,10-x,10-y) for x,y in (a[:2],b[:2]))-r
        for other,c,d,s in paths[i+1:]:
            x,y = a[0]-c[0],a[1]-c[1]
            dx,dy = b[0]-d[0]-x,b[1]-d[1]-y
            q = dx*dx+dy*dy
            u = max(0,min(1,-(x*dx+y*dy)/q)) if q else 0
            gaps[name+'/'+other] = hypot(x+u*dx,y+u*dy)-r-s
    return gaps
