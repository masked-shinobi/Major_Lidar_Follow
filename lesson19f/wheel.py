"""Decompose matched wheel and world pose tracks in the wheel origin frame."""
import csv,json,math
from pathlib import Path
from statistics import mean
root=Path(__file__).resolve().parent
history=root.parent/'lesson19e/runs/full-1797915576310216453'
with (root/'wheel.csv').open('w') as out:
    writer=csv.writer(out)
    writer.writerow(['episode','matched_ticks','world_length_m','wheel_length_m','mean_xy_error_m','mean_abs_heading_error_rad','final_xy_error_m'])
    for folder in sorted(history.glob('*_Gazebo')):
        ep=json.loads((folder/'episode.json').read_text())
        origin=ep['initial']['f']
        wheel=ep['initial']['diagnostics']['wheel']
        prev=[0.,0.,0.]
        xy=[]
        angle=[]
        world_dist=wheel_dist=0.
        for row in map(json.loads,(folder/'trace.jsonl').open()):
            if 'wheel' not in row or abs(row['scan_time']-row['wheel_stamp'])>1e-6:
                continue
            pose=[x-y for x,y in zip(row['f'],origin)]
            w=row['wheel']
            world_dist+=math.dist(prev[:2],pose[:2])
            wheel_dist+=math.dist(wheel[:2],w[:2])
            xy.append(math.dist(w[:2],pose[:2]))
            angle.append(abs(math.remainder(w[2]-pose[2],2*math.pi)))
            prev,wheel=pose,w
        writer.writerow([folder.name,len(xy),world_dist,wheel_dist,mean(xy),mean(angle),xy[-1]])
