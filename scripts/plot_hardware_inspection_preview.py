#!/usr/bin/env python3
"""Export recorded flange paths, with no ROS connection or control commands."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from commissioning_arm_feedback import fk

p=argparse.ArgumentParser(description=__doc__);p.add_argument('preview',type=Path);a=p.parse_args()
d=json.loads(a.preview.read_text());urdf=a.preview.parent/'robot.urdf'
fig=plt.figure(figsize=(11,5));ax=fig.add_subplot(121,projection='3d');top=fig.add_subplot(122)
for item in d['route']:
    path=item['path_rad'];q=np.array(path)
    xyz=np.array([fk(urdf,p)[:3,3] for p in q[::max(1,len(q)//100)]])
    ax.plot(*xyz.T,label=item['label']);top.plot(xyz[:,0],xyz[:,1],label=item['label'])
    end=fk(urdf,path[-1])[:3,3];ax.scatter(*end);ax.text(*end,item['label'],fontsize=8)
    if 'candidate' in item:
        m=np.array(item['candidate']['marker']);ax.scatter(*m,marker='s',color='black')
        ax.text(*m,'ID'+str(item['target_id']),fontsize=8)
        top.scatter(m[0],m[1],marker='s',color='black');top.text(m[0],m[1],str(item['target_id']))
ax.set(xlabel='base X (m)',ylabel='base Y (m)',zlabel='base Z (m)')
top.set(xlabel='base X (m)',ylabel='base Y (m)',title='XY view; squares are observed markers')
top.axis('equal');top.grid(True,alpha=.3);top.legend(fontsize=8)
fig.suptitle('Model flange waypoint preview - no hardware motion')
fig.tight_layout();output=a.preview.parent/'route_preview.png';fig.savefig(output,dpi=180);print(output)
