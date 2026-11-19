#!/usr/bin/env python3
"""从规划比较 CSV 生成可审计的简图；不读取场景真值。"""
import argparse,csv
from pathlib import Path

def main():
 p=argparse.ArgumentParser();p.add_argument('--csv',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 import matplotlib.pyplot as plt
 rows=list(csv.DictReader(a.csv.open())); names=[]
 for r in rows:
  if r['planner'] not in names:names.append(r['planner'])
 vals=[];labs=[]
 for n in names:
  x=[float(r['planning_wall_s']) for r in rows if r['planner']==n]
  vals.append(x);labs.append(n.replace('kConfigDefault',''))
 fig,ax=plt.subplots(figsize=(8,4));ax.boxplot(vals,labels=labs,showfliers=False);ax.set_ylabel('规划墙钟时间 (s)');ax.set_title('同一路线 OMPL 规划时间');fig.tight_layout();a.output.parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.output,dpi=150);print(a.output)
if __name__=='__main__':main()
