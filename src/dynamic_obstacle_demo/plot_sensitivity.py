"""Plot fixed-flight sensitivity from versioned, audited measurements."""
import os
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
DIR=Path(__file__).resolve().parent/'data'
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'outputs/mpl'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    plt.rcParams.update({'font.family':['Microsoft YaHei','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':11})
    fig,ax=plt.subplots(figsize=(11,5.9))
    fig.subplots_adjust(left=.10,bottom=.24,top=.78,right=.71)
    fig.text(.072,.905,'三人迎面并排行走时，行人提前抵达会怎样？',fontsize=20,weight='bold',color='#103249')
    fig.text(.073,.837,'固定无人机实测航迹，只改变行人到达时间。每条曲线对应一次仿真记录。',fontsize=12,color='#526A78')
    ax.set(xlim=(-.014,.416),ylim=(.26,.69),xticks=np.arange(5)*.1,yticks=np.arange(.30,.70,.05),
           xlabel='行人提前量（秒）',ylabel='人机净距保守下界（米）')
    ax.tick_params(length=0,pad=8,colors='#3F596B')
    ax.grid(axis='y',color='#DBE7EA',lw=.8)
    ax.axhspan(.26,.5,color='#FFF5EB')
    ax.axhline(.5,ls='--',lw=1.4,color='#A95324')
    ax.text(.236,.487,'0.50 米验收线',ha='right',va='top',color='#98461C')
    for spine in ax.spines.values():
        spine.set_visible(False)
    names=['旧版 · 原主片','旧版 · 低余量轮次','新版 · 首次复测','新版 · 第二次复测']
    styles=[('#2A5176','o','--'),('#BD6331','o','--'),('#159487','o','-'),('#035E57','x',':')]
    rows=[json.loads(f.read_text(encoding='utf8')) for f in sorted(DIR.glob('center3-*.json'))]
    rows=[r for r in rows if r['stage'] in ('baseline','projected') and r['passed']]
    for r,(color,m,ls),label in zip(rows,styles,names):
        a=r['fixed_odom_sensitivity']
        ax.plot([v['lead_s'] for v in a],[v['lower_m'] for v in a],color=color,marker=m,ls=ls,
                lw=2,markersize=7,label=label+'  /  '+r['trial'][-6:])
    ax.text(1.065,.43,'两次新版结果几乎重合',transform=ax.transAxes,fontsize=10,color='#035E57')
    ax.legend(frameon=False,loc='upper left',bbox_to_anchor=(1.04,1.02),fontsize=10,labelspacing=1.4)
    fig.text(.072,.064,'0 秒为原始时序。其余点为离线重算，没有重跑控制器。图例末尾为试验编号后六位。',fontsize=10,color='#506776')
    (ROOT/'outputs').mkdir(exist_ok=True)
    fig.savefig(ROOT/'outputs'/'sensitivity.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    main()
