"""Make a dashboard from recorded odometry, service states and actor observations."""
import os
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
base=ROOT/'outputs/live'
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'outputs/mpl'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

plt.rcParams.update({'font.family':['Microsoft YaHei' if any(f.name=='Microsoft YaHei' for f in font_manager.fontManager.ttflist) else 'DejaVu Sans'],
                     'axes.unicode_minus':False,'font.size':10,'text.color':'#15334a',
                     'axes.labelcolor':'#52697b','xtick.color':'#52697b','ytick.color':'#52697b'})
blue,green,orange='#126bb0','#00816a','#ce5b1d'
fig,axes=plt.subplots(3,2,figsize=(13,8.1),gridspec_kw={'height_ratios':[2,1,1]})
fig.subplots_adjust(left=.069,right=.98,top=.82,bottom=.10,hspace=.54,wspace=.18)
fig.text(.06,.932,'走廊多人避障   /   悬停与恢复导航',fontsize=20,weight='bold')
fig.text(.06,.885,'蓝线为无人机实测航迹与速度，橙线为模拟行人位置与最近人机净距。浅色背景标出确认悬停的时段。',fontsize=11)
for j,(case,title) in enumerate([('yield3','三人主动让路  ·  中线起飞'),('center3','三人并排直行  ·  中线起飞后侧移')]):
    paths=sorted(base.glob(case+'-*/metrics.json'),reverse=True)
    path=next(f for f in paths if json.loads(f.read_text())['passed'])
    r=json.loads(path.read_text())
    data=json.loads((path.parent/'trial.json').read_text())
    a,b,c=axes[:,j]
    t=np.array([s['stamp'] for s in data['status']])-data['start']
    speed=[s['speed_mps'] for s in data['status']]
    odom=np.loadtxt(path.parent/'odom.csv',delimiter=',')
    x,y=odom[:,1:3].T
    people=np.array([s[1:] for s in data['actors']])
    times=np.array([s[0] for s in data['actors']])
    drone=np.array([np.interp(times,odom[:,0],u) for u in [x,y]]).T
    gap=np.linalg.norm(drone[:,None,:]-people,axis=2).min(axis=1)-.50
    paused=np.array([s['state']=='paused' for s in data['status']])
    pos=data['status'][np.where(paused)[0][-1]]['pose']
    for ax in a,b,c:
        ax.spines[['top','right']].set_visible(False)
        ax.spines[['bottom','left']].set_color('#cedbe3')
        ax.grid(alpha=.15)
        ax.set_axisbelow(True)
    a.set_title(title,loc='left',weight='bold',fontsize=13,pad=10)
    a.plot(x,y,color=blue,lw=3)
    a.scatter([x[0],x[-1]],[y[0],y[-1]],color=[blue,green],s=45,zorder=4)
    a.scatter(pos['x'],pos['y'],color=green,marker='s',s=58,zorder=5)
    a.text(pos['x']-1.48,pos['y']+.42,'累计悬停 %.2f s'%r['wait_s'],color=green,weight='bold')
    for track in people.transpose(1,0,2):
        a.plot(*track.T,lw=1.8,color=orange,alpha=.8)
        a.scatter(*track[0],color=orange,marker='o',facecolors='none')
        a.scatter(*track[-1],color=orange,marker='s')
    a.set(xlim=(-17.6,-7),ylim=(2.6,7.1),ylabel='Y (m)',xlabel='X (m)')
    for ax in b,c:
        for idx in np.split(np.where(paused)[0],np.where(np.diff(np.where(paused)[0])>1)[0]+1):
            ax.axvspan(t[idx[0]],t[idx[-1]],color='#daefe7')
        ax.set_xlim(0,t[-1]+.25)
    b.plot(t,speed,color=blue,lw=2)
    b.set(ylabel='速度 (m/s)',ylim=(-.08,1.25))
    c.plot(times-data['start'],gap,color=orange,lw=2)
    c.axhline(.5,color='#99362e',ls='--',lw=1)
    c.set(ylabel='净距 (m)',xlabel='仿真时间 (s)',ylim=(0,1.1*gap.max()))
    c.text(.48,.80,'最小净距 %.2f m'%min(v['min_sample_m'] for v in r['actors']),transform=c.transAxes,color=orange)
    fig.text(.07+.49*j,.018,path.parent.name+'    /    '+r['final_state'],fontsize=8,color='#52697b')
fig.savefig(base/'corridor.png',dpi=155)
