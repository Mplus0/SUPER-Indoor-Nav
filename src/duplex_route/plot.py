"""Plot only flight records which passed independent verification."""
import json
import os
import numpy as np
from .report import records
from .planner import Grid, ROOT

base=ROOT/'outputs/flights'
os.environ.setdefault('MPLCONFIGDIR',str(ROOT/'.cache/mpl'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,
                     'text.color':'#152f46','axes.labelcolor':'#415c72','font.size':10})
rows={r['case']:r for r in records() if r['status']=='OK'}
grid=Grid()
fig,axes=plt.subplots(2,2,figsize=(12,7.6))
for ax,(case,name) in zip(axes.flat,[('rooms','A103 → A102'),('terrace','二楼东梯口 → 露台'),
                                    ('west','西梯上行'),('east','东梯下行')]):
    if case not in rows:
        ax.set_title(name+'   待复核')
        continue
    row=rows[case]
    folder=base/row['trial']
    plan=json.loads((folder/'plan.json').read_text())
    goals=np.array([plan['start']]+[w[:3] for w in plan['waypoints']])
    trace=np.array(json.loads((folder/'result.json').read_text(encoding='utf8'))['trace'])[:,1:]
    x,y,z=grid.index(plan['start'])[::-1]
    if case in ('rooms','terrace'):
        view=grid.cells[z]
        i,j=0,1
    else:
        view=grid.cells[:,:,x]
        i,j=1,2
    a,b=grid.origin[[i,j]]
    ax.imshow(view,origin='lower',extent=[a,a+view.shape[1]*.1,b,b+view.shape[0]*.1],
              cmap=ListedColormap(['#d6e0e7','#f8fafb','#536578']),vmin=0,vmax=2,interpolation='nearest')
    ax.plot(trace[:,i],trace[:,j],color='#007b79',lw=2.5)
    ax.scatter(goals[1:,i],goals[1:,j],s=30,color='#e97c20',edgecolor='white',zorder=4)
    ax.scatter(*goals[0,[i,j]],marker='s',s=45,color='#16284f',zorder=4)
    for method,k in ((ax.set_xlim,i),(ax.set_ylim,j)):
        method(goals[:,k].min()-1.4,goals[:,k].max()+1.4)
    ax.set_xlabel('XYZ'[i]+' (m)')
    ax.set_ylabel('XYZ'[j]+' (m)')
    ax.set_title(name+'    |    最小净空 %.3f m'%row['min_clearance_m'],loc='left',fontsize=12)
    ax.set_aspect('auto')
    for spine in ax.spines.values():
        spine.set_visible(False)
fig.suptitle('致艺楼双层仿真   /   自动搜索路径与实际航迹',fontsize=17,fontweight='bold')
fig.text(.5,.928,'深蓝方块为起点    橙点为自动生成的子目标    青线为仿真里程计航迹    灰色为未知或占据区域',ha='center')
fig.text(.5,.015,'各图为独立飞行。上排为起点高度平面投影，下排为楼梯纵向投影。坐标轴比例不同。',ha='center')
fig.tight_layout(rect=[.015,.04,.985,.91],h_pad=2)
fig.savefig(base/'routes.png',dpi=135)
