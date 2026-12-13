import json, numpy as np, pandas as pd, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
plt.rcParams['font.family']=['Inter','DejaVu Sans']
R=json.load(open('/tmp/exp6/out/final.json')); hs=list(R)
cm=LinearSegmentedColormap.from_list('c',['#C44E52','#DD8452','#4C72B0']); cols=[cm(i/5) for i in range(6)]
# 8 Dec reference: magnet start from magnet_x
ref={}
for k,fn in (('21.3','21mm'),('45.3','45mm')):
    df=pd.read_csv(f'/home/user/magnetic-sheet-robot/source/data/tracked/20261208_sideview-{fn}_01_robot.csv')
    mx=df.magnet_x_mm.values; i0=np.argmax(np.abs(mx-mx[0])>0.3)
    t=df.t_video_s.values-df.t_video_s.values[i0]+0.3*1/1.5  # 0.3 mm at 1.5 mm/s
    ref[k]=(t,df.x_mm.values-df.x_mm.values[max(i0-5,0)])
fig,ax=plt.subplots(6,1,figsize=(10,12),sharex=True)
for a,h,c in zip(ax,hs,cols):
    z=np.load(f'/tmp/exp6/out/series_{h}.npz'); t,x=z['t'],z['x']
    m=(t>-0.5)&(t<19); x=x-x[np.argmin(np.abs(t))]
    s=np.sign(x[m][np.argmax(np.abs(x[m]))])
    if h in ref:
        tr,xr=ref[h]; sr=np.sign(xr[np.argmax(np.abs(xr))])
        a.plot(tr,xr*sr,c='k',lw=1.2,ls='--',label='8 Dec run, same height')
    a.plot(t[m],x[m]*s,c=c,lw=1.8,label='10 Dec run')
    # magnet nominal
    tm=np.array([0,8,10,18]); xm=np.array([0,12,12,0]); a.plot(tm,xm,c='gray',lw=1,ls=':',label='magnet (12 mm, from the controller)')
    a.text(0.01,0.82,f'{h} mm, {R[h]["Bz"]:.0f} mT',transform=a.transAxes,fontsize=12,fontweight='bold')
    a.set_ylim(-6,21); a.set_ylabel('mm'); a.grid(alpha=.3)
    for sp in ('top','right'): a.spines[sp].set_visible(False)
ax[0].legend(loc='upper right',fontsize=9,frameon=False,ncol=3)
ax[3].legend(loc='upper right',fontsize=9,frameon=False,ncol=3)
ax[-1].set_xlabel('time since the magnet started moving (s)')
fig.suptitle('Robot position along the table during the automatic run (out 2 turns, 2 s pause, back 2 turns)',fontsize=12)
fig.tight_layout(); fig.savefig('/tmp/exp6/out/20261210_six-heights_position.png',dpi=100)
