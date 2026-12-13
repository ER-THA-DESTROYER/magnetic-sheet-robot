import numpy as np, pandas as pd, json
from scipy.signal import medfilt
SC={'21.3':8.205,'29.3':8.30,'37.3':8.377,'45.3':8.368,'53.3':8.14,'61.3':8.25}
BZ={'21.3':149.5,'29.3':61.3,'37.3':30.2,'45.3':16.9,'53.3':10.4,'61.3':6.9}
def hops(x,fps,thr=0.6,lag=2):
    d=x[lag:]-x[:-lag]; big=np.abs(d)>thr
    # events: contiguous runs
    ev=[];i=0
    while i<len(d):
        if big[i]:
            j=i
            while j+1<len(d) and big[j+1]: j+=1
            ev.append(x[min(j+lag,len(x)-1)]-x[i]); i=j+1
        else: i+=1
    return np.array(ev)
def plateau(x):
    k=np.argmax(np.abs(x)); s=np.sign(x[k]); pk=x[k]
    near=np.abs(x-pk)<0.35
    # longest run of near containing/close to k
    runs=[];i=0
    while i<len(near):
        if near[i]:
            j=i
            while j+1<len(near) and near[j+1]: j+=1
            runs.append((j-i,i,j)); i=j+1
        else: i+=1
    L,i,j=max(runs); return i,j
out={}
for h in SC:
    z=np.load(f'/tmp/exp6/out/track_{h}.npz'); fps=float(z['fps'])
    x=(z['pos']-z['pos'][0])/SC[h]; x=medfilt(x,5)
    i,j=plateau(x); mid=(i+j)/2/fps; t0=mid-9.0
    t=np.arange(len(x))/fps-t0
    ev=hops(x,fps)
    m=(t>=0)&(t<=18.5)
    xr=x[m]; k=np.argmax(np.abs(xr))
    outt=abs(xr[k]-xr[0]); back=abs(xr[k]-xr[-1]); end=xr[-1]-xr[0]
    d=np.diff(xr); path=np.abs(d).sum()
    dir_out=np.sign(xr[k]-xr[0])
    # backward motion during the outgoing leg
    seg=np.diff(xr[:k+1]); backward=np.abs(seg[np.sign(seg)==-dir_out]).sum()
    out[h]=dict(Bz=BZ[h],pxmm=SC[h],t0=round(t0,3),plateau_s=round((j-i)/fps,2),out=round(outt,1),back=round(back,1),end=round(end,1),
        per_turn=round(outt/2,1),ratio=round(outt/12*100),n_hops=int(len(ev)),max_hop=round(np.abs(ev).max(),1) if len(ev) else 0,
        hop_share=round(np.abs(ev).sum()/path,2) if len(ev) else 0, path=round(path,1), backward_out=round(backward,1))
    np.savez(f'/tmp/exp6/out/series_{h}.npz',t=t,x=x)
    print(h,out[h])
# 8 Dec
for c,fn in (('21.3 (8 Dec)','21mm'),('45.3 (8 Dec)','45mm')):
    df=pd.read_csv(f'/home/user/magnetic-sheet-robot/source/data/tracked/20261208_sideview-{fn}_01_robot.csv')
    x=medfilt(df.x_mm.values,5); ev=hops(x,30); d=np.diff(x)
    print(c,'n_hops',len(ev),'max',np.abs(ev).max() if len(ev) else 0,'path',np.abs(d).sum().round(1), 'dur',df.t_video_s.iloc[-1])
json.dump(out,open('/tmp/exp6/out/final.json','w'),indent=1)
