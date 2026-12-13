import sys, json, numpy as np, cv2
h=sys.argv[1]; vid=f'/tmp/exp6/vid/v{h}.mp4'
R={'21.3':(672,587),'29.3':(674,509),'37.3':(637,440),'45.3':(631,363),'53.3':(627,427),'61.3':(626,491)}
rx,ry=R[h]
cap=cv2.VideoCapture(vid); fr=[]
while True:
    ok,f=cap.read()
    if not ok: break
    fr.append(cv2.cvtColor(f,cv2.COLOR_BGR2GRAY).astype(np.float32))
fps=cap.get(cv2.CAP_PROP_FPS)
g0=fr[0]
# template: ruler tick band above the robot
ty0,ty1=ry-60,ry-12; tx0,tx1=rx-330,rx+330
tpl=g0[ty0:ty1,tx0:tx1]
M=40
dx=[];dy=[];sc=[]
for g in fr:
    win=g[ty0-M:ty1+M,tx0-M:tx1+M]
    r=cv2.matchTemplate(win,tpl,cv2.TM_CCOEFF_NORMED)
    _,s,_,loc=cv2.minMaxLoc(r)
    # subpixel x
    x,y=loc
    if 0<x<r.shape[1]-1:
        a,b,c=r[y,x-1],r[y,x],r[y,x+1]; x=x+0.5*(a-c)/(a-2*b+c)
    dx.append(x-M); dy.append(y-M); sc.append(s)
dx=np.array(dx); dy=np.array(dy)
# px per mm from tick periodicity in the tick band of frame 0
row=g0[ry-30:ry-14, rx-400:rx+400].mean(axis=0); row=row-row.mean()
F=np.abs(np.fft.rfft(row*np.hanning(len(row)))); fq=np.fft.rfftfreq(len(row))
k=np.argmax(F[(fq>1/14)&(fq<1/5)]); fsel=fq[(fq>1/14)&(fq<1/5)]
# refine with parabolic
pxmm=1/fsel[k]
# strip
xs0,xs1=rx-450,rx+450
S=[]
for g,ddx,ddy in zip(fr,dx,dy):
    Mt=np.float32([[1,0,-ddx],[0,1,-ddy]])
    gg=cv2.warpAffine(g,Mt,(g.shape[1],g.shape[0]),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
    S.append(gg[ry-7:ry+6, xs0:xs1].min(axis=0))
S=np.array(S)
bg=np.median(S,axis=0)
D=np.clip(bg-S,0,None)
D=cv2.GaussianBlur(D,(7,3),0)
# follow
pos=[]; p=rx-xs0
for t in range(len(D)):
    lo,hi=max(0,int(p)-25),min(D.shape[1],int(p)+26)
    seg=D[t,lo:hi]; j=lo+np.argmax(seg)
    if seg.max()>8:
        w=D[t,max(0,j-5):j+6]; xx=np.arange(max(0,j-5),max(0,j-5)+len(w)); p=(w*xx).sum()/w.sum()
    pos.append(p)
pos=np.array(pos)
mm=(pos-pos[0])/pxmm
np.savez(f'/tmp/exp6/out/track_{h}.npz',D=D,S=S,pos=pos,mm=mm,fps=fps,pxmm=pxmm,dx=dx,dy=dy,sc=sc,xs0=xs0)
print(h,'frames',len(fr),'fps',round(fps,2),'px/mm',round(pxmm,2),'minscore',round(min(sc),2),'drift x',round(dx.min(),1),round(dx.max(),1),'max travel',round(mm.max(),2),round(mm.min(),2),'end',round(mm[-1],2))
