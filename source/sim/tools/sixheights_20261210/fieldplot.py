import sys; sys.path.insert(0,'/tmp/exp6/scripts')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from cube import bz_axis, bx_side, dip
plt.rcParams['font.family']=['Inter','DejaVu Sans']
h10=np.array([21.3,29.3,37.3,45.3,53.3,61.3])
bz10=np.array([149.5,61.3,30.2,16.9,10.4,6.9]); bx10=np.array([89.0,31.9,15.3,8.5,5.3,3.4])
h8=np.array([21.3,29.3,45.3,61.3]); bz8=np.array([np.nan,61.7,17.6,6.9]); bx8=np.array([77.1,30.8,8.8,3.6])
z=np.linspace(19,66,200)
cz=np.array([bz_axis(v) for v in z]); cx=np.array([abs(bx_side(v,200)) for v in z])
dz=np.array([dip(v)[0] for v in z]); dx=np.array([dip(v)[1] for v in z])
fig,ax=plt.subplots(1,2,figsize=(14.4,5.4))
for a,c,d,m8,m10,t in ((ax[0],cz,dz,bz8,bz10,'Pole pointing at the sensor (Bz)'),(ax[1],cx,dx,bx8,bx10,'Pole sideways (Bx)')):
    a.semilogy(z,c,label='exact cube model'); a.semilogy(z,d,'--',label='point dipole model')
    a.plot(h8,m8,'o',mfc='white',mec='k',ms=9,mew=1.5,label='8 Dec, spinning in place')
    a.plot(h10,m10,'ko',ms=6,label='10 Dec, during the rolling runs')
    a.set_title(t); a.set_xlabel('magnet centre to sensor chip (mm)'); a.set_ylabel('field amplitude (mT)')
    a.grid(True,which='both',alpha=.3)
ax[0].legend(fontsize=9,loc='lower left')
fig.suptitle('Field of the cube magnet above its centre (N52, Br = 1.45 T from the grade, nothing fitted)')
fig.tight_layout(); fig.savefig(sys.argv[1],dpi=100)
