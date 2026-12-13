import json, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
plt.rcParams['font.family']=['Inter','DejaVu Sans']
R=json.load(open('/tmp/exp6/out/final.json')); hs=list(R)
cm=LinearSegmentedColormap.from_list('c',['#C44E52','#DD8452','#4C72B0']); cols=[cm(i/5) for i in range(6)]
x=np.arange(6)
fig,(a1,a2)=plt.subplots(2,1,figsize=(9.6,11),gridspec_kw=dict(height_ratios=[1,1.5]))
bz=[R[h]['Bz'] for h in hs]
a1.bar(x,bz,color=cols,width=.62)
for i,v in enumerate(bz): a1.text(i,v+3,f'{v:.0f} mT',ha='center',fontweight='bold',fontsize=13)
a1.axhline(18.5,ls=':',c='k'); a1.set_ylim(0,175); a1.set_ylabel('mT',fontsize=13)
a1.set_title('1. Field at the robot (measured with the sensor, 10 Dec)\n    dotted line: 18.5 mT, the field Hu et al. used',loc='left',fontsize=15)
a1.set_xticks(x,[f'{h} mm' for h in hs],fontsize=13)
for s in ('top','right'): a1.spines[s].set_visible(False); a2.spines[s].set_visible(False)
out=[R[h]['out'] for h in hs]
a2.bar(x,out,color=cols,width=.62,label='robot travel, one way (video)')
a2.axhline(12,ls='--',c='gray',lw=2,label='magnet slides 12 mm')
for i,h in enumerate(hs):
    r=R[h]; a2.text(i,r['out']/2,f"{r['out']:.1f} mm\n{r['ratio']}%\nof magnet\n\n{r['n_hops']} hops\n(whole run)",ha='center',va='center',color='white',fontweight='bold',fontsize=11.5)
a2.set_ylim(0,23); a2.set_ylabel('mm',fontsize=13); a2.legend(loc='upper right',frameon=False,fontsize=11)
a2.set_title('2. How far the robot moved (2 cube turns, one way)',loc='left',fontsize=15)
a2.set_xticks(x,[f'{h} mm' for h in hs],fontsize=13); a2.set_xlabel('magnet height (cube centre to table top)',fontsize=13)
fig.text(0.08,0.012,'Every run moved the robot further than the magnet slid. The weaker the field, the more of the motion\ncame in sudden hops: 24 to 35% of the path up to 37.3 mm, about half or more from 45.3 mm on.',fontsize=11.5,style='italic')
fig.tight_layout(rect=(0,0.05,1,1)); fig.savefig('/tmp/exp6/out/20261210_six-heights_graph.png',dpi=100)
