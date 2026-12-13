import numpy as np, pandas as pd
d='/tmp/exp6/raw/'
hs=['21.3','29.3','37.3','45.3','53.3','61.3']
prev=0
for h in hs:
    df=pd.read_csv(d+f'field_{h}.csv',skiprows=7)
    seg=df.iloc[prev:]; prev=len(df)
    B=seg[['Bx[mT]','By[mT]','Bz[mT]']].values
    # moving activity: where field changes
    from scipy.ndimage import median_filter
    Bs=median_filter(B,size=(15,1))
    amp=(np.percentile(Bs,99.9,axis=0)-np.percentile(Bs,0.1,axis=0))/2
    mag=np.linalg.norm(Bs,axis=1)
    act=np.abs(np.gradient(Bs[:,2]))>0.02
    idx=np.where(act)[0]
    print(h, len(seg), 'amp x,y,z',amp.round(1),'max|B|',mag.max().round(1),'max Bz',Bs[:,2].max().round(1),'min Bz',Bs[:,2].min().round(1),'active span',idx[0],idx[-1], (idx[-1]-idx[0]))
