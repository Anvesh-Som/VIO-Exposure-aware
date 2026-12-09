import numpy as np,pandas as pd
B=[0,1,3,6,12,20,99]
for s in('mocap-shake','mocap-shake2','running-easy'):
  for m in('base','ours'):
    o=pd.read_csv(f'rec/{s}-{m}/observations.csv',low_memory=False);u=pd.read_csv(f'rec/{s}-{m}/msckf_observations.csv')
    for d in(o,u):d['q']=(d.time*1e4).round().astype(int)
    u=u.merge(o[['q','feature_id','blur_px']],on=['q','feature_id'],how='left');u=u[u.blur_px.notna()]
    if s!='running-easy':u=u[u.time<22]
    r=[]
    for a,b in zip(B,B[1:]):
        x=u[(u.blur_px>=a)&(u.blur_px<b)];v=np.r_[x.raw_residual_x,x.raw_residual_y];r.append((round(1.4826*np.median(np.abs(v-np.median(v))),2),len(x),round(x.blur_px.median(),1)))
    print(s,m,r)
