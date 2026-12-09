import numpy as np
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for s in ('mocap-shake','mocap-shake2'):
    g=np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); Z={a:np.loadtxt(f'{a}-{s}.txt') for a in 'bgtu'}; t=Z['b'][:,0]
    for z in Z.values(): t=np.intersect1d(t,z[:,0])
    t=t[(t>g[0,0]+.01)&(t<g[-1,0]-.01)]; i=np.searchsorted(g[:,0],t); t=t[g[i,0]-g[i-1,0]<=.05]; y=np.column_stack([np.interp(t,g[:,0],g[:,j]) for j in (1,2,3)]); y-=y.mean(0)
    for a,z in Z.items():
        x=z[np.isin(z[:,0],t),5:8]; x=x-x.mean(0); A,S,B=np.linalg.svd(x.T@y); R=A@np.diag([1,1,np.linalg.det(A@B)])@B
        print(s,a,'rmse cm',100*np.sqrt(((x@R-y)**2).sum(1).mean()).round(4),'scale gt/est',((x@R)*y).sum()/(x*x).sum())
