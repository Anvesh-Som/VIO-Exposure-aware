import numpy as np,cv2,matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208';s='running-easy'
g=np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum');d=np.diff(g[:,0]);j=np.where(d>1)[0];print('gt',g[0,0],g[-1,0],'gaps',[(g[i,0],g[i+1,0]) for i in j])
fig,ax=plt.subplots(1,3,figsize=(18,6))
for a,mode in zip(ax,('all','start')):
  for m,c in(('base','gray'),('ours','teal')):
    R=np.loadtxt(f'rec/{s}-{m}/state.txt');t=R[:,0];T=t[(t>g[0,0]+.01)&(t<g[-1,0]-.01)];i=np.searchsorted(g[:,0],T);T=T[g[i,0]-g[i-1,0]<=.05]
    y=np.column_stack([np.interp(T,g[:,0],g[:,k]) for k in(1,2,3)]);x=R[np.isin(t,T),5:8];early=T<g[j[0],0]+.1 if len(j) else T<T[0]+8
    k=np.ones(len(T),bool) if mode=='all' else early
    A,_,B=np.linalg.svd((x[k]-x[k].mean(0)).T@(y[k]-y[k].mean(0)));Q=A@np.diag([1,1,np.linalg.det(A@B)])@B;f=lambda p:(p-x[k].mean(0))@Q+y[k].mean(0)
    e=np.linalg.norm(f(x)-y,axis=1);print(mode,m,'rmse',np.sqrt((e**2).mean()).round(3),'early',e[early].mean().round(3),'late',e[~early].mean().round(3),'final',e[-1].round(3),'late span',T[~early][[0,-1]],'path m',np.linalg.norm(np.diff(R[:,5:8],axis=0),axis=1).sum().round(1))
    P=f(R[:,5:8]);a.plot(P[:,0],P[:,1],c=c,label=m)
  a.plot(g[:,1],g[:,2],'.',c='orange',ms=2);a.axis('equal');a.set_title(mode);a.legend()
plt.savefig('/tmp/claude-19192/s/136234789142/scratchpad/traj.png',dpi=60)
st=np.loadtxt(f'{W}/data/raw/{s}/left_images/image_timestamps_left.txt')*1e-6
I=[cv2.resize(cv2.imread(f'{W}/data/raw/{s}/left_images/{np.abs(st-x).argmin():05d}.jpg',0),(300,300)) for x in np.linspace(st[0]+3,st[-1]-1,18)]
cv2.imwrite('/tmp/claude-19192/s/136234789142/scratchpad/run.jpg',np.vstack([np.hstack(I[i:i+6]) for i in(0,6,12)]))
