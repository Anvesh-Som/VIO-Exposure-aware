import sys,numpy as np; sys.path.insert(0,'..')
from loo_gate import read
W='/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for s in ('mocap-shake','mocap-shake2'):
    g=np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum')
    for a in 'bt':
        U=read(f'{a}-{s}.gate'); T=[];
        for u in U:
            c=u['clones'][np.argsort(u['clones'][:,0])]; o,n=c[0],c[-1]; d=n[6:9]-o[6:9]; D=np.linalg.norm(d); J=np.zeros(len(u['P'])); J[int(n[1])+3:int(n[1])+6]=d/D; J[int(o[1])+3:int(o[1])+6]=-d/D
            T.append((o[0],n[0],D,np.sqrt(J@u['P']@J)))
        T=np.array(T); gap=np.array([np.diff(g[max(np.searchsorted(g[:,0],x)-3,0):np.searchsorted(g[:,0],y)+3,0]).max() for x,y in T[:,:2]]); T=T[(gap<.05)&(T[:,0]>g[0,0]+.1)&(T[:,1]<min(21,g[-1,0]-.1))]
        I=lambda t:np.column_stack([np.interp(t,g[:,0],g[:,j]) for j in (1,2,3)])
        best=[]
        for h in np.arange(-.05,.0501,.001):
            G=np.linalg.norm(I(T[:,1]+h)-I(T[:,0]+h),axis=1); m=G>.03; e=T[m,2]-G[m]; best.append((np.median(abs(e))*1e3,h,np.median(abs(e)/T[m,3])/.674,(abs(e)/T[m,3]>3).mean(),np.median(T[m,3])*1e3))
        print(s,a,len(T),'h=0',np.round(best[50],3),'best',np.round(min(best),4))
