import sys,os,numpy as np,cv2
sys.path.insert(0,'/fs/gamma-projects/FFD3D/Junhui/vio_explainer');os.chdir('/fs/gamma-projects/FFD3D/Junhui/vio_explainer')
from lib import Seq
C=[]
for n in('mocap-shake','mocap-shake2'):
    s=Seq(n);w=np.linalg.norm([np.interp(s.stamp,s.imu[:,0],s.imu[:,j]) for j in(1,2,3)],axis=0);L=w*s.exp*748
    for k in np.argsort(-L):
        if L[k]<7 or s.stamp[k]<4:continue
        im=s.img(k);m=(im>225).astype(np.uint8);c,lab,st,ce=cv2.connectedComponentsWithStats(m)
        for i in range(1,c):
            x,y,a,b,ar=st[i]
            if not(25<ar<500 and max(a,b)<45 and 70<ce[i][0]<954 and 70<ce[i][1]<954):continue
            X,Y=int(ce[i][0]),int(ce[i][1]);p=im[Y-32:Y+32,X-32:X+32]
            ring=np.r_[p[0],p[-1],p[:,0],p[:,-1]]
            if ring.max()>110:continue
            u,v=s.ends(k,np.array([ce[i]]));C.append((ar/L[k],n,k,X,Y,L[k],p,(u[0]-[X-32,Y-32]),(v[0]-[X-32,Y-32])))
print(len(C));C.sort(key=lambda q:q[0]);I=[]
for q in C[:40]:
    z=4;p=cv2.cvtColor(cv2.resize(q[6],(64*z,64*z),interpolation=cv2.INTER_CUBIC),cv2.COLOR_GRAY2BGR);d=p.copy();o=np.array([0,-0]);cv2.line(d,tuple(int(a) for a in q[7]*z),tuple(int(a) for a in q[8]*z),(40,140,242),3,cv2.LINE_AA);cv2.putText(d,f'{q[1][-6:]} {q[2]} {q[3]} {q[4]} {q[5]:.0f}',(3,14),0,.42,(0,255,255),1);I.append(np.vstack([p,d])[:, :])
while len(I)%8:I.append(I[0]*0)
cv2.imwrite('/tmp/claude-19192/s/136234789142/scratchpad/l.jpg',cv2.resize(np.vstack([np.hstack(I[i:i+8]) for i in range(0,min(24,len(I)),8)]),None,fx=.9,fy=.9))
