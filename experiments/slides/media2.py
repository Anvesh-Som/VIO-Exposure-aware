import sys,os,json,numpy as np,pandas as pd,cv2
sys.path.insert(0,'/fs/gamma-projects/FFD3D/Junhui/vio_explainer');os.chdir('/fs/gamma-projects/FFD3D/Junhui/vio_explainer')
from lib import Seq
S='/fs/gamma-projects/FFD3D/Junhui/vio_slides';O=S+'/media/';TEAL,OR=(170,160,40),(40,140,242)
J=lambda n,i:cv2.imwrite(O+n,i,[cv2.IMWRITE_JPEG_QUALITY,93])
h=Seq('mocap-shake');o=pd.read_csv(S+'/rec/mocap-shake-ours/observations.csv',low_memory=False);k=224;t=h.stamp[k]
at=lambda j:o[(o.time-h.stamp[j]).abs()<1e-4].set_index('feature_id')
x,y,r=560,10,420;z=2.5;now=at(k);T=lambda p:tuple(int(v) for v in np.round((np.asarray(p)-[x,y])*z));n=int(r*z)
crop=lambda j:cv2.cvtColor(cv2.resize(h.img(j)[y:y+r,x:x+r],(n,n),interpolation=cv2.INTER_CUBIC),cv2.COLOR_GRAY2BGR)
for i,j in enumerate((k-2,k-1,k)):J(f'fig_frame{i}.jpg',crop(j))
H=[at(j) for j in range(k-4,k+1)];im=(crop(k)*.8).astype(np.uint8)
for f in now.index:
    P=[q.loc[f,['before_x','before_y']].values.astype(float) for q in H if f in q.index]
    cv2.polylines(im,[np.array([T(p) for p in P],np.int32)],False,(220,210,90),6,cv2.LINE_AA);cv2.circle(im,T(P[-1]),13,(220,210,90),-1,cv2.LINE_AA)
J('fig_tracks.jpg',im);p=now[['before_x','before_y']].values;a,b=h.ends(k,p);im=(crop(k)*.8).astype(np.uint8)
for u,v in zip(a,b):cv2.line(im,T(u),T(v),OR,13,cv2.LINE_AA)
J('fig_smear.jpg',im);im=(crop(k)*.8).astype(np.uint8)
for q,L in zip(p,now.blur_px):cv2.circle(im,T(q),int(45*np.sqrt(.36+(.065*L)**2)),OR,7,cv2.LINE_AA);cv2.circle(im,T(q),7,OR,-1,cv2.LINE_AA)
J('fig_circles.jpg',im);m=(p[:,0]>x)&(p[:,0]<x+r)&(p[:,1]>y)&(p[:,1]<y+r);print('in crop',m.sum(),'smear',now.blur_px[m].round(1).tolist())
c=(h.imu[:,0]>t-.125)&(h.imu[:,0]<t+.125);json.dump(dict(t=((h.imu[c,0]-t)*1e3).round(2).tolist(),w=(h.imu[c,1:4]*57.3).round(1).tolist(),e=[[float((h.stamp[j]-t)*1e3),float(h.exp[j]*1e3)] for j in range(k-2,k+3)]),open(O+'gyro.json','w'))
cv2.imwrite('/tmp/claude-19192/s/136234789142/scratchpad/f.jpg',np.hstack([cv2.resize(cv2.imread(O+q),(420,420)) for q in('fig_frame0.jpg','fig_tracks.jpg','fig_smear.jpg','fig_circles.jpg')]))
B=[0,3,6,12,99];os.chdir(S)
for s in('mocap-shake','mocap-shake2','running-easy'):
    q=pd.read_csv(f'rec/{s}-base/observations.csv',low_memory=False);u=pd.read_csv(f'rec/{s}-base/msckf_observations.csv')
    for d in(q,u):d['q']=(d.time*1e4).round().astype(int)
    u=u.merge(q[['q','feature_id','blur_px']],on=['q','feature_id'],how='left');u=u[u.blur_px.notna()&((u.time<22)|(s=='running-easy'))];R=[]
    for c0,c1 in zip(B,B[1:]):
        g=u[(u.blur_px>=c0)&(u.blur_px<c1)];v=np.r_[g.raw_residual_x,g.raw_residual_y];R.append((round(1.4826*np.median(np.abs(v-np.median(v))),3),len(g)))
    print(s,R)
