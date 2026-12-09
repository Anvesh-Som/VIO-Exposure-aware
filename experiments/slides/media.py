import sys,os,subprocess,numpy as np,pandas as pd,cv2
sys.path.insert(0,'/fs/gamma-projects/FFD3D/Junhui/vio_explainer');os.chdir('/fs/gamma-projects/FFD3D/Junhui/vio_explainer')
from lib import Seq,W
S='/fs/gamma-projects/FFD3D/Junhui/vio_slides';O=S+'/media/'
TEAL,OR,GR,INK=(140,127,27),(40,140,242),(150,150,150),(50,45,40)  # BGR
raw=lambda n,k:cv2.imread(f'{W}/data/raw/{n}/left_images/{k:05d}.jpg',0)
J=lambda n,i:cv2.imwrite(O+n,i,[cv2.IMWRITE_JPEG_QUALITY,92])
def frames(n): d=f'{S}/frames/{n}';os.makedirs(d,exist_ok=True);return lambda i,im:cv2.imwrite(f'{d}/{i:04d}.png',im)
# motivation pair: same poster, 0.35 s apart
J('sharp.jpg',cv2.resize(raw('running-hard',627),(800,800),interpolation=cv2.INTER_AREA));J('blur.jpg',cv2.resize(raw('running-hard',634),(800,800),interpolation=cv2.INTER_AREA))
# lamps: photo and predicted smear (gyro + exposure time only)
for i,(n,k,X,Y) in enumerate((('mocap-shake',290,347,208),('mocap-shake2',73,568,245),('mocap-shake2',152,941,340))):
    q=Seq(n);p=cv2.cvtColor(cv2.resize(q.img(k)[Y-32:Y+32,X-32:X+32],(640,640),interpolation=cv2.INTER_CUBIC),cv2.COLOR_GRAY2BGR);J(f'lamp{i}_photo.jpg',p)
    u,v=q.ends(k,np.array([[X+.5,Y+.5]]));f=lambda e:tuple(int(c) for c in (e[0]-[X-32,Y-32])*10);cv2.line(p,f(u),f(v),OR,12,cv2.LINE_AA);J(f'lamp{i}_pred.jpg',p);print(n,k,np.linalg.norm(u-v).round(1))
# shake2: plain video and error circles (radius proportional to the sigma our filter uses)
s=Seq('mocap-shake2');o=pd.read_csv(S+'/rec/mocap-shake2-ours/observations.csv',low_memory=False);ks=[k for k in range(len(s.stamp)) if 10<=s.stamp[k]<18];f1,f2=frames('title'),frames('circles')
for i,k in enumerate(ks):
    im=s.img(k);f1(i,cv2.resize(im,(720,720),interpolation=cv2.INTER_AREA));q=o[(o.time-s.stamp[k]).abs()<1e-4];m=cv2.cvtColor((im*.75).astype(np.uint8),cv2.COLOR_GRAY2BGR)
    for X,Y,L in q[['before_x','before_y','blur_px']].values:
        g=np.sqrt(.36+(.065*L)**2);cv2.circle(m,(int(X),int(Y)),int(round(30*g)),OR if L>6 else (200,190,60),5,cv2.LINE_AA)
    f2(i,cv2.resize(m,(720,720),interpolation=cv2.INTER_AREA))
    if i%16==0:print(i,k,len(q),q.blur_px.median())
# running-easy: aligned on the start only (ground truth exists only in the lab)
n='running-easy';g=np.loadtxt(f'{W}/data/converted/{n}/groundtruth_imu.tum');t=np.loadtxt(f'{W}/data/raw/{n}/left_images/image_timestamps_left.txt')*1e-6;T={}
for m in('base','ours'):
    R=np.loadtxt(f'{S}/rec/{n}-{m}/state.txt');e=R[(R[:,0]<21.9)];Y=np.column_stack([np.interp(e[:,0],g[:,0],g[:,j]) for j in(1,2,3)]);X=e[:,5:8];A,_,B=np.linalg.svd((X-X.mean(0)).T@(Y-Y.mean(0)));Q=A@np.diag([1,1,np.linalg.det(A@B)])@B
    T[m]=(R[:,0],(R[:,5:8]-X.mean(0))@Q+Y.mean(0))
H=640;Wd=1600;f=frames('run')
# full map (horizontal corridor) top right, lab zoom bottom right; map x = world y, map y = world x
full=lambda p:(int(H+60+(p[1]+7)*17.5),int(-5+(p[0]+7)*17.5));lab=lambda p:(int(H+170+(p[1]+5.1)*95),int(292+(p[0]+1.35)*95))
def path(im,tf,P,c,w):
    if len(P)>1:cv2.polylines(im,[np.array([tf(p) for p in P],np.int32)],False,c,w,cv2.LINE_AA)
idx=[k for k in range(0,len(t),5) if t[k]>T['base'][0][0]]
for i,k in enumerate(idx):
    im=np.full((H,Wd,3),255,np.uint8);im[:,:H]=cv2.cvtColor(cv2.resize(raw(n,k),(H,H),interpolation=cv2.INTER_AREA),cv2.COLOR_GRAY2BGR)
    im[262:,H+40:]=244
    for m,c in(('base',GR),('ours',TEAL)):
        a=T[m][0]<=t[k]+1e-3;P=T[m][1][a];path(im,full,P,c,3);cv2.circle(im,full(P[-1]),8,c,-1,cv2.LINE_AA)
    if t[k]>47.15:  # back in the lab
        G=g[(g[:,0]>47.15)&(g[:,0]<=t[k]),1:4]
        for m,c in(('base',GR),('ours',TEAL)):
            a=(T[m][0]>47.15)&(T[m][0]<=t[k]+1e-3);P=T[m][1][a];path(im,lab,P,c,4)
            if len(P):cv2.circle(im,lab(P[-1]),11,c,-1,cv2.LINE_AA)
        path(im,lab,G,OR,4)
        if len(G):cv2.circle(im,lab(G[-1]),11,OR,-1,cv2.LINE_AA)
    f(i,im)
J('run_last.jpg',im);print('run frames',len(idx))
