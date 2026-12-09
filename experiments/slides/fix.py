s=open('media.py').read()
a=s.index('# predicted streaks on the dot board');b=s.index('# shake2: plain video')
s=s[:a]+'''# lamps: photo and predicted smear (gyro + exposure time only)
for i,(n,k,X,Y) in enumerate((('mocap-shake',290,347,208),('mocap-shake2',73,568,245),('mocap-shake2',152,941,340))):
    q=Seq(n);p=cv2.cvtColor(cv2.resize(q.img(k)[Y-32:Y+32,X-32:X+32],(640,640),interpolation=cv2.INTER_CUBIC),cv2.COLOR_GRAY2BGR);J(f'lamp{i}_photo.jpg',p)
    u,v=q.ends(k,np.array([[X+.5,Y+.5]]));f=lambda e:tuple(int(c) for c in (e[0]-[X-32,Y-32])*10);cv2.line(p,f(u),f(v),OR,12,cv2.LINE_AA);J(f'lamp{i}_pred.jpg',p);print(n,k,np.linalg.norm(u-v).round(1))
'''+s[b:]
s=s.replace('17*g','30*g').replace(',4,cv2.LINE_AA)\n    f2',',5,cv2.LINE_AA)\n    f2')
s=s.replace('int(95+(p[0]+7)*9.5*1.84)','int(-5+(p[0]+7)*17.5)').replace('(int(H+60+(p[1]+6.2)*44),int(300+(p[0]+3.6)*44))','(int(H+170+(p[1]+5.1)*95),int(292+(p[0]+1.35)*95))')
s=s.replace("    for m,c in(('base',GR),('ours',TEAL)):\n        a=T[m][0]<=t[k]","    im[262:,H+40:]=244\n    for m,c in(('base',GR),('ours',TEAL)):\n        a=T[m][0]<=t[k]",1).replace("ov=im[285:H];","")
open('media.py','w').write(s)
