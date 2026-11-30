"""
left_ring_check.py  (PC only)

Fusion report F4: where the car was in the roundabout, from the saved LEFT camera frames.
Fits the dark inner ring of the roundabout island (ellipse, RANSAC) in each frame; the ring's
bottom row is a distance gauge (lower in the image = closer to the island). The scale is
taken from the front camera's offset at s 8.0-8.5; the left camera is not calibrated, so
differences between drives are more reliable than absolute values. Only for this island.

    python tools/checks/left_ring_check.py <output folder for overlays and ring.pkl>
"""
import os,sys,pickle,numpy as np,cv2
A='logs/car A'
DR=[('I','20261130_driveI','20261130_203759'),('J','20261130_driveJ','20261130_204306'),('G','20261120_driveG','20261120_231750'),('F1','20261130_fusionDrive1','20261130_221017'),('F2','20261130_fusionDrive2','20261130_222240'),('F3','20261130_fusionDrive3','20261130_222726'),('F','20261120_driveF','20261120_223328'),('H','20261120_driveH','20261120_234802')]
RL=13.74;rng=np.random.default_rng(0)
cl=cv2.createCLAHE(6,(8,8))
def ring(im):
    h0=205;g=cl.apply(cv2.cvtColor(im[h0:],cv2.COLOR_BGR2GRAY));g=cv2.GaussianBlur(g,(3,3),0)
    bh=cv2.morphologyEx(g,cv2.MORPH_BLACKHAT,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(9,9)))
    m=(bh>22).astype(np.uint8);m[:18]=0;m[:, :45]=0
    ys,xs=np.nonzero(m);P=np.c_[xs,ys].astype(np.float32)
    if len(P)<60: return None
    best=None
    for _ in range(4000):
        q=P[rng.choice(len(P),6,replace=False)]
        try:(cx,cy),(a,b),an=cv2.fitEllipseDirect(q)
        except Exception: continue
        if not(np.isfinite([cx,cy,a,b,an]).all()): continue
        th=np.radians(an);W=np.sqrt((a*np.cos(th))**2+(b*np.sin(th))**2);H=np.sqrt((a*np.sin(th))**2+(b*np.cos(th))**2)
        if not(380<W<640 and 50<H<150 and 180<cx<460 and 30<cy<110 and W/H>3.2): continue
        c,s=np.cos(th),np.sin(th);X=P-[cx,cy];u=(X[:,0]*c+X[:,1]*s)/(a/2);v=(-X[:,0]*s+X[:,1]*c)/(b/2)
        r=np.hypot(u,v);dist=np.abs(r-1)*min(a,b)/2
        inl=dist<1.6
        # angular coverage of the inliers
        ang=np.arctan2(v[inl],u[inl]);cov=len(np.unique(np.floor((ang+np.pi)/(2*np.pi)*48)))
        sc=cov+inl.sum()/400
        if best is None or sc>best[0]: best=(sc,cov,inl.copy())
    if best is None or best[1]<20: return None
    Q=P[best[2]];(cx,cy),(a,b),an=cv2.fitEllipseDirect(Q);th=np.radians(an)
    W=np.sqrt((a*np.cos(th))**2+(b*np.sin(th))**2);H=np.sqrt((a*np.sin(th))**2+(b*np.cos(th))**2)
    return W,H,cx,cy+h0,best[1],((cx,cy+h0),(a,b),an)
R={}
for n,d,f in DR:
    o=np.genfromtxt(f'{A}/{d}/odometry_drive.csv',delimiter=',',names=True,dtype=None,encoding=None);c=np.genfromtxt(f'{A}/{d}/lane_camera.csv',delimiter=',',names=True,dtype=None,encoding=None)
    p=f'{A}/{d}/{f}';T=np.array(sorted(float(x[:-9]) for x in os.listdir(p) if x.endswith('_left.jpg')))
    s=np.interp(T,o['t_epoch'],o['cs_s']);k=[i for i in range(len(T)) if s[i]-o['cs_s'][0]>5 and 7.9<s[i]%RL<9.75 and s[i]-o['cs_s'][0]<11]
    R[n]=[];tiles=[]
    fit=[(float(r['t_epoch']),float(r['mf_d_cm'])) for r in c if str(r['mf_src']) in('YE','E','Y') and abs(r['mf_d_cm'])<6]
    for i in k:
        im=cv2.imread(f'{p}/{T[i]:.3f}_left.jpg');z=ring(im)
        dc=[x for t_,x in fit if abs(t_-T[i])<.12];cam=np.median(dc) if dc else np.nan
        est=np.interp(T[i],o['t_epoch'],o['cs_d_cm']);hh=np.interp(T[i],o['t_epoch'],o['cs_h_deg'])
        R[n].append((s[i]%RL,)+(z[:5] if z else (np.nan,)*5)+(cam,est,hh,T[i]))
        if z:cv2.ellipse(im,z[5],(0,255,0),1)
        tiles.append(cv2.resize(im,(410,205)))
    while len(tiles)%6: tiles.append(np.zeros((205,410,3),np.uint8))
    cv2.imwrite(f'{sys.argv[1]}/ov_{n}.jpg',np.vstack([np.hstack(tiles[j:j+6]) for j in range(0,len(tiles),6)]))
    print('##',n);[print('  s %.2f W %.0f H %.0f cx %.0f cov %.0f | front cam %+.1f est %+.1f h %+.0f'%(r[0],r[1],r[2],r[3],r[5],r[6],r[7],r[8])) for r in R[n]]
pickle.dump(R,open(f'{sys.argv[1]}/ring.pkl','wb'))
X=[];Y=[]
for n,v in R.items():
    for r in v:
        if 8.0<=r[0]<8.5 and np.isfinite(r[6]) and np.isfinite(r[2]): X.append(r[6]);Y.append(r[4]+r[2]/2)
X=np.array(X);Y=np.array(Y)
for _ in range(3):
    p=np.polyfit(X,Y,1);k=abs(Y-np.polyval(p,X))<2.5*np.std(Y-np.polyval(p,X));X,Y=X[k],Y[k]
sl,ic=np.polyfit(X,Y,1);se=np.std(Y-np.polyval(p,X))/np.sqrt(len(X))/np.std(X)
print(f'front cam calibration: bottom y = {ic:.1f} + ({sl:.2f}+-{se:.2f}) px/cm * d, n {len(X)}, resid {np.std(Y-np.polyval([sl,ic],X)):.1f} px')
for K in (2.0,2.7,3.4): pass
bins=np.arange(8.0,9.75,.1)
print('bottom y (px, median per 0.1 m bin)');print('s     '+' '.join(f'{b:5.1f}' for b in bins))
tab={}
for n,v in R.items():
    row=[]
    for b in bins:
        q=[r[4]+r[2]/2 for r in v if b<=r[0]<b+.1 and np.isfinite(r[2])]
        row.append(np.median(q) if q else np.nan)
    tab[n]=row;print(n.ljust(5),' '.join(f'{x:5.0f}' for x in row))
print('offset estimate d (cm) from the left camera, 2.7 px/cm (range 2.0-3.4 -> x1.35 / x0.8):')
for n,row in tab.items(): print(n.ljust(5),' '.join(f'{(x-ic)/2.7:+5.1f}' for x in row))
print('car estimate d:')
for n,v in R.items(): print(n.ljust(5),' '.join(f'{np.mean([r[7] for r in v if b<=r[0]<b+.1]):+5.1f}' if any(b<=r[0]<b+.1 for r in v) else '   na' for b in bins))
