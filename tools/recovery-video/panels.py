"""Render the two real drops: unique frames only, spotlight on the robot, ghosts of the fall left behind."""
import subprocess,sys,numpy as np,cv2
from concurrent.futures import ThreadPoolExecutor
D,OUT=sys.argv[1],sys.argv[2]; FPS=30; L=221; FADE=14
W,Y1=524,1110
CFG={ # t0: release, land: touchdown, rate: unique frames per second of file, ghosts: file times, bg split row
 'x':dict(x0=100,src='minicheetah recover-slow motion x axis.mp4',rate=3.0,t0=0.9,land=48.0,end=100,ghosts=[17,27.7,35.7,42.0],late=(80,100),early=(0.5,9)),
 'y':dict(x0=62,src='minicheetah recover-slow motion y axis.mp4',rate=24.0,t0=2.75,land=8.95,end=18,ghosts=[4.9,6.25,7.2,7.95],late=(15,18),early=(2.72,3.25))}
def load(c):
    # sample the middle of every hold
    p=subprocess.run(['ffmpeg','-v','error','-t',str(c['end']+1),'-i',f"{D}/{c['src']}",'-vf',f"crop={W}:{Y1}:{c['x0']}:0",'-f','rawvideo','-pix_fmt','bgr24','-'],capture_output=True).stdout
    return np.frombuffer(p,np.uint8).reshape(-1,Y1,W,3)
def run(n):
    c=CFG[n]; a=load(c); at=lambda t:a[min(len(a)-1,int(round(t*30)))]
    med=lambda r:np.median(np.stack([at(t) for t in np.linspace(*r,9)]),0).astype(np.float32)
    top,bot=med(c['late']),med(c['early'])
    w=np.clip((np.arange(Y1)-560)/80,0,1)[:,None,None].astype(np.float32)
    B=top*(1-w)+bot*w
    # the lamps flicker at the capture rate: bring every frame to the brightness of the plate, region by region
    sm=lambda q:cv2.resize(q,None,fx=.125,fy=.125,interpolation=cv2.INTER_AREA); b8=sm(B)
    def steady(f):
        f8=sm(f.astype(np.float32)); g=np.ones_like(f8)
        for thr in (26,13):
            w8=(np.abs(f8*g-b8).max(2)<thr).astype(np.float32); w8=cv2.erode(w8,np.ones((3,3)))[...,None]+1e-3
            bl=lambda q:cv2.GaussianBlur(q,(0,0),9); g=np.clip(bl(b8*w8)/np.maximum(bl(f8*w8),1),.8,1.25)
        return np.clip(f*cv2.resize(g,(f.shape[1],f.shape[0])),0,255).astype(np.uint8)
    LB=cv2.cvtColor(B.astype(np.uint8),cv2.COLOR_BGR2LAB).astype(np.float32)
    def mask(f):
        e=cv2.cvtColor(f,cv2.COLOR_BGR2LAB).astype(np.float32)-LB; dl=np.abs(e[...,0])
        mat=np.arange(Y1)[:,None]>880; shade=mat&(e[...,0]<0)&(e[...,0]>-48); dl=np.where(shade,0,dl)   # shadow on the mat is not robot
        d=dl*.8+np.abs(e[...,1])*1.5+np.abs(e[...,2])*1.5
        skin=((e[...,1]+LB[...,1]-128>7)&(np.arange(Y1)[:,None]<330)).astype(np.uint8)   # the hand that lets go
        skin=cv2.dilate(cv2.morphologyEx(skin,cv2.MORPH_OPEN,np.ones((5,5),np.uint8)),np.ones((13,13),np.uint8))
        d=cv2.GaussianBlur(d,(0,0),1.0)*(1-skin); m=(d>np.where(mat,24,17)).astype(np.uint8)
        m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8)); m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(15,15)))
        k,lab,st,_=cv2.connectedComponentsWithStats(m)
        if k<2: return m*0
        i=1+int(np.argmax(st[1:,4])); m=(lab==i).astype(np.uint8)
        cs,_=cv2.findContours(m,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_NONE); return m
    # frame schedule in file time: hold, fall one unique frame per output frame, recovery at twice that
    st=1/c['rate']; ts=[c['t0']]*8; t=c['t0']
    while len(ts)<L+FADE: t+=st*(1 if t<c['land'] else 2); ts.append(min(t,c['end']))
    ts=np.array(ts)
    if n=='x': ts=np.floor(ts*3+1e-6)/3+.17   # middle of a 10-frame hold
    G=[]
    for g in c['ghosts']:
        f=steady(at(np.floor(g*3)/3+.17 if n=='x' else g)); m=cv2.GaussianBlur(mask(f).astype(np.float32),(0,0),1.2)
        G.append((g,f.astype(np.float32),m[...,None]))
    # the light follows the robot, averaged over neighbouring frames so it never jumps
    low=lambda i:np.clip(cv2.GaussianBlur(cv2.resize(mask(steady(at(ts[i]))).astype(np.float32),None,fx=.125,fy=.125,interpolation=cv2.INTER_AREA),(0,0),7)*2.4,0,1)
    with ThreadPoolExecutor(8) as ex: raw=np.stack(list(ex.map(low,range(L))))
    k=np.exp(-.5*(np.arange(-9,10)/3.5)**2); k/=k.sum(); pad=np.pad(raw,((9,9),(0,0),(0,0)),'edge')
    SPOT=sum(w_*pad[j:j+L] for j,w_ in enumerate(k)).astype(np.float32)
    def frame(i,ghost=1.0):
        f=steady(at(ts[i]))
        if n=='x' and ts[i]<6: f=f.copy(); f[540:720,:26]=B[540:720,:26].round()   # rest of the editor's logo
        F=f.astype(np.float32); m=mask(f).astype(np.float32); ms=cv2.GaussianBlur(m,(0,0),1.2)[...,None]
        spot=cv2.resize(SPOT[i],(F.shape[1],F.shape[0]))[...,None]; spot=np.maximum(spot,ms)
        grey=F@np.array([.114,.587,.299],np.float32); cool=grey[...,None]*np.array([1.03,.985,.95],np.float32)
        dim=(F*.35+cool*.65)*.60
        o=dim*(1-spot)+F*1.03*spot
        for g,gf,gm in G:
            age=(ts[i]-g)*c['rate']; al=np.clip((age-9)/16,0,1)*.62*ghost
            if al>0:
                t_=gf*.80+np.array([46,24,8],np.float32); k=gm*al*(1-ms); o=o*(1-k)+t_*k
        return np.clip(o,0,255)
    with ThreadPoolExecutor(8) as ex: R=list(ex.map(frame,range(L)))
    # flicker check: brightness of the upper left corner, where the hand is
    for nm,(y0,y1,x0,x1) in dict(corner=(60,180,0,150),curtain=(500,800,60,260),mat=(960,1100,0,524)).items():
        b=np.array([q[y0:y1,x0:x1].mean() for q in R[:L-FADE]]); z=np.abs(b[1:-1]-(b[:-2]+b[2:])/2); print(n,nm,'flicker: mean',round(float(z.mean()),2),'max',round(float(z.max()),2))
    first=[frame(0,0)]*FADE
    for j in range(FADE):
        u=(j+1)/(FADE+1); u=u*u*(3-2*u); R[L-FADE+j]=R[L-FADE+j]*(1-u)+first[j]*u
    np.save(f'{OUT}/p_{n}.npy',np.stack(R).round().astype(np.uint8)); print(n,'landing at out frame',int(np.argmax(ts>=c['land'])),'ghosts mask px',[int(g[2].sum()) for g in G])
    cv2.imwrite(f'{OUT}/chk_{n}.png',np.hstack([cv2.resize(R[i].astype(np.uint8),None,fx=.6,fy=.6,interpolation=cv2.INTER_AREA) for i in (0,60,110,140,165,205)]))
run(sys.argv[3])
