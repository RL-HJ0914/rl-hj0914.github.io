import subprocess,sys,numpy as np,cv2
D,OUT=sys.argv[1],sys.argv[2]; L=221; w,h,x0,y0=470,288,405,196
p=subprocess.run(['ffmpeg','-v','error','-i',f'{D}/14700 pt no gravity high angle.mp4','-vf',f'crop={w}:{h}:{x0}:{y0}','-f','rawvideo','-pix_fmt','bgr24','-'],capture_output=True).stdout
a=np.frombuffer(p,np.uint8).reshape(-1,h,w,3)
g=np.stack([cv2.cvtColor(f,cv2.COLOR_BGR2GRAY) for f in a]).astype(int)[:, :150]
d=(abs(np.diff(g,axis=0))>25).mean((1,2)); quiet=np.convolve(d,np.ones(8)/8,'full')[:len(d)]
cuts=[i+1 for i in range(9,len(d)) if d[i]>.004 and quiet[i-1]<.0012]; print('cuts',cuts,[round(c/30,2) for c in cuts])
np.save(OUT+'/sim_cuts.npy',cuts)
def drop(i,n): c=cuts[i]; e=cuts[i+1]-1; return [a[min(c+k,e-1)] for k in range(n)]
n=(74,74,73)
for name,ids in (('s1',(1,2,3)),('s2',(5,7,8))):
    R=[f for i,m in zip(ids,n) for f in drop(i,m)]
    o=[]
    for f in R:
        F=f.astype(np.float32); y=(F@np.array([.114,.587,.299],np.float32))[...,None]; o.append(np.clip((F*.55+y*np.array([1.06,.99,.93],np.float32)*.45)*.86,0,255))
    np.save(f'{OUT}/p_{name}.npy',np.stack(o).round().astype(np.uint8))
    cv2.imwrite(f'{OUT}/chk_{name}.png',np.vstack([np.hstack([o[j*74+k].astype(np.uint8)[::1] for k in (0,8,16,28,66)]) for j in range(3)]))
