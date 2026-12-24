import sys,subprocess,numpy as np,cv2
D,OUT=sys.argv[1],sys.argv[2]; kind=sys.argv[3]; P={k:np.load(f'{D}/p_{k}.npy',mmap_mode='r') for k in ('x','y','s1','s2')}; L=len(P['x'])
BG=(24,19,15); G=6
if kind=='wide':   W,H=1280,720; R={'x':(0,0,340,720),'y':(346,0,340,720),'s1':(692,0,588,357),'s2':(692,363,588,357)}
else:              W,H=720,980;  R={'x':(0,0,357,756),'y':(363,0,357,756),'s1':(0,762,357,218),'s2':(363,762,357,218)}
name=f'{OUT}/mini-cheetah-recovery'+('' if kind=='wide' else '-mobile')
p=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s',f'{W}x{H}','-r','30','-i','-','-an','-c:v','libx264','-preset','slow','-crf','20' if kind=='wide' else '21','-pix_fmt','yuv420p','-color_primaries','bt709','-color_trc','bt709','-colorspace','bt709','-vf','scale=out_color_matrix=bt709','-movflags','+faststart',name+'.mp4'],stdin=subprocess.PIPE)
def fit(f,w,h):
    s=max(w/f.shape[1],h/f.shape[0]); g=cv2.resize(f,(int(np.ceil(f.shape[1]*s)),int(np.ceil(f.shape[0]*s))),interpolation=cv2.INTER_AREA if s<1 else cv2.INTER_CUBIC)
    a=(g.shape[1]-w)//2; b=(g.shape[0]-h)//2; return g[b:b+h,a:a+w]
C=[]
for i in range(L):
    c=np.full((H,W,3),BG,np.uint8)
    for k,(x,y,w,h) in R.items(): c[y:y+h,x:x+w]=fit(np.asarray(P[k][i]),w,h)
    p.stdin.write(c.tobytes()); C.append(c if i in(0,1,L-2,L-1,188) else None)
p.stdin.close(); p.wait()
cv2.imwrite(name+'-poster.jpg',C[188],[cv2.IMWRITE_JPEG_QUALITY,84])
real=lambda a,b:np.abs(a.astype(int)-b)[:, :686 if kind=='wide' else W][:H if kind=='wide' else 756].mean()
print(kind,'seam last->first',round(real(C[-1],C[0]),2),'normal step',round(real(C[-2],C[-1]),2))
