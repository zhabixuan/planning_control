import math, glob, os

LW,LF,LR,LB = 2.8,0.96,0.929,1.942
def rot(p,t): 
    c,s=math.cos(t),math.sin(t); return (p[0]*c-p[1]*s, p[0]*s+p[1]*c)
def rect(pose):
    x,y,t=pose; pts=[(-LR,-LB/2),(LW+LF,-LB/2),(LW+LF,LB/2),(-LR,LB/2)]
    return [(x+a,y+b) for a,b in (rot(p,t) for p in pts)]
def seg_pt(px,py,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; L2=dx*dx+dy*dy
    tt=0.0 if L2==0 else max(0,min(1,((px-a[0])*dx+(py-a[1])*dy)/L2))
    return math.hypot(px-(a[0]+tt*dx), py-(a[1]+tt*dy))
def in_poly(x,y,poly):
    inside=False; n=len(poly)
    for i in range(n):
        a,b=poly[i-1],poly[i]
        if (a[1]>y)!=(b[1]>y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]: inside=not inside
    return inside
def poly_dist(A,B):
    # 0 if intersecting, else min vertex-edge distance
    if any(in_poly(p[0],p[1],B) for p in A) or any(in_poly(p[0],p[1],A) for p in B): return 0.0
    best=1e9
    for poly,other in ((A,B),(B,A)):
        n=len(poly)
        for i in range(n):
            p=poly[i]
            for j in range(len(other)):
                best=min(best,seg_pt(p[0],p[1],other[j-1],other[j]))
    return best
def discs(pose):
    x,y,t=pose; c,s=math.cos(t),math.sin(t)
    r=0.5*math.sqrt(4*((LR+LW+LF)/4)**2+LB**2)
    off=[(LW+LF+3*LF-3*LR)/4, (LW+LF-3*LR)/4]  # placeholder, replaced below
    return r,off
# exact formulas from the code
def offsets():
    L=LR+LW+LF
    f=(3*LW+3*LF-LR)/4; r=(LW+LF-3*LR)/4
    rad=0.5*math.sqrt((L/4)**2*4+LB**2)
    return f,r,rad
def read(path):
    v=[float(t) for t in open(path).read().replace(',',' ').split()]
    st=(v[0],v[1],v[2]); go=(v[3],v[4],v[5]); m=int(v[6])
    off=7+m; obs=[]
    for i in range(m):
        n=int(v[7+i]); poly=[(v[off+2*j],v[off+2*j+1]) for j in range(n)]; off+=2*n; obs.append(poly)
    return st,go,obs
f_off,r_off,rad=offsets()
print(f"disc model: r={rad:.4f} m, front offset={f_off:.4f}, rear offset={r_off:.4f}  -> envelope {rad*2:.2f} m wide, {f_off+rad-(r_off-rad):.2f} m long")
print(f"true car: {LB:.3f} m wide, {LR+LW+LF:.3f} m long")
print(f"{'case':>4} {'rect_start':>10} {'rect_goal':>9} | {'disc(r=1.52)':>12} | {'disc r=0.971':>12} | reject")
n_rej_d=0; n_rej_r=0
for k in range(1,21):
    st,go,obs=read(f"datasets/TPCAP2022/cases/Case{k}.csv")
    rs=min(poly_dist(rect(st),o) for o in obs); rg=min(poly_dist(rect(go),o) for o in obs)
    def disc_ok(pose,r):
        x,y,t=pose; c,s=math.cos(t),math.sin(t)
        for off in (r_off,f_off):
            px,py=x+off*c,y+off*s
            for o in obs:
                if in_poly(px,py,o) or min(seg_pt(px,py,o[i-1],o[i]) for i in range(len(o)))<r: return False
        return True
    d152 = "start" if not disc_ok(st,rad) else ("goal" if not disc_ok(go,rad) else "")
    d097 = "start" if not disc_ok(st,0.971) else ("goal" if not disc_ok(go,0.971) else "")
    if d152: n_rej_d+=1
    if rs<0.02 or rg<0.02: n_rej_r+=1
    print(f"{k:>4} {rs:>10.3f} {rg:>9.3f} | {d152 or 'ok':>12} | {d097 or 'ok':>12} |")
print()
print("cases rejected by disc(r=1.52):",n_rej_d,"/20 ; cases where exact rectangle already touches (clearance<0.02 m):",n_rej_r)
