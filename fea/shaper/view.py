"""Numbers and shapes for the shaper view: mode shapes of the four-corner machine and what Klipper would measure."""
from machine import *; from klip import *
POSES=[(51.,51.,0.),(117.,117.,0.),(176.,176.,0.)]; OUT=str(W/'view.json')
import fast_simplification as fs, base64, json, trimesh
b=Machine(POSES); COL=dict(base=0,tower=0,arm=0,mid=0,hub=0,panel=3,gantry=1,beamL=2,beamU=2,brktL=2,brktU=2,plugL=2,plugU=2,r9cL=2,r9cU=2,low=4,up=4,spider=5,tie=5,tab=1,r9hN=1,r9hE=1,r12N=5,r12E=5,r12D=5)
BUD=dict(base=620,tower=560,arm=170,mid=170,hub=260,gantry=520,beam=130,brkt=60,plug=40,low=420,up=260,spider=160,tie=50,tab=30,rail9c=8,rail9h=8,rail12=8)
simp={}
for n,r in b.R.items():
    if n=='panel': continue
    X=r['X']; T=r['tri']; k=BUD.get(n,100)*2*3; P,F_=fs.simplify(X.astype(np.float32),T.astype(np.int32),target_count=max(12,k)) if len(T)>k else (X,T); i=cKDTree(X).query(P)[1]; simp[n]=(P,F_,i)
print({n:(len(p),len(f)) for n,(p,f,_) in simp.items()})
e_=lambda a:base64.b64encode(np.ascontiguousarray(a.astype(np.uint16)).tobytes()).decode()
def boxm(c,s): m=trimesh.creation.box(s); return m.vertices+c,m.faces
RB=dict(hot=((26,26,60),4),mX=((42,42,40),1),mY=((42,42,40),1),ext=((90,42,45),0),c9hN=((30,8,20),2),c9hE=((8,30,20),2),c9cL=((20,29,8),4),c9cU=((29,20,8),4))
out={'poses':[]}
def creases(X,F_,deg=32):
    """Edges where the surface turns sharply, so parts read as CAD."""
    _,w=np.unique(X.round(4),axis=0,return_inverse=True); G=w.ravel()[F_]; n=np.cross(X[F_[:,1]]-X[F_[:,0]],X[F_[:,2]]-X[F_[:,0]]); L=np.linalg.norm(n,axis=1); n/=np.maximum(L,1e-12)[:,None]
    E=np.concatenate([F_[:,[0,1]],F_[:,[1,2]],F_[:,[2,0]]]); g=np.sort(np.concatenate([G[:,[0,1]],G[:,[1,2]],G[:,[2,0]]]),1); t=np.tile(np.arange(len(F_)),3); o=np.lexsort(g.T[::-1]); g,E,t=g[o],E[o],t[o]
    same=(g[1:]==g[:-1]).all(1); i=np.flatnonzero(same); return E[i[(np.einsum('ij,ij->i',n[t[i]],n[t[i+1]])<np.cos(np.radians(deg)))&(L[t[i]]>1e-6)&(L[t[i+1]]>1e-6)]]
for P,label in (((51.,51.,0.),'Center'),((117.,117.,0.),'Middle'),((176.,176.,0.),'Corner')):
    m=b.solve(P); pts=[];tri=[];grp=[];rows=[];nv=0
    r=m.adxl(); wX=(r[0]@m.V)*m.V[m.off['sX',0]]*KM/m.w**2; wY=(r[1]@m.V)*m.V[m.off['sY',0]]*KM/m.w**2; w=np.abs(wX)+np.abs(wY); near=[]
    for t in np.argsort(-w*(m.f<130)):
        if all(abs(m.f[t]-m.f[u])>1.2 for u in near): near.append(t)
        if len(near)==6: break
    near=sorted(near,key=lambda t:m.f[t]); U=m.V[:,near]
    def add(X,F_,D,g):
        global nv
        pts.append(X); tri.append(F_+nv); grp.append(np.full(len(X),g)); rows.append(D); nv+=len(X)
    for q in range(4):
        Q=Rz(90*q)
        for k,(f,R_,t) in m.pl.items():
            if k=='panel': continue
            X,F_,i=simp[f]; rr=m.R[f]; o=m.off[k,q]; n=len(rr['k']); Ph=rr['Phi'].reshape(len(rr['X']),3,n)[i]; D=np.einsum('vcn,nm->vcm',Ph,U[o:o+n]); T=Q@R_; F2=F_ if np.linalg.det(R_)>0 else F_[:,::-1]
            add((X@R_.T+t)@Q.T,F2,np.einsum('dc,vcm->vdm',T,D),COL[k])
        for k,(s,g) in RB.items():
            c,_=m.rg[k]; X,F_=boxm(c,s); X=X@Q.T; o=m.off[k,q]; u=U[o:o+3]; w_=U[o+3:o+6]; L=X-Q@c; add(X,F_,u[None]+np.stack([np.cross(w_[:,j],L) for j in range(len(near))],2),g)
    X,F_,i=simp['hub']; rr=m.R['hub']; o=m.off['hub',0]; add(X,F_,np.einsum('vcn,nm->vcm',rr['Phi'].reshape(len(rr['X']),3,-1)[i],U[o:o+len(rr['k'])]),0)
    X,F_,i=simp['spider']; rr=m.R['spider']; o=m.off['spider',0]; add(X,F_,np.einsum('vcn,nm->vcm',rr['Phi'].reshape(len(rr['X']),3,-1)[i],U[o:o+len(rr['k'])]),5)
    X,F_=boxm(np.array([0,0,6.]),(257,257,8)); o=m.off['bed',0]; u=U[o:o+3]; w_=U[o+3:o+6]; add(X,F_,u[None]+np.stack([np.cross(w_[:,j],X) for j in range(len(near))],2),5)
    X=np.concatenate(pts); F_=np.concatenate(tri); assert len(X)<65536; out.setdefault('t',e_(F_)); out.setdefault('e',e_(creases(X,F_))); D=np.concatenate(rows); G=np.concatenate(grp); D=D/np.abs(D).max((0,1))
    e=lambda a,t:base64.b64encode(np.ascontiguousarray(a.astype(t)).tobytes()).decode(); mm=[]
    for j,t in enumerate(near):
        en=m.energy(m.V[:,t]); grpE={}
        for k,x in en.items():
            g=('Arms' if any(s in k for s in('beam','brkt','plug','r9c')) and 'c9' not in k else 'Carriages' if 'c9' in k or 'c12' in k else 'Toolhead' if k in('low','up','low-up','hot-low') else 'L-gantry' if 'gantry' in k or k in('tab','r9hN','r9hE') else 'Belts and motors' if 'belt' in k or 'motor' in k else 'Feet' if 'gnd' in k else 'Bed' if 'spider' in k or 'bed' in k or 'deck' in k else 'Frame'); grpE[g]=grpE.get(g,0)+float(x)
        mm.append(dict(hz=round(float(m.f[t]),1),wx=round(float(abs(wX[t])),3),wy=round(float(abs(wY[t])),3),flex={k:round(100*x) for k,x in sorted(grpE.items(),key=lambda z:-z[1])[:4]}))
    fr={}
    for ax,i in(('x',0),('y',1)):
        H=m.frf(r[i],ax.upper(),0,F); B,a=pick(H); s=F<=150; fr[ax]=dict(f=[float(v) for v in F[s][::2]],a=[round(float(v),2) for v in np.abs(H)[s][::2]],pick=B.name,hz=round(float(B.freq),1),all={k:[round(float(v[0]),1),round(float(v[1]),1),round(float(v[3])/100)*100] for k,v in a.items()})
    K=m.K+1e-9*np.eye(m.n); cf=la.cho_factor(K); u=la.cho_solve(cf,m.nozzle()[:2].T); soft=[round(float(m.nozzle()[i]@u[:,i])*1e3) for i in(0,1)]; push=[{k:round(float(x*(m.nozzle()[i]@u[:,i])*1e3),2) for k,x in m.energy(u[:,i]).items()} for i in(0,1)]  # µm per N, part by part
    out['poses'].append(dict(name=label,at=[P[0]-49,P[1]-49],n=len(X),v=e((X*20).round(),np.int16),d=e((D*32767).round().transpose(2,0,1),np.int16) if 0 else e((D*127).round().transpose(2,0,1),np.int8),modes=mm,fr=fr,soft=soft,push=push)); print(label,len(X),len(F_),[x['hz'] for x in mm],{k:(v['pick'],v['hz'],v['all']['mzv']) for k,v in fr.items()},soft,flush=True)
json.dump(out,open(OUT,'w'),separators=(',',':'))

# Write the view
import handcalc
from env_core import views
R=Path(__file__).resolve().parents[2]; d=json.load(open(OUT)); c,mid,co=d['poses']; k=lambda p,a:p['fr'][a]['all']['mzv']
lo=min(k(c,'x')[2],k(c,'y')[2]); 
st=dict(title='Expect a hard tune',text=f"Near the center the head has several resonances between 27 and 63 Hz, so no single shaper fits. A plain MZV shaper would allow about {lo:,} mm/s² there, and {k(co,'y')[2]:,} to {k(co,'x')[2]:,} at the corner. Your target is 20,000.",
 why=f"Push the nozzle sideways with 1 N at the center and it moves {c['soft'][0]} µm in X and {c['soft'][1]} µm in Y. The nozzle hangs 95 mm below the rails, so the arms, crossing carriages and toolhead all twist. No single part causes it: making the whole frame 60% stiffer raised the allowed speed by under 10%.",
 sure="Expect the frequencies to be within about 20%. Damping, foot rubber and infill stiffness are typical values, not measured. An accelerometer on the first corner will settle it.")
uses=['cad/parts/'+f for f in ('01_frame_base_q1.sc','01_frame_tower_q1.sc','01_lgantry_box_q1.sc','01_top_crown_arch.sc','01_top_crown_mid_arch.sc','01_crown_center_hub.sc','02_scs_ztruss_beam.sc','01_crossing_lower_pacf.sc','01_crossing_upper_pacf.sc')]
p=views.write_values(R,'shaper',{'shapes':d,'story':st},uses=uses,made_by='fea/shaper/view.py',method=handcalc.METHOD,hand=handcalc.checks(d['poses'])); s=json.loads(p.read_text()); p.write_text(json.dumps(s,separators=(',',':'),ensure_ascii=False)); print(p.stat().st_size/1e6)
