"""One CAD part -> a small dynamic model. Mesh the true CAD surface (gmsh, 10-node tets), assemble K and M,
keep the free shapes up to a few kHz plus the exact response to a load at every joint."""
import sys,subprocess,time,numpy as np,gmsh,scipy.sparse as sp,scipy.sparse.linalg as sl,scipy.linalg as la,os,pickle,hashlib
from pathlib import Path
from pypardiso import PyPardisoSolver
from scipy.spatial import cKDTree
import shutil
SC=os.environ.get('SOLIDCRAFT_EXE') or shutil.which('solidcraft-cli') or 'solidcraft-cli'; W=Path(os.environ.get('SHAPER_CACHE') or Path(__file__).with_name('_cache')); W.mkdir(exist_ok=True)
GP=np.array([[.58541020,.13819660,.13819660,.13819660],[.13819660,.58541020,.13819660,.13819660],[.13819660,.13819660,.58541020,.13819660],[.13819660,.13819660,.13819660,.58541020]])
ED=[(0,1),(1,2),(2,0),(0,3),(1,3),(2,3)]
def mesh(step,h,alg=10):
    gmsh.initialize(); g=gmsh.option.setNumber; g('General.Terminal',0); g('General.NumThreads',2); gmsh.model.occ.importShapes(str(step)); gmsh.model.occ.synchronize()
    for k,v in {'Mesh.MeshSizeFromCurvature':0,'Mesh.MeshSizeMax':h,'Mesh.MeshSizeMin':h*.25,'Mesh.Algorithm3D':alg,'Mesh.ElementOrder':2,'Mesh.SecondOrderLinear':1,'Mesh.Optimize':1}.items(): g(k,v)
    gmsh.model.mesh.generate(3)
    nt,nc,_=gmsh.model.mesh.getNodes(); et,_,en=gmsh.model.mesh.getElements(3); E=en[list(et).index(11)].reshape(-1,10).astype(np.int64)
    ft,_,fn=gmsh.model.mesh.getElements(2); F=fn[list(ft).index(9)].reshape(-1,6).astype(np.int64); gmsh.finalize()
    X=np.zeros((int(nt.max())+1,3)); X[nt.astype(int)]=nc.reshape(-1,3); u=np.unique(E); r=np.full(len(X),-1); r[u]=np.arange(len(u)); return X[u],r[E][:,[0,1,2,3,4,5,6,7,9,8]],r[F]
def assemble(X,E,mat):
    Ex,Ez,nu,rho,ef,rf=mat; n=len(X)
    S=np.zeros((6,6)); S[0,0]=S[1,1]=1/Ex; S[2,2]=1/Ez; S[0,1]=S[1,0]=-nu/Ex; S[0,2]=S[2,0]=S[1,2]=S[2,1]=-nu/Ex; S[3,3]=2*(1+nu)/Ex; S[4,4]=S[5,5]=2*(1+nu)/np.sqrt(Ex*Ez); D=np.linalg.inv(S)
    P=X[E[:,:4]]; J=np.stack([P[:,1]-P[:,0],P[:,2]-P[:,0],P[:,3]-P[:,0]],1); det=np.linalg.det(J); iJ=np.linalg.inv(J)
    dL=np.zeros((len(E),4,3)); dL[:,1:]=np.swapaxes(iJ,1,2); dL[:,0]=-dL[:,1:].sum(1); V=np.abs(det)/6; Vr=V*rf; Ve=V*ef
    Ke=np.zeros((len(E),30,30)); Me=np.zeros((10,10))
    for L in GP:
        N=np.concatenate([L*(2*L-1),[4*L[a]*L[b] for a,b in ED]]); Me+=np.outer(N,N)/4
        dN=np.concatenate([dL*(4*L-1)[None,:,None],np.stack([4*(L[a]*dL[:,b]+L[b]*dL[:,a]) for a,b in ED],1)],1)
        B=np.zeros((len(E),6,30)); x,y,z=dN[...,0],dN[...,1],dN[...,2]; B[:,0,0::3]=x; B[:,1,1::3]=y; B[:,2,2::3]=z; B[:,3,0::3]=y; B[:,3,1::3]=x; B[:,4,0::3]=z; B[:,4,2::3]=x; B[:,5,1::3]=z; B[:,5,2::3]=y
        Ke+=np.einsum('eji,jk,ekl,e->eil',B,D,B,Ve/4,optimize=True)
    # exact mass by a finer rule
    Me=np.zeros((10,10)); rng=[(a,b,c) for a in range(8) for b in range(8) for c in range(8)]; g,w=np.polynomial.legendre.leggauss(8); g=(g+1)/2; w=w/2
    for a,b,c in rng:
        l1=g[a]; l2=(1-l1)*g[b]; l3=(1-l1-l2)*g[c]; L=np.array([1-l1-l2-l3,l1,l2,l3]); N=np.concatenate([L*(2*L-1),[4*L[i]*L[j] for i,j in ED]]); Me+=np.outer(N,N)*w[a]*w[b]*w[c]*(1-l1)*(1-l1-l2)*6
    d=(E[:,:,None]*3+np.arange(3)).reshape(len(E),30); I=np.repeat(d,30,1).ravel(); Jn=np.tile(d,(1,30)).ravel(); K=sp.csr_matrix((Ke.ravel(),(I,Jn)),(3*n,3*n)); K=(K+K.T)*.5
    I=np.repeat(E,10,1).ravel(); Jn=np.tile(E,(1,10)).ravel(); m=sp.csr_matrix(((V*rho)[:,None,None]*Me[None]).ravel().astype(float) if False else np.einsum('e,ij->eij',V*rho,Me).ravel(),(I,Jn)) if False else sp.csr_matrix((np.einsum('e,ij->eij',Vr*rho,Me).ravel(),(I,Jn)),(n,n)); M=sp.kron(m,sp.eye(3),'csr'); return K,M,V.sum()
def thick(X,E,h=1.5):
    """Local wall thickness at every element: the biggest ball that fits inside and covers it."""
    from scipy.ndimage import distance_transform_edt as edt
    lo=X.min(0)-2*h; n=np.ceil((X.max(0)-lo)/h).astype(int)+3; G=np.zeros(n,bool); P=X[E[:,:4]]; L=np.array([[a,b,c,6-a-b-c] for a in range(7) for b in range(7-a) for c in range(7-a-b)])/6*.96+.01
    size=np.linalg.norm(P.max(1)-P.min(1),axis=1).max(); k=int(np.ceil(size/h)); L=np.array([[a,b,c,k-a-b-c] for a in range(k+1) for b in range(k+1-a) for c in range(k+1-a-b)])/k
    for i in range(0,len(L),200): q=np.einsum('lj,ejk->elk',L[i:i+200],P).reshape(-1,3); q=np.floor((q-lo)/h).astype(int); G[q[:,0],q[:,1],q[:,2]]=True
    D=edt(G)*h; T=np.full(n,2*h,np.float32)
    for r in np.concatenate([np.arange(2,8,.75),np.arange(8,20,1.5)]):
        c=D>=r
        if not c.any(): break
        T[edt(~c)*h<=r]=2*r-h
    q=np.floor((P.mean(1)-lo)/h).astype(int); return T[q[:,0],q[:,1],q[:,2]]
def patch(X,surf,T,p,r):
    """Weights that give the motion at p from the surface nodes round it, exact for any rigid motion."""
    i=np.array(T.query_ball_point(p,r)); 
    if len(i)<9: i=T.query(p,9)[1]
    i=surf[i]; R=X[i]-np.asarray(p); A=np.zeros((3*len(i),6)); A[0::3,0]=A[1::3,1]=A[2::3,2]=1; x,y,z=R.T; A[0::3,4]=z; A[0::3,5]=-y; A[1::3,3]=-z; A[1::3,5]=x; A[2::3,3]=y; A[2::3,4]=-x
    G=np.linalg.pinv(A)[:3]; return (i[:,None]*3+np.arange(3)).ravel(),G,float(np.linalg.norm(R,axis=1).min())
def reduce(name,sc,mat,pts,h,**k):
    for i,(a,g) in enumerate(((10,1.),(1,.93),(10,.85),(1,1.12))):
        r=_reduce(name,sc,mat,pts,h*g,alg=a,**({'shell':k.pop('shell')} if 0 else k)); n=len(r['k']); P=r['Phi'].reshape(-1,n).astype(float); e=0
        for t in np.eye(3): y=np.tile(t,len(r['X'])); c=np.linalg.lstsq(P,y,rcond=None)[0]; e=max(e,np.abs(P@c-y).max(),(c*c*r['k']).sum()/1e3)
        if e<1e-3: return r
        print(name,'mesh rejected, error',e,flush=True)
    raise RuntimeError(name)
def _reduce(name,sc,mat,pts,h,shell=None,nmode=30,fmax=1500.,show=700,force=False,alg=10):
    """pts: {key:(point,radius)}. shell=(wall mm, core stiffness, core density) for printed parts."""
    key=hashlib.sha256(repr((Path(sc).read_bytes(),mat,sorted(pts.items()),h,shell,nmode,fmax,show,5)+((alg,) if alg!=10 else ())).encode()).hexdigest()[:16]; out=W/f'{name}_{key}.pkl'
    if out.exists() and not force: return pickle.load(open(out,'rb'))
    t=time.time(); st=W/f'{name}.step'; subprocess.run([SC,'run','--in',str(sc),'--out',str(st),'--quiet'],check=True,capture_output=True)
    X,E,F=mesh(st,h,alg); a=X[F[:,:3]]; area=np.linalg.norm(np.cross(a[:,1]-a[:,0],a[:,2]-a[:,0]),axis=1).sum()/2; v=np.abs(np.linalg.det(X[E[:,1:4]]-X[E[:,:1]])).sum()/6
    f=1.; Ex,Ez,nu,rho=mat; m0=v*rho
    ef=rf=np.ones(len(E)); tk=None
    if shell:   # skins plus infill. Thin plates mostly bend, so their skins count for more; thick walls mostly stretch and shear.
        w,c,cd=shell; tk=thick(X,E); u=np.maximum(0,1-2*w/tk); fm=(1-u)+u*c; fb=1-u**3*(1-c); t_=np.clip((14-tk)/5,0,1); ef=t_*fb+(1-t_)*fm
        f=min(1,area*w/v*.95); rf=(1-u)+u*cd; rf=rf*(f+(1-f)*cd)/((rf*1.).mean()) if False else (1-u)+u*cd
    K,M,_=assemble(X,E,(Ex,Ez,nu,rho,ef,rf)); n=len(X); sig=(2*np.pi*60)**2; A=(K+sig*M).tocsr(); A.sort_indices(); s=PyPardisoSolver(); s.factorize(A)
    surf=np.unique(F); T=cKDTree(X[surf]); P={k:patch(X,surf,T,*q) for k,q in pts.items()}
    B=np.zeros((3*n,3*len(P))); 
    for j,(k,(d,G,_)) in enumerate(P.items()): B[d,3*j:3*j+3]=G.T
    Q=s.solve(A,B) if len(P) else np.zeros((3*n,0))
    # free shapes by subspace iteration on the same factor
    q=nmode+14; Y=np.random.default_rng(0).standard_normal((3*n,q)); last=None
    for it in range(14):
        Y=s.solve(A,M@Y); a_=Y.T@(A@Y); b_=Y.T@(M@Y); w,Z=la.eigh((a_+a_.T)/2,(b_+b_.T)/2); Y=Y@Z; 
        if last is not None and np.abs(w[:nmode]-last).max()<1e-4*w[:nmode].max(): break
        last=w[:nmode]
    w=np.sqrt(np.maximum(w-sig,0))/2/np.pi; Y=Y[:,:nmode]
    Q=Q-Y@(Y.T@(M@Q)); g=Q.T@(M@Q); g=(g+g.T)/2; dd=np.sqrt(np.maximum(np.diag(g),1e-300)); lam,U=la.eigh(g/dd/dd[:,None]); ok=lam>1e-7; Q=(Q/dd)@(U[:,ok]/np.sqrt(lam[ok])); Phi=np.concatenate([Y,Q],1)
    Kr=Phi.T@(K@Phi); Mr=Phi.T@(M@Phi); Kr=(Kr+Kr.T)/2; Mr=(Mr+Mr.T)/2; lam,U=la.eigh(Kr,Mr); keep=slice(None); Phi=Phi@U; Kr=np.maximum(lam,0); Kr[:6]=0
    s.free_memory(everything=True)
    # corner nodes of the surface for pictures, thinned by clustering
    tri=F[:,:3]; r=dict(name=name,mass=float(np.ones(n)@(M[::3,::3]@np.ones(n))),solid_mass=m0,shell_fraction=f,k=Kr,joints={k:G@Phi[d] for k,(d,G,_) in P.items()},gap={k:q[2] for k,q in P.items()},pts={k:np.array(q[0],float) for k,q in pts.items()},X=X[surf],Phi=Phi[(surf[:,None]*3+np.arange(3)).ravel()].reshape(len(surf),3,-1).astype(np.float32),tri=np.searchsorted(surf,tri),free=w[:nmode],n=3*n,cg=(np.asarray(M[::3,::3].sum(1)).ravel()@X)/(M[::3,::3].sum()))
    pickle.dump(r,open(out,'wb')); print(f"{name:14s} {len(E):7d} tets {3*n:8d} dof {time.time()-t:5.0f}s mass {r['mass']*1e6:7.1f} g (solid {m0*1e6:.0f}) shell {f:.2f} first {w[6]:.0f} Hz  worst joint gap {max(r['gap'].values(),default=0):.1f}",flush=True); return r
