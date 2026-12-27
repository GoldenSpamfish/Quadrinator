"""The whole four-corner machine from its real CAD, joined with real screw, rail, belt, motor and foot stiffness. mm, N, tonne, s."""
import sys,numpy as np,scipy.linalg as la,gmsh,time,os
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent)); from reduce import *
import reduce as rd
PARTS=os.environ.get('PARTS',str(Path(__file__).resolve().parents[2]/'cad'/'parts'))
# material: in-plane E, E between layers, Poisson, density (tonne/mm3). From the project's own FEA scripts.
ASA=(2100.,1450.,.38,1.07e-9); PAHT=(4200.,2400.,.36,1.15e-9); PPA=(5500.,3200.,.35,1.22e-9); AL=(70300.,70300.,.33,2.68e-9); AL6=(69000.,69000.,.33,2.7e-9); PC=(2400.,2400.,.37,1.2e-9); ST=(205e3,205e3,.29,7.85e-9)
# printed walls: solid skin thickness, then infill stiffness and density relative to solid (gyroid stiffness is close to density squared)
SH={'ASA':(1.68,.17,.40),'PAHT':(1.68,.21,.45),'PPA':(2.10,.30,.55)}
FE=dict(base=('01_frame_base_q1',ASA,'ASA',13.),tower=('01_frame_tower_q1',ASA,'ASA',12.),arm=('01_top_crown_arch',ASA,'ASA',10.),mid=('01_top_crown_mid_arch',ASA,'ASA',10.),hub=('01_crown_center_hub',ASA,'ASA',10.),
 gantry=('01_lgantry_box_q1',PAHT,'PAHT',11.),beam=('02_scs_ztruss_beam',AL,None,6.),brkt=('02_scs_root_bracket',AL,None,5.),plug=('01_ztruss_root_plug',AL6,None,5.),tab=('02_scs_corner_flex_tab',AL,None,4.),tie=('02_scs_frame_tie_plate',AL,None,8.),low=('01_crossing_lower_pacf',PPA,'PPA',4.5),up=('01_crossing_upper_pacf',PPA,'PPA',4.),panel=('02_panel_side_pc',PC,None,14.),spider=('02_scs_bed_spider',AL,None,8.))
BAR=dict(rail9c=(191.,9.,6.5,.83),rail9h=(200.,18. if os.environ.get('WIDE') else 9.,7. if os.environ.get('WIDE') else 6.5,.83),rail12=(300.,12.,8.,.86))
FINE=float(os.environ.get('MESH','0.7'))   # element size relative to the list above: small CAD details already set the size in most parts, so 0.7 adds about 16% more nodes than 1
# (the middle values are only for reading: x along the bar, y across, z up from its base)
KB=5.0e4     # per point, two points per screw across a rail; one tight screw into plastic or metal, N/mm, on top of the flexing of the parts themselves
K9C,K9H,K12=37e3,56e3,63e3  # carriages at light preload, HIWIN catalogue, N/mm
EA=24.2e3    # 6 mm fibreglass 2 mm-pitch belt, N per unit strain
# root carriages: (half the spacing of the ball tracks, stiffness, grams, spacing along the rail, second rail offset)
ROOT=dict(MGN9H=(4.5,56e3,26,12.),MGW9H=(9.,74e3,57,15.),MGW12H=(12.,89e3,103,17.),MGN12H=(6.,63e3,54,13.)); USE='MGN9H'
KM=558.      # motor's magnetic spring at the belt: 0.45 Nm x 50 / 6.35 mm squared
JM=1.34e-4   # rotor inertia at the belt, tonne (54 g cm2)
FOOT=dict(rubber=(50.,50.,200.),bolted=(2e4,2e4,5e4))
Rz=lambda d:np.array([[np.cos(np.radians(d)),-np.sin(np.radians(d)),0],[np.sin(np.radians(d)),np.cos(np.radians(d)),0],[0,0,1.]])
FL=np.array([[0,1.,0],[1,0,0],[0,0,-1.]]); FT=np.array([0,0,238.])   # lower Y arm -> upper X arm
flip=lambda p:FL@np.asarray(p,float)+FT; mir=lambda p:np.array([p[1],p[0],p[2]],float)
def place(cx,cy,dz):
    """Where each FE part sits in corner 1: (part, R, t)."""
    I=np.eye(3); up=np.array([0,0,dz]); o={}
    for n in('base','tower','arm','mid'): o[n]=(n,I,np.zeros(3))
    o['gantry']=('gantry',I,up); o['low']=('low',I,np.array([cx-51,cy-51,dz])); o['up']=('up',I,np.array([cx-51,cy-51,dz]))
    for n in('beam','brkt','plug'): o[n+'L']=(n,I,np.array([cx,0,dz])); o[n+'U']=(n,FL,FL@np.array([cy,0,0])+FT+up)
    o['tab']=('tab',Rz(135),np.array([232.8076,232.8076,119+dz])); o['tie']=('tie',I,np.array([0,266.1,374.])); o['panel']=('panel',I,np.zeros(3))
    B=np.array([[0,1.,0],[1,0,0],[0,0,1.]])                                                      # bar x -> world y
    o['r9cL']=('rail9c',np.array([[0,1.,0],[1.,0,0],[0,0,1.]]),np.array([cx,4.,104+dz])); o['r9cU']=('rail9c',FL@o['r9cL'][1],FL@np.array([cy,4.,104])+FT+up)
    o['r9hN']=('rail9h',np.array([[1.,0,0],[0,0,-1.],[0,1.,0]]),np.array([4.,209.,88.3+dz])); o['r9hE']=('rail9h',FL@o['r9hN'][1],FL@np.array([4.,209.,88.3])+FT+up)
    o['r12N']=('rail12',np.array([[0,1.,0],[0,0,-1.],[-1.,0,0]])@np.diag([-1,1,1.]),np.array([14.,245.,75.])); M=np.array([[0,1.,0],[1,0,0],[0,0,1.]]); o['r12E']=('rail12',M@o['r12N'][1],np.array([245.,14.,75.])); o['r12D']=('rail12',Rz(-45)@o['r12N'][1],np.array([242.,242.,75.])); return o
def rigid(cx,cy,dz):
    g=lambda m,a,b,c:(m*1e-6,np.array([b*b+c*c,a*a+c*c,a*a+b*b])*m*1e-6/12)
    o={}; L=lambda p:np.array([p[0]+cx-51,p[1],p[2]+dz]); U=lambda p:flip([p[0]+cy-51,p[1],p[2]])+[0,0,dz]
    o['c9hN']=(L([42,203,88.3]),g(ROOT[USE][2],30,8,20)); o['c9hE']=(U([42,203,88.3]),g(ROOT[USE][2],8,30,20))
    o['c9cL']=(np.array([cx,cy,110.+dz]),g(16,20,29,8)); o['c9cU']=(np.array([cx,cy,128.+dz]),g(16,29,20,8))
    o['c12N']=(np.array([14.,237,119+dz]),g(54,27,10,45)); o['c12E']=(np.array([237.,14,119+dz]),g(54,10,27,45)); o['c12D']=(np.array([236.8,236.8,119+dz]),g(54,20,20,45))
    o['hot']=(np.array([24.+cx-51,24.+cy-51,65.+dz]),g(86,30,30,70)); o['mX']=(np.array([194.,207.5,34+dz]),g(280,42,42,40)); o['mY']=(np.array([207.5,194.,204+dz]),g(280,42,42,40))
    o['ext']=(np.array([140.,245,412]),g(480,90,42,45)); o['zN']=(np.array([44.,221,-54]),g(280,42,42,40)); o['zE']=(np.array([221.,44,-54]),g(280,42,42,40)); return o
def links(cx,cy,dz,door,foot):
    """Every joint of corner 1: (A,B,point,k3). A name with a trailing + belongs to the next corner anticlockwise; 'gnd' is the table."""
    J=[]; b=lambda A,B,p,k=(KB,)*3,r=9.:J.append((A,B,np.asarray(p,float),np.asarray(k,float),r)); up=np.array([0,0,dz]); L=lambda p:np.array([p[0]+cx-51,p[1],p[2]+dz]); U=lambda p:flip([p[0]+cy-51,p[1],p[2]])+up; H=np.array([cx-51,cy-51,dz])
    for p in((24,255.5,70),(255.5,24,70),(242,260,70)): b('base','tower',p,r=12)
    for z in(-60,-20,22): b('base','base+',(0,255.5,z),r=11)
    for z in(112.5,162.5,212.5,312.5): b('tower','tower+',(0,255.5,z),r=11)
    for x in(10,28,128,220):
        for z in(367,381): b('tie','tower',(x,266,z),r=6); b('tie','tower+',(-x,266,z),r=6)
    b('arm','tower',(257.5,236,385),(5e4,5e4,2e4)); b('arm','tower',(236,257.5,385),(2e4,)*3); b('mid','tower',(58,255.5,385),(2e4,)*3); b('mid','tower+',(-58,255.5,385),(5e4,5e4,2e4))
    for r_ in(70,94): b('arm','hub',(r_*.70711,r_*.70711,496)); b('mid','hub',(0,r_,496))
    pp=[(12,102),(12,152),(12,304),(12,354),(238,86),(238,146),(238,274),(238,354)]
    if door!='none':
        for x,z in(pp if door=='bolted' else [(238,146),(238,274)]): b('panel','tower',(x,266,z),r=11); b('panel','tower+',(-x,266,z),(KB,)*3 if door=='bolted' else (5e3,2e4,5e3),r=11)
    for z in(12.5,62.5,112.5,162.5,212.5,262.5,287.5): 
        for u in(-4,4): b('r12N','tower',(14+u,245,75+z),r=5); b('r12E','tower',(245,14+u,75+z),r=5); b('r12D','tower',(242+u*.7071,242-u*.7071,75+z),r=5)
    d=np.array([.70711,-.70711,0])
    for s in(-6,6):
        for z in(-13,13): 
            b('c12N','r12N',(14+s,241,119+z+dz),np.array([1,1,0])*K12/4,4.5); b('c12E','r12E',(241,14+s,119+z+dz),np.array([1,1,0])*K12/4,4.5); b('c12D','r12D',np.array([239.2,239.2,119+z+dz])+d*s,np.array([1,1,0])*K12/4,4.5)
    for s in(-10,10):
        for z in(-10,10): b('c12N','gantry',(14+s,232,119+z+dz),r=6); b('c12E','gantry',(232,14+s,119+z+dz),r=6); b('c12D','tab',np.array([233.8,233.8,119+z+dz])+d*s,r=5)
    for s in(-10,10):
        for z in(-27,27): b('tab','gantry',np.array([231.9,231.9,119+z+dz])+d*s,r=6)
    kz=1/(1/2.0e4+(137+dz)/(28.3*2e5)); 
    for p in((44,221),(221,44)): J.append((('gantry',np.array([p[0],p[1],157.+dz])),('base',np.array([p[0],p[1],16.])),None,np.array([0,0,kz]),13.))
    for x in(14,54,94,134,174,194):
        for u in((-7,7) if os.environ.get('WIDE') else (-3,3)): b('r9hN','gantry',(x,209,88.3+u+dz),r=5); b('r9hE','gantry',flip((x,209,88.3+u))+up,r=5)
    hw,kk,_,hl=ROOT[USE]; k=np.array([0,1,1])*kk/4
    for s in(-hl,hl):
        for t in(-hw,hw): b('c9hN','r9hN',L((42+s,205.5,88.3+t)),k,4); b('c9hE','r9hE',U((42+s,205.5,88.3+t)),k[[1,0,2]],4)
    for x in(34,50):
        for z in(80.7,95.7): b('c9hN','brktL',L((x,199,z)),r=5); b('c9hE','brktU',U((x,199,z)),r=5); b('brktL','plugL',L((x,196.95,z)),r=5); b('brktU','plugU',U((x,196.95,z)),r=5)
    for y,z in((187.8,83),(187.8,93)): b('brktL','beamL',L((60.55,y,z)),r=5); b('brktU','beamU',U((60.55,y,z)),r=5)
    for y,z in((180.5,88),(171.5,88),(187.8,83),(187.8,93)): b('plugL','beamL',L((58.4,y,z)),r=5); b('plugU','beamU',U((58.4,y,z)),r=5)
    for y in(10,50,90,130,170,190):
        for u in(-3,3): b('beamL','r9cL',L((51+u,y,104)),r=4.5); b('beamU','r9cU',U((51+u,y,104)),r=4.5)
    k=np.array([1,0,1])*K9C/4
    for s in(-4.5,4.5):
        for t in(-6,6): b('c9cL','r9cL',(cx+s,cy+t,107.3+dz),k,4); b('c9cU','r9cU',(cx+t,cy+s,130.7+dz),k[[1,0,2]],4)
    for a in(-7.5,7.5):
        for c in(-5,5): b('c9cL','low',(cx+a,cy+c,114+dz),r=4.5); b('c9cU','up',(cx+c,cy+a,124+dz),r=4.5)
    for p in((27,41.5),(37.5,14.5),(69,40.5),(29,74.5),(15.5,34),(69,33.5)): b('low','up',np.array([*p,119.])+H,r=6)
    for p in((28.9,36.9,83.7),(22,30,89.4),(30,22,89.4),(36.9,28.9,83.7)): b('hot','low',np.array(p)+H,r=4)
    for x in(178.5,209.5):
        for y in(192,223): b('mX','gantry',(x,y,55+dz),r=7); b('mY','gantry',flip((x,y,55))+up,r=7)
    for p in((88,249,385),(88,261,385),(180,249,385),(180,261,385)): b('ext','tower',p,r=6)
    for sx in(-15.5,15.5):
        for sy in(-15.5,15.5): b('zN','base',(44+sx,221+sy,-33),r=7); b('zE','base',(221+sx,44+sy,-33),r=7)
    [b('spider','base',(8+u,141+v,-28.5),r=5) for u,v in((-5,-5),(5,-5),(0,6))]; [b('deck','base',(132+u,153+v,-108),r=5) for u,v in((-5,-5),(5,-5),(0,6))]; b('base','gnd',(224,224,-111),FOOT[foot],12.); [b('base','gnd',p,FOOT[foot] if XF else (0,0,0),10.) for p in((22,162,-114),(162,22,-114))]; 
    # belts: clamp on the carriage bracket, pulley on the motor, idler on the tensioner screw
    X=lambda *p:np.array(p,float)+up; U0=lambda p:flip(p)+up
    J.append(('belt','X',L((41,201.3,68)),X(194,207.5,65.5),X(3,219.5,65.5),np.array([1.,0,0]),194-cx+10,(cx-10-18)+20+176)); J.append(('belt','Y',U((41,201.3,68)),U0((194,207.5,65.5)),U0((3,219.5,65.5)),np.array([0,1.,0]),194-cy+10,(cy-10-18)+20+176)); return J
XF=False; CEN=('hub','spider'); LC=[(-20.,90.,-28.5),(-92.,-58.,-28.5),(52.,-58.,-28.5)]
LUMP=dict(tower=[((235,150,385),(150,)*3,250e-6)],up=[((36,36,126),None,25e-6)],gantry=[((18,207.5,60),None,60e-6),((207.5,18,178),None,60e-6)],brkt=[((-10,199,67),None,12e-6)])
def norm(A,cur): return A
class Machine:
    def __init__(s,poses,door='bolted',foot='rubber',parts=None,verbose=False):
        s.door,s.foot=door,foot; need={}
        for P in poses:
            pl=place(*P)
            for d in({door,'hinged'} if door!='none' else {door}):
              for A,p,r in s._ends(links(*P,d,foot)):
                q=A.rstrip('+'); 
                if q in pl or q in CEN:
                    n,R,t=pl.get(q,(q,np.eye(3),np.zeros(3))); 
                    if A.endswith('+'): p=Rz(90).T@p
                    for a in(range(4) if q in CEN else (0,)):
                        l=R.T@((Rz(90*a)@p)-t); need.setdefault(n,{})[s.key(l)]=(tuple(l.round(4)),r)
        for n,l in LUMP.items():
            for p,_,m in l: need[n][s.key(np.array(p,float))]=(tuple(map(float,p)),9.)
        for p in LC: need['spider'][s.key(np.array(p))]=(p,8.)
        need['up'][s.key(np.array([20.,56.,126.8]))]=((20.,56.,126.8),4.)
        s.R={}
        for n,pts in need.items():
            if n in BAR: s.R[n]=bar(n,pts)
            else:
                f,mat,sh,h=FE[n]; h*=FINE; 
                s.R[n]=reduce(n,(parts or {}).get(n,f'{PARTS}/{f}.sc'),mat,pts,h,shell=SH.get(sh))
    def scale(s,**k):
        """Trial change: part=(stiffness factor, mass factor)."""
        import copy; n=copy.copy(s); n.R=dict(s.R)
        for p,(a,b) in k.items(): r=dict(s.R[p]); r['k']=r['k']*a/b; r['joints']={i:g/np.sqrt(b) for i,g in r['joints'].items()}; r['mass']=r['mass']*b; r['Phi']=r['Phi']/np.sqrt(b); n.R[p]=r
        return n
    key=staticmethod(lambda p:tuple(int(round(v*10)) for v in p))
    @staticmethod
    def _ends(J):
        for j in J:
            if j[0]=='belt':
                _,ax,c,p,i,d,*_=j; a='L' if ax=='X' else 'U'; yield 'brkt'+a,c,6.; yield 'gantry',i,6.
            elif isinstance(j[0],tuple): yield j[0][0],j[0][1],j[4]; yield j[1][0],j[1][1],j[4]
            else:
                yield j[0],j[2],j[4]; yield j[1],j[2],j[4]
    def solve(s,P,fmax=600.,open_front=False,nm=120):
        t0=time.time(); pl=place(*P); rg=rigid(*P); off={}; n=0
        for q in range(4):
            for k,(f,_,_) in pl.items():
                if k=='panel' and (s.door=='none' or (open_front=='open' and q==2)): continue
                off[k,q]=n; n+=len(s.R[f]['k'])
            for k in rg: off[k,q]=n; n+=6
            for k in('sX','sY'): off[k,q]=n; n+=1
        
        for k in CEN: off[k,0]=n; n+=len(s.R[k]['k'])
        for k in('bed','deck'): off[k,0]=n; n+=6
        K=np.zeros((n,n)); M=np.zeros((n,n)); s.off,s.n,s.pl,s.rg=off,n,pl,rg; s.P=P
        for (k,q),o in off.items():
            if k in pl or k in CEN: r=s.R[pl[k][0] if k in pl else k]; m=len(r['k']); K[range(o,o+m),range(o,o+m)]=r['k']; M[range(o,o+m),range(o,o+m)]=1
            elif k in rg: m,I=rg[k][1]; R=Rz(90*q); M[o:o+3,o:o+3]=np.eye(3)*m; M[o+3:o+6,o+3:o+6]=R@np.diag(I)@R.T
            elif k in('bed','deck'): mm=1.95e-3 if k=='bed' else 2.6e-3; M[o:o+3,o:o+3]=np.eye(3)*mm; M[o+3:o+6,o+3:o+6]=np.diag([1,1,2.])*mm*256**2/12
            else: M[o,o]=JM; K[o,o]=KM
        def at(A,p,q):
            """3 x n rows: world motion of body A (corner q) at corner-1 point p."""
            pw=Rz(90*q)@p; 
            if A.endswith('+'): A=A[:-1]; q=(q+1)%4
            if A in CEN: r=s.R[A]; o=off[A,0]; G=r['joints'][s.key(pw)]; return o,G
            if A in('bed','deck') or A in rg:
                o=off[(A,0) if A in('bed','deck') else (A,q)]; c=np.array([0,0,0. if A=='bed' else -95.]) if A in('bed','deck') else Rz(90*q)@rg[A][0]; x,y,z=pw-c; return o,np.array([[1,0,0,0,z,-y],[0,1,0,-z,0,x],[0,0,1,y,-x,0.]])
            f,R,t=pl[A]; Q=Rz(90*q); l=R.T@(Q.T@pw-t); return off[A,q],Q@R@s.R[f]['joints'][s.key(l)]
        s.at=at; s.add=None; from collections import defaultdict
        def add(rows,k):
            for o1,g1 in rows:
                for o2,g2 in rows: K[o1:o1+g1.shape[1],o2:o2+g2.shape[1]]+=g1.T@k@g2
        for q in range(4):
            door='hinged' if (open_front=='hinged' and q==2) else s.door
            for j in links(*P,door,s.foot):
                Q=Rz(90*q)
                if j[0]=='belt':
                    _,ax,c,p,i,d,l1,l2=j; a='L' if ax=='X' else 'U'; e=(Q@d)[None]
                    oc,gc=at('brkt'+a,c,q); om,gm=at('m'+ax,p,q); oi,gi=at('gantry',i,q); os_=off['s'+ax,q]; one=np.ones((1,1))
                    add([(om,e@gm),(oc,-e@gc),(os_,one)],np.array([[EA/l1]])); add([(oc,e@gc),(oi,-2*e@gi),(om,e@gm),(os_,-one)],np.array([[EA/l2]])); continue
                if isinstance(j[0],tuple): A,pa=j[0]; B,pb=j[1]
                else: A,B=j[0],j[1]; pa=pb=j[2]
                if 'panel' in(A,B) and (('panel',q) not in off): continue
                k=Q@np.diag(j[3])@Q.T; r=[at(A,pa,q)]
                if B!='gnd': o,g=at(B,pb,q); r.append((o,-g))
                add(r,k)
            for f,l in LUMP.items():
                for A,(ff,R,t) in pl.items():
                    if ff!=f: continue
                    for p,_,m in l: o=off[A,q]; g=s.R[f]['joints'][s.key(np.array(p,float))]; M[o:o+g.shape[1],o:o+g.shape[1]]+=m*g.T@g
        for p in LC: r=at('bed',np.array(p),0); g=at('spider',np.array(p),0); add([r,(g[0],-g[1])],np.eye(3)*3e3)
        for p in LC:
            for dz_ in(6.,): r=at('bed',np.array(p)+[0,0,dz_],0); g=at('spider',np.array(p),0)
        M=(M+M.T)/2; K=(K+K.T)/2
        # shapes above ~1500 Hz just follow: keep their softness, drop their inertia
        hi=np.zeros(n,bool)
        for (k,q),o in off.items():
            if k in pl or k in CEN: r=s.R[pl[k][0] if k in pl else k]; hi[o:o+len(r['k'])]=r['k']>(2*np.pi*1500)**2
        A_,B_=np.flatnonzero(~hi),np.flatnonzero(hi); c=la.cho_factor(K[np.ix_(B_,B_)],check_finite=False); G=-la.cho_solve(c,K[np.ix_(B_,A_)],check_finite=False); Ka=K[np.ix_(A_,A_)]+K[np.ix_(A_,B_)]@G; Mab=M[np.ix_(A_,B_)]@G; Ma=M[np.ix_(A_,A_)]+Mab+Mab.T+G.T@(M[np.ix_(B_,B_)]@G)
        nm=min(nm,len(A_)); w,Va=la.eigh((Ka+Ka.T)/2,(Ma+Ma.T)/2,subset_by_index=[0,nm-1],check_finite=False); V=np.zeros((n,nm)); V[A_]=Va; V[B_]=G@Va
        cK=la.cho_factor((Ka+Ka.T)/2+1e-9*np.eye(len(A_)),check_finite=False); s.st={}
        for q in range(4):
            for ax in 'XY': o=off['s'+ax,q]; e=np.zeros(len(A_)); e[np.searchsorted(A_,o)]=KM; x=la.cho_solve(cK,e,check_finite=False); u=np.zeros(n); u[A_]=x; u[B_]=G@x; s.st[ax,q]=u
        s.w=np.sqrt(np.maximum(w,0)); s.V=V; s.K=K; s.f=s.w/2/np.pi; s.M=M; s.t=time.time()-t0; return s
    def rows(s,A,p,q=0):
        o,G=s.at(A,np.array(p,float)+[s.P[0]-51,s.P[1]-51,s.P[2]],q); r=np.zeros((3,s.n)); r[:,o:o+G.shape[1]]=G; return r
    def nozzle(s,q=0): return s.rows('hot',(2.,2.,20.25),q)
    def adxl(s,q=0): return s.rows('up',(20.,56,126.8),q)
    def bed(s): r=np.zeros((3,s.n)); o=s.off['bed',0]; r[range(3),range(o,o+3)]=1; return r
    def frf(s,row,axis,q,f,zeta=.04):
        """Acceleration out per acceleration commanded to one motor. 1 at low speed when it follows perfectly."""
        d=KM*s.V[s.off['s'+axis,q]]; a=(row@s.V)*d; W=2*np.pi*np.asarray(f)[:,None]; w2=np.maximum(s.w**2,1.); return (a[None]/(w2-W**2+2j*zeta*s.w*W)).sum(1)+(row@s.st[axis,q]-(a/w2).sum())
    def energy(s,v):
        """Where a motion stores its stretch, by body and by joint, as shares."""
        e={}
        for (k,q),o in s.off.items():
            if k in s.pl or k in CEN: kk=s.R[s.pl[k][0] if k in s.pl else k]['k']; x=v[o:o+len(kk)]; e[k]=e.get(k,0)+(x*x*kk).sum()
            elif k in('sX','sY'): e['motor '+k[1]]=e.get('motor '+k[1],0)+KM*v[o]**2
        for q in range(4):
            Q=Rz(90*q)
            for j in links(*s.P,s.door,s.foot):
                if j[0]=='belt':
                    _,ax,c,p,i,d,l1,l2=j; a='L' if ax=='X' else 'U'; g=lambda A,pp:(lambda o,G:float((Q@d)@(G@v[o:o+G.shape[1]])))(*s.at(A,pp,q)); uc,um,ui,sr=g('brkt'+a,c),g('m'+ax,p),g('gantry',i),v[s.off['s'+ax,q]]; e['belt '+ax]=e.get('belt '+ax,0)+EA/l1*(um-uc+sr)**2+EA/l2*(uc-2*ui+um-sr)**2; continue
                if isinstance(j[0],tuple): A,pa=j[0]; B,pb=j[1]
                else: A,B=j[0],j[1]; pa=pb=j[2]
                if 'panel' in(A,B) and ('panel',q) not in s.off: continue
                r=(lambda o,G:G@v[o:o+G.shape[1]])(*s.at(A,pa,q)); 
                if B!='gnd': r=r-(lambda o,G:G@v[o:o+G.shape[1]])(*s.at(B,pb,q))
                n='-'.join(sorted((A,B))); e[n]=e.get(n,0)+float(r@(Q@np.diag(j[3])@Q.T)@r)
        t=sum(e.values()); return {k:x/t for k,x in sorted(e.items(),key=lambda z:-z[1])}
def bar(n,pts):
    L,wd,ht,k=BAR[n]; key=hashlib.sha256(repr((n,sorted(pts.items()),2)).encode()).hexdigest()[:12]; f=W/f'{n}_{key}.step'
    if not f.exists(): gmsh.initialize(); gmsh.option.setNumber('General.Terminal',0); gmsh.model.occ.addBox(0,-wd/2,0,L,wd,ht); gmsh.model.occ.synchronize(); gmsh.write(str(f)); gmsh.finalize()
    old=rd.subprocess.run; mat=(ST[0]*k,ST[0]*k,.29,ST[3]*k)
    try: rd.subprocess.run=lambda *a,**kw:None; (W/f'{n}.step').write_bytes(f.read_bytes()); return reduce(n,str(f),mat,pts,7.)
    finally: rd.subprocess.run=old
