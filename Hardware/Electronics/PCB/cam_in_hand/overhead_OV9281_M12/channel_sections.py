"""Quasi-static OH3 differential line surrogate. Run with NumPy and SciPy."""
from functools import lru_cache
import math
import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve


def axis(edges, steps):
    return np.r_[np.concatenate([np.linspace(a,b,int(np.ceil((b-a)/h)),endpoint=False)
                                  for a,b,h in zip(edges,edges[1:],steps)]),edges[-1]]


def matrices(x,eps):
    d = np.diff(x)
    grad = sp.diags([-np.ones_like(d),np.ones_like(d)],[0,1],shape=(len(d),len(x)))
    return grad.T@sp.diags(eps/d)@grad,sp.diags((np.r_[d*eps,0]+np.r_[0,d*eps])/2)


@lru_cache(None)
def section(inner,gap,w1,w2,h=4,dk=4.5,cover=0):
    # Dimensions in micrometers. Planar cover above F.Cu or asymmetric stripline.
    a,b,c,d = -w1,0,gap,gap+w2
    x = axis([a-1800,a-300,a-60,a,b,c,d,d+60,d+300,d+1800],
             [32,8,h,h,h,h,h,8,32])
    t = 15.2 if inner else 35
    y = axis([-108.8,0,t,t+70,t+190,t+550] if inner else [-99.4,0,t,t+70,t+190,t+1800],
             [h,h,h,6,16])
    if cover:
        if inner or not 0<cover<70:
            raise ValueError('Cover applies only to front microstrip')
        y = axis([-99.4,0,t,t+cover,t+70,t+190,t+1800],[h,h,h,h,6,16])
    X,Y = [v.ravel() for v in np.meshgrid(x,y)]
    L,W = matrices(x,1.)
    mask = (Y>=0)&(Y<=t)
    v = np.array([1.,-1.])

    def vacuum_scaled_z(eps):
        M,V = matrices(y,eps)
        A = (sp.kron(V,L)+sp.kron(M,W)).tocsc()
        P = np.column_stack([mask&(X>=a)&(X<=b),mask&(X>=c)&(X<=d)]).astype(float)
        free = ~P.any(axis=1)&(X>x[0])&(X<x[-1])&(Y>y[0])&(Y<y[-1])
        P[free] = spsolve(A[free][:,free],-(A@P)[free])
        C = P.T@(A@P)
        if abs(C[0,1]-C[1,0])>1e-7 or C[0,1]>=0:
            raise ValueError('Invalid capacitance matrix')
        return 376.730313668*v@np.linalg.solve(C,v)

    z0 = vacuum_scaled_z(1.)
    # In the coating trial the resin fills the gaps up to the specified
    # thickness over copper. Do not assume a known production mask contour.
    above = np.where(y[1:]<=t+cover,3.8,1.) if cover else 1.
    er = dk if inner else z0/vacuum_scaled_z(np.where(y[1:]<=0,dk,above))
    if not 1<=er<=dk+1e-6:
        raise ValueError('Invalid permittivity')
    return z0/math.sqrt(er),math.sqrt(er)/.299792458  # ohm, ps/mm


def samples(run,other,count):
    # Resample P and N by fraction of their own run. Approximate local
    # cross-section by nearest point on the opposite conductor.
    start,end,width = [np.array(seq) for seq in zip(*run)]
    vector = end-start
    lengths = np.linalg.norm(vector,axis=1)
    if min(lengths)<=0:
        raise ValueError('Zero length segment')
    s = np.r_[0,lengths.cumsum()]
    u = (np.arange(count)+.5)*s[-1]/count
    i = np.searchsorted(s,u,side='right')-1
    p = start[i]+vector[i]*((u-s[i])/lengths[i])[:,None]
    a,b,w = [np.array(seq) for seq in zip(*other)]
    delta = b-a
    offset = p[:,None,:]-a
    t = np.clip((offset*delta).sum(axis=2)/(delta**2).sum(axis=1),0,1)
    g = np.linalg.norm(offset-t[:,:,None]*delta,axis=2)-(width[i,None]+w)/2
    j = g.argmin(axis=1)
    return s[-1],g.min(axis=1)*1000,width[i]*1000,w[j]*1000


def route(runs,inner,pitch=.025,h=4,cover=0):
    n = math.ceil(max(sum(math.dist(a,b) for a,b,_ in r) for r in runs)/pitch)
    parts = []
    for run,other in (runs,runs[::-1]):
        length,gap,w1,w2 = samples(run,other,n)
        if np.min(gap)<99.9:
            raise ValueError('Unexpected local gap')
        # Sample the smooth gap dependence more densely near minimum spacing.
        knots = np.array([100,110,125,150,175,200,225,250,275,300,350,400,500,650,850,1100,1500,2200,3200])
        if max(gap)>knots[-1]:
            raise ValueError('Gap beyond model range')
        values = np.empty((n,2))
        for j,(g,x,y) in enumerate(zip(gap,w1,w2)):
            x,y = sorted((round(x),round(y)))
            i = max(1,np.searchsorted(knots,g))
            lo,hi = knots[i-1:i+1]
            t = np.clip((g-lo)/(hi-lo),0,1)
            values[j] = np.array(section(inner,lo,x,y,h,cover=cover))*(1-t)+np.array(section(inner,hi,x,y,h,cover=cover))*t
        parts.append((values[:,0],values[:,1]*length/n))
    zp,tp = parts[0]
    zn,tn = parts[1]
    return (zp+zn)/2,(tp+tn)/2,float(tp.sum()-tn.sum())
