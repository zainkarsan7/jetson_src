"""Depth-led kerf LOCATION, independently of RGB and process/gap verdicts.

Each input is one native depth pixel assigned to the face ribbon. Invalid
returns retain their footprint, but never become measured recess evidence.
Local lips establish the baseline; nominal face offset/tilt is not a fit gate.
"""
import warnings
import numpy as np


def median(x, axis=None):
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        return np.nanmedian(x, axis=axis)


def depth_trace(s, axial_mm, depth_mm, n, cfg):
    s, axial_mm, depth_mm = (np.asarray(x, float) for x in (s, axial_mm, depth_mm))
    if not (s.shape == axial_mm.shape == depth_mm.shape):
        raise ValueError('Depth locator coordinate sizes disagree')
    half = cfg.search_half_width_mm + max(cfg.plane_side_outer_mm, 6.)
    z = np.arange(-half, half + .01, .5)
    ss = (np.arange(n)+.5)/n
    inside = np.isfinite(s) & np.isfinite(axial_mm) & (s >= 0) & (s <= 1) & (abs(axial_mm) <= half)
    s, axial_mm, depth_mm = s[inside], axial_mm[inside], depth_mm[inside]
    bins = np.minimum(n-1, (s*n).astype(int))
    cells = np.clip(np.rint((axial_mm-z[0])/.5).astype(int), 0, len(z)-1)
    index = cells*n + bins
    total = np.bincount(index, minlength=len(z)*n).reshape(len(z),n)
    finite = np.isfinite(depth_mm)
    count = np.bincount(index[finite], minlength=len(z)*n).reshape(len(z),n)
    d = np.full(len(z)*n, np.nan)
    # Native pixels only: interpolation never manufactures support counts.
    order = np.argsort(index[finite]); keys = index[finite][order]; values = depth_mm[finite][order]
    starts = np.r_[0, np.flatnonzero(np.diff(keys))+1]
    ends = np.r_[starts[1:], len(keys)]
    for a,b in zip(starts,ends):
        if b>a: d[keys[a]] = np.median(values[a:b])
    d = d.reshape(len(z),n)
    centers = np.arange(-cfg.search_half_width_mm, cfg.search_half_width_mm+.01, cfg.center_step_mm)
    quality = np.zeros((len(centers),n)); kind = np.zeros_like(quality,dtype=np.uint8)
    response = np.full_like(quality,np.nan)
    min_pixels = cfg.min_depth_pixels_per_bin
    def fraction(mask):
        denominator=total[mask].sum(axis=0)
        return np.divide(count[mask].sum(axis=0),denominator,out=np.zeros(n),where=denominator>0)
    for j,c in enumerate(centers):
        a=z-c
        for width in (.75,1.25,2.,3.):
            mid=abs(a)<=width
            lo=(a>=-width-2.5)&(a<=-width-.5)
            hi=(a>=width+.5)&(a<=width+2.5)
            if not all(np.any(m) for m in (mid,lo,hi)): continue
            lips=(count[lo].sum(axis=0)>=min_pixels)&(count[hi].sum(axis=0)>=min_pixels)
            support=np.minimum(fraction(lo),fraction(hi))
            left,right=median(d[lo],axis=0),median(d[hi],axis=0)
            zl,zr=np.mean(z[lo]),np.mean(z[hi])
            baseline=left[None,:]+(z[:,None]-zl)*(right-left)[None,:]/(zr-zl)
            residual=d-baseline
            noise=np.maximum(.3,1.4826*median(abs(residual[lo|hi]),axis=0))
            threshold=np.maximum(cfg.min_depth_response_mm,cfg.depth_noise_multiplier*noise)
            r=np.minimum(median(residual[mid],axis=0),median(d[mid],axis=0)-np.maximum(left,right))
            recess=lips&(support>=.6)&(count[mid].sum(axis=0)>=min_pixels)&(fraction(mid)>=.25)&(r>=threshold)
            measured=np.where(recess,np.clip(r/(2*threshold),0,1),0)
            weights=np.where((abs(a)<=width+2.5)[:,None],np.clip(np.nan_to_num(residual,nan=0.),0,3.),0)
            weights[weights<threshold[None,:]]=0
            mass=weights.sum(axis=0)
            centroid=np.divide((weights*z[:,None]).sum(axis=0),mass,out=np.full(n,c),where=mass>0)
            measured*=np.exp(-.5*((centroid-c)/.75)**2)
            lower=(a>=-width)&(a<=0);upper=(a>=0)&(a<=width)
            footprint=(total[lower].sum(axis=0)>=min_pixels)&(total[upper].sum(axis=0)>=min_pixels)
            missing=np.minimum(1-fraction(lower),1-fraction(upper))
            # This only locates a bounded corridor. Its interior is unmeasured.
            corridor=lips&footprint&(support>=.8)&(missing>=.65)&(abs(left-right)<=np.maximum(2.,4*noise))
            bounded=np.where(corridor,.65*missing,0)
            score=np.maximum(measured,bounded);replace=score>quality[j]
            quality[j,replace]=score[replace]
            kind[j,replace]=np.where(measured>=bounded,1,2)[replace]
            response[j,replace]=r[replace]
    delta=abs(centers[:,None]-centers[None,:])
    transition=.10*delta;transition[delta>cfg.max_step_mm]=np.inf
    # Capped local evidence: a deep web return cannot dominate an entire trace.
    emission=-quality+.015*abs(centers[:,None])
    costs=emission[:,0].copy();parents=np.zeros_like(quality,dtype=int)
    for b in range(1,n):
        possible=costs[None,:]+transition
        parents[:,b]=np.argmin(possible,axis=1)
        costs=emission[:,b]+np.min(possible,axis=1)
    path=np.empty(n,dtype=int);path[-1]=np.argmin(costs)
    for b in range(n-1,0,-1):path[b-1]=parents[path[b],b]
    q=quality[path,np.arange(n)];k=kind[path,np.arange(n)].copy();k[q<.4]=0
    return dict(s=ss,axial_mm=centers[path],observed=k>0,kind=k,quality=q,
                usable=count.sum(axis=0)>=2*min_pixels,
                response_mm=response[path,np.arange(n)],
                native_pixels=total.sum(axis=0),valid_pixels=count.sum(axis=0))
