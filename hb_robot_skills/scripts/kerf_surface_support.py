"""Multimodal surface evidence. Never returns OPEN or MATERIAL.

Coordinates: s is normalized feature length; axial is across the cut in mm;
depth is positive inward, relative to the nominal front face. Depth samples
remain unique source pixels, not samples interpolated from a cloud.
"""
from dataclasses import asdict, dataclass
import warnings
from bisect import bisect_left, bisect_right
from types import SimpleNamespace
import numpy as np


@dataclass(frozen=True)
class Config:
    trace_strategy: str = 'depth'  # depth | rgb (legacy contrast locator)
    depth_temporal_tolerance_mm: float = 2.0
    search_half_width_mm: float = 6.0
    center_step_mm: float = .5
    rgb_center_half_width_mm: float = .75
    rgb_side_inner_mm: float = 3.0
    rgb_side_outer_mm: float = 5.0
    rgb_min_contrast: float = .12
    max_step_mm: float = 1.5
    continuity_penalty_per_mm: float = .06
    center_prior_per_mm: float = .002
    plane_side_inner_mm: float = 5.0
    plane_side_outer_mm: float = 10.0
    plane_end_margin_s: float = .1
    min_plane_pixels_per_side: int = 30
    depth_center_half_width_mm: float = 1.5
    min_depth_pixels_per_bin: int = 3
    min_depth_response_mm: float = .6
    depth_noise_multiplier: float = 2.0
    min_frame_support_fraction: float = .6
    min_usable_frames: int = 3

    def __post_init__(self):
        if self.trace_strategy not in ('depth', 'rgb'):
            raise ValueError('trace_strategy must be depth or rgb')
        if not all(np.isfinite(v) for k,v in asdict(self).items() if k != 'trace_strategy'):
            raise ValueError('Nonfinite kerf surface configuration')
        if not (.25 <= self.depth_temporal_tolerance_mm <= 5 and
                .25 <= self.center_step_mm <= self.search_half_width_mm <= 20 and
                0 < self.rgb_center_half_width_mm < self.rgb_side_inner_mm < self.rgb_side_outer_mm and
                0 < self.plane_side_inner_mm < self.plane_side_outer_mm <= 15 and
                self.rgb_side_outer_mm <= 15 and 0 < self.depth_center_half_width_mm <= 5 and
                0 <= self.plane_end_margin_s < .25 and self.continuity_penalty_per_mm >= 0 and
                self.center_prior_per_mm >= 0 and
                0 < self.max_step_mm <= 5 and 0 < self.rgb_min_contrast <= 1 and
                0 < self.min_frame_support_fraction <= 1 and 1 <= self.min_usable_frames <= 32 and
                self.min_depth_pixels_per_bin >= 1 and self.min_plane_pixels_per_side >= 3 and
                self.min_depth_response_mm > 0 and self.depth_noise_multiplier > 0):
            raise ValueError('Invalid kerf surface configuration')


def median(x, axis=None):
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        return np.nanmedian(x, axis=axis)


def rgb_trace(strip, s_grid, axial_grid, n_bins, cfg, depth_strip=None):
    """Find a bounded continuous dark trace; a path alone is NOT evidence.

    Contrast must independently qualify each bin. Dynamic programming can
    traverse unsupported bins, which remain explicitly unsupported.
    """
    strip = np.asarray(strip, dtype=float)
    if strip.shape != (len(axial_grid), len(s_grid), 3):
        raise ValueError('RGB strip and coordinate shapes disagree')
    gray = strip @ np.array([.2126, .7152, .0722])
    edges = np.linspace(0., 1., n_bins+1)
    luminance = np.full((len(axial_grid), n_bins), np.nan)
    for b in range(n_bins):
        mask = (s_grid >= edges[b]) & (s_grid < edges[b+1] if b+1 < n_bins else s_grid <= 1)
        if np.any(mask): luminance[:, b] = median(gray[:, mask], axis=1)
    candidates = np.arange(-cfg.search_half_width_mm,
                           cfg.search_half_width_mm + cfg.center_step_mm*.5,
                           cfg.center_step_mm)
    contrast = np.full((len(candidates), n_bins), np.nan)
    for i, center in enumerate(candidates):
        z = axial_grid-center
        masks = [np.abs(z) <= cfg.rgb_center_half_width_mm,
                 (z >= cfg.rgb_side_inner_mm) & (z <= cfg.rgb_side_outer_mm),
                 (z <= -cfg.rgb_side_inner_mm) & (z >= -cfg.rgb_side_outer_mm)]
        if not all(np.any(m) for m in masks): continue
        center_l, left_l, right_l = [median(luminance[m], axis=0) for m in masks]
        # Both sides must be brighter: a single paint edge is weak evidence.
        side = np.minimum(left_l, right_l)
        contrast[i] = (side-center_l) / np.maximum(side, .05)
    # Depth only helps choose the image trace. It never establishes a hole or
    # through-thickness verdict. Compare both shoulders to reject a lone edge.
    depth_bonus = np.zeros_like(contrast)
    if depth_strip is not None:
        depth_bins = np.full_like(luminance, np.nan)
        for b in range(n_bins):
            mask = (s_grid >= edges[b]) & (s_grid <= edges[b+1])
            if np.any(mask): depth_bins[:, b] = median(depth_strip[:, mask], axis=1)
        for i, center in enumerate(candidates):
            z = axial_grid-center
            masks = [abs(z) <= cfg.rgb_center_half_width_mm,
                     (z >= cfg.rgb_side_inner_mm) & (z <= cfg.rgb_side_outer_mm),
                     (z <= -cfg.rgb_side_inner_mm) & (z >= -cfg.rgb_side_outer_mm)]
            if not all(np.any(m) for m in masks): continue
            mid, left, right = [median(depth_bins[m], axis=0) for m in masks]
            depth_bonus[i] = .35*np.clip(np.nan_to_num(np.minimum(mid-left,mid-right)/2.,nan=0.),0,1)
    delta = np.abs(candidates[:, None]-candidates[None, :])
    transition = cfg.continuity_penalty_per_mm*delta
    transition[delta > cfg.max_step_mm] = np.inf
    emission = -np.clip(np.nan_to_num(contrast, nan=0.), -1, 1)
    emission -= depth_bonus
    emission += cfg.center_prior_per_mm*np.abs(candidates[:, None])
    costs = emission[:, 0].copy(); parents = np.zeros((len(candidates), n_bins), dtype=int)
    for b in range(1, n_bins):
        possible = costs[None, :] + transition
        parents[:, b] = np.argmin(possible, axis=1)
        costs = emission[:, b] + np.min(possible, axis=1)
    path = np.empty(n_bins, dtype=int); path[-1] = np.argmin(costs)
    for b in range(n_bins-1, 0, -1): path[b-1] = parents[path[b], b]
    selected = contrast[path, np.arange(n_bins)]
    return dict(s=(edges[:-1]+edges[1:])/2, axial_mm=candidates[path], contrast=selected,
                observed=np.isfinite(selected) & (selected >= cfg.rgb_min_contrast),
                contrast_grid=contrast, candidate_axial_mm=candidates)


def local_depth(s, axial_mm, depth_mm, trace, length_mm, cfg):
    s, z, d = (np.asarray(x, dtype=float) for x in (s, axial_mm, depth_mm))
    if not (s.shape == z.shape == d.shape): raise ValueError('Depth array lengths disagree')
    n = len(trace['s']); center = np.interp(s, trace['s'], trace['axial_mm'])
    relative = z-center
    valid = np.isfinite(s) & np.isfinite(z) & np.isfinite(d)
    interior = (s >= cfg.plane_end_margin_s) & (s <= 1-cfg.plane_end_margin_s)
    sides = [valid & interior & (relative >= cfg.plane_side_inner_mm) & (relative <= cfg.plane_side_outer_mm),
             valid & interior & (relative <= -cfg.plane_side_inner_mm) & (relative >= -cfg.plane_side_outer_mm)]
    out = dict(plane_valid=False, plane_reason='insufficient_two_sided_surface',
               side_pixels=[int(x.sum()) for x in sides], plane_coefficients=None,
               noise_mm=np.nan, residual_mm=np.full(len(s), np.nan),
               bin_median_mm=np.full(n, np.nan), bin_valid_pixels=np.zeros(n, dtype=int),
               bin_missing_fraction=np.full(n, np.nan), bin_supported=np.zeros(n, dtype=bool),
               bin_gradient=np.full(n, np.nan))
    if min(out['side_pixels']) < cfg.min_plane_pixels_per_side: return out
    side = sides[0] | sides[1]
    design = np.c_[np.ones(len(s)), (s-.5)*length_mm, z]
    a, b = design[side], d[side]
    if np.linalg.matrix_rank(a) < 3:
        out['plane_reason'] = 'degenerate_surface_fit'; return out
    if np.ptp(s[side]) < .5:
        out['plane_reason'] = 'insufficient_surface_length'; return out
    coef = np.linalg.lstsq(a, b, rcond=None)[0]
    for _ in range(12):
        error = b-a@coef
        scale = max(.1, 1.4826*np.median(np.abs(error-np.median(error))))
        w = np.minimum(1., 1.5*scale/np.maximum(np.abs(error), 1e-9))
        coef = np.linalg.lstsq(a*np.sqrt(w[:, None]), b*np.sqrt(w), rcond=None)[0]
    residual = d-design@coef
    noise = max(.1, 1.4826*np.median(np.abs(residual[side]-np.median(residual[side]))))
    out.update(plane_valid=True, plane_reason='ok', plane_coefficients=coef,
               noise_mm=noise, residual_mm=residual)
    for i in range(n):
        mask = (s >= i/n) & (s < (i+1)/n if i+1 < n else s <= 1)
        mask &= np.isfinite(z) & (np.abs(relative) <= cfg.depth_center_half_width_mm)
        count = int(np.count_nonzero(mask & valid)); total = int(mask.sum())
        out['bin_valid_pixels'][i] = count
        if total: out['bin_missing_fraction'][i] = 1-count/total
        if count < cfg.min_depth_pixels_per_bin: continue
        out['bin_median_mm'][i] = np.median(residual[mask & valid])
        out['bin_supported'][i] = out['bin_median_mm'][i] >= max(cfg.min_depth_response_mm, cfg.depth_noise_multiplier*noise)
        along_bin = (s >= i/n) & (s < (i+1)/n if i+1 < n else s <= 1) & valid
        shoulders = [along_bin & (relative >= 2.5) & (relative <= 4.5),
                     along_bin & (relative <= -2.5) & (relative >= -4.5)]
        if all(np.count_nonzero(x) >= cfg.min_depth_pixels_per_bin for x in shoulders):
            # Dimensionless transverse depth derivative; publish separately.
            # A derivative by itself cannot distinguish a groove from an edge.
            out['bin_gradient'][i] = min(out['bin_median_mm'][i]-np.median(residual[x]) for x in shoulders)/3.5
    return out


def aggregate(frames, cfg):
    if not frames: raise ValueError('No frames')
    contrast = np.array([f['rgb']['contrast'] for f in frames])
    rgb_seen = np.array([f['rgb']['observed'] for f in frames])
    depths = np.array([f['depth']['bin_median_mm'] for f in frames])
    depth_support = np.array([f['depth']['bin_supported'] for f in frames])
    usable = np.isfinite(contrast).sum(axis=0)
    frac = rgb_seen.sum(axis=0)/np.maximum(usable, 1)
    joint_frac = (rgb_seen & depth_support).sum(axis=0)/np.maximum(usable, 1)
    missing = np.array([f['depth']['bin_missing_fraction'] for f in frames])
    traces=[f.get('trace',f['rgb']) for f in frames]
    trace_seen=np.array([t['observed'] for t in traces])
    trace_usable=np.array([t.get('usable',np.isfinite(f['rgb']['contrast'])) for t,f in zip(traces,frames)])
    locations=np.array([t['axial_mm'] for t in traces])
    depth_led=all('depth_trace' in f for f in frames) and cfg.trace_strategy=='depth'
    kinds=np.array([t.get('kind',np.zeros(len(t['s']),dtype=int)) for t in traces])
    if depth_led:
        centre=median(np.where(trace_seen,locations,np.nan),axis=0)
        trace_seen &= abs(locations-centre[None,:])<=cfg.depth_temporal_tolerance_mm
    trace_counts=trace_usable.sum(axis=0)
    trace_frac=(trace_seen & trace_usable).sum(axis=0)/np.maximum(trace_counts,1)
    n = contrast.shape[1]; bins = []
    for i in range(n):
        enough = trace_counts[i] >= cfg.min_usable_frames
        if not enough: label = 'INSUFFICIENT_DATA'
        elif trace_frac[i] < cfg.min_frame_support_fraction: label = 'NO_TRACE_SUPPORT'
        elif depth_led:
            measured=((kinds[:,i]==1)&trace_seen[:,i]&trace_usable[:,i]).sum()/max(trace_counts[i],1)
            label='DEPTH_TRACE' if measured>=cfg.min_frame_support_fraction else 'DEPTH_EDGE_CANDIDATE'
        elif joint_frac[i] >= cfg.min_frame_support_fraction: label = 'TRACE_WITH_DEPTH_SUPPORT'
        else: label = 'RGB_TRACE_ONLY'
        finite_depth = depths[:, i][np.isfinite(depths[:, i])]
        bins.append(dict(s0=i/n, s1=(i+1)/n, label=label,
                         rgb_frame_support=float(frac[i]), joint_frame_support=float(joint_frac[i]),
                         rgb_usable_frames=int(usable[i]), depth_usable_frames=int(len(finite_depth)),
                         trace_frame_support=float(trace_frac[i]),trace_usable_frames=int(trace_counts[i]),
                         median_missing_depth_fraction=float(median(missing[:, i])) if np.any(np.isfinite(missing[:, i])) else None,
                         median_axial_mm=float(np.median(locations[trace_seen[:,i],i]) if trace_seen[:,i].any() else np.median(locations[:,i])),
                         median_rgb_contrast=float(median(contrast[:, i])),
                         median_depth_mm=float(np.median(finite_depth)) if len(finite_depth) else None))
    return dict(config=asdict(cfg), frames=len(frames), bins=bins,
                through_thickness='NOT_ASSESSED', residual_intervals=[],
                scores_are='frame support fractions, not calibrated probabilities',
                missing_depth='unobserved, never an open gap',
                recut_authorized=False)


def transform_matrix(translation, quaternion):
    t, q = np.asarray(translation, float), np.asarray(quaternion, float)
    if t.shape != (3,) or q.shape != (4,) or not np.isfinite(np.r_[t, q]).all():
        raise ValueError('Invalid rigid transform')
    norm = np.linalg.norm(q)
    if abs(norm-1) > .01: raise ValueError('Invalid quaternion norm')
    x, y, z, w = q/norm
    out = np.eye(4)
    out[:3, :3] = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                   [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                   [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    out[:3, 3] = t
    return out


def image_array(msg):
    """Respect row padding, units, channel order and endianness explicitly."""
    formats = {'rgb8': ('u1', 3), 'bgr8': ('u1', 3), 'rgba8': ('u1', 4),
               'bgra8': ('u1', 4), 'mono8': ('u1', 1), '16UC1': ('u2', 1), '32FC1': ('f4', 1)}
    if msg.encoding not in formats: raise ValueError('Unsupported image encoding: '+msg.encoding)
    kind, channels = formats[msg.encoding]
    dtype = np.dtype(('>' if msg.is_bigendian else '<')+kind)
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width*channels*dtype.itemsize:
        raise ValueError('Invalid image dimensions/stride')
    if len(msg.data) < msg.step*msg.height: raise ValueError('Truncated image buffer')
    a = np.ndarray((msg.height, msg.width, channels), dtype=dtype, buffer=bytes(msg.data),
                   strides=(msg.step, channels*dtype.itemsize, dtype.itemsize))
    if msg.encoding in ('16UC1', '32FC1'):
        out = a[:, :, 0].astype(float)*(0.001 if msg.encoding == '16UC1' else 1.)
        out[(~np.isfinite(out)) | (out <= 0)] = np.nan
        return out
    if channels == 1: return np.repeat(a, 3, axis=2)
    out = a[:, :, :3]
    return out[:, :, ::-1] if msg.encoding in ('bgr8', 'bgra8') else out


def project(points, k, d):
    p = np.asarray(points, float)
    x, y = p[..., 0]/p[..., 2], p[..., 1]/p[..., 2]
    r2 = x*x+y*y; r4 = r2*r2; r6 = r4*r2
    radial = (1+d[0]*r2+d[1]*r4+d[4]*r6)/(1+d[5]*r2+d[6]*r4+d[7]*r6)
    u = k[0, 0]*(x*radial+2*d[2]*x*y+d[3]*(r2+2*x*x))+k[0, 2]
    v = k[1, 1]*(y*radial+d[2]*(r2+2*y*y)+2*d[3]*x*y)+k[1, 2]
    return np.stack((u, v), axis=-1)


def analyse_observation(rgb, depth, k, d, camera_from_cut, start, end, inward,
                        cfg, bin_size_m=.002, max_depth_pixels=100000):
    """Raw RGB-D ribbon, no idealized thickness interval or global profile fit gate."""
    import cv2
    start, end, inward = (np.asarray(x, float) for x in (start, end, inward))
    length = np.linalg.norm(end-start)
    if not (.001 < length < 1 and .0005 <= bin_size_m <= .01): raise ValueError('Invalid feature size')
    if not np.isfinite(np.r_[start, end, inward]).all() or abs(np.linalg.norm(inward)-1) > .01:
        raise ValueError('Invalid feature geometry')
    n = min(128, max(3, int(np.ceil(length/bin_size_m))))
    ss = np.linspace(0, 1, n*4)
    half_width = cfg.search_half_width_mm+max(cfg.plane_side_outer_mm, cfg.rgb_side_outer_mm)
    zz = np.arange(-half_width, half_width+.01, .5)
    xyz = start[None, None, :]+ss[None, :, None]*(end-start)
    xyz = np.broadcast_to(xyz, (len(zz), len(ss), 3)).copy(); xyz[:, :, 2] += zz[:, None]/1000
    camera = xyz@camera_from_cut[:3, :3].T+camera_from_cut[:3, 3]
    uv = project(camera, k, d)
    valid = (camera[:, :, 2] > .05) & np.isfinite(uv).all(axis=2)
    valid &= (uv[:, :, 0] >= 0) & (uv[:, :, 0] < rgb.shape[1]-1)
    valid &= (uv[:, :, 1] >= 0) & (uv[:, :, 1] < rgb.shape[0]-1)
    maps = np.nan_to_num(uv, nan=-1, posinf=-1, neginf=-1).astype(np.float32)
    strip = cv2.remap(rgb.astype(np.float32)/255., maps[:, :, 0], maps[:, :, 1], cv2.INTER_LINEAR)
    strip[~valid] = np.nan
    raw_strip = cv2.remap(depth.astype(np.float32),maps[:,:,0],maps[:,:,1],cv2.INTER_NEAREST,
                           borderMode=cv2.BORDER_CONSTANT,borderValue=float('nan'))
    raw_strip[~valid] = np.nan
    normal_camera = camera_from_cut[:3,:3]@inward
    normal_depth_mm = ((raw_strip-camera[:,:,2])*(camera/camera[:,:,2,None]@normal_camera))*1000
    trace = rgb_trace(strip, ss, zz, n, cfg, normal_depth_mm)
    # Use unique source pixels in the projected ribbon. Never resample depth
    # into dense virtual points or require a ray to intersect the solid model.
    bounded = uv[valid]
    if not len(bounded): raise ValueError('Feature ribbon outside the RGB image')
    lo = np.maximum(0, np.floor(bounded.min(axis=0))-2).astype(int)
    hi = np.minimum([depth.shape[1]-1, depth.shape[0]-1], np.ceil(bounded.max(axis=0))+2).astype(int)
    stride = max(1, int(np.ceil(np.sqrt(np.prod(hi-lo+1)/max_depth_pixels))))
    u, v = np.meshgrid(np.arange(lo[0], hi[0]+1, stride), np.arange(lo[1], hi[1]+1, stride))
    pixels = np.c_[u.ravel(), v.ravel()].astype(float)
    xy = cv2.undistortPoints(pixels[:, None, :], k, d).reshape(-1, 2)
    rays = np.c_[xy, np.ones(len(xy))]
    cut_from_camera = np.linalg.inv(camera_from_cut)
    direction = rays@cut_from_camera[:3, :3].T; origin = cut_from_camera[:3, 3]
    cosine = direction@inward
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.dot(start-origin, inward)/cosine
        front = origin+t[:, None]*direction
        s = (front-start)@(end-start)/(length*length)
        z = front[:, 2]
    # This is only the local face/ribbon, not an inside/outside-solid classifier.
    keep = (t > .05) & (cosine/np.linalg.norm(direction, axis=1) > .2)
    keep &= (s >= 0) & (s <= 1) & (abs(z) <= half_width/1000)
    measured = depth[v.ravel(), u.ravel()]
    points = origin+measured[:, None]*direction
    depths = (points-start)@inward*1000
    rgb_candidate=trace
    extra={}
    if cfg.trace_strategy=='depth':
        from kerf_depth_locator import depth_trace
        trace=depth_trace(s[keep],z[keep]*1000,depths[keep],n,cfg)
        extra['depth_trace']=trace
        # Report contrast at the geometry-selected location; it cannot veto it.
        nearest=np.abs(rgb_candidate['candidate_axial_mm'][:,None]-trace['axial_mm'][None,:]).argmin(axis=0)
        contrast=rgb_candidate['contrast_grid'][nearest,np.arange(n)]
        rgb_candidate=dict(rgb_candidate,axial_mm=trace['axial_mm'],contrast=contrast,
                           observed=np.isfinite(contrast)&(contrast>=cfg.rgb_min_contrast))
    response = local_depth(s[keep], z[keep]*1000, depths[keep], trace, length*1000, cfg)
    return dict(rgb=rgb_candidate, trace=trace, depth=response, strip=strip, s_grid=ss, axial_grid=zz,
                depth_strip_mm=normal_depth_mm,**extra,
                camera_from_cut=camera_from_cut, start=start, end=end, k=k, d=d,
                raw_depth_pixels=int(keep.sum()), depth_stride=stride)


def fuse_support(frames, cfg, process=None):
    result = aggregate(frames, cfg)
    n = len(result['bins'])
    if process is None: process = [dict(samples=0, arc_samples=0, voltage_samples=0) for _ in range(n)]
    if len(process) != n: raise ValueError('Process/visual bins disagree')
    visible = []
    for i, (b, p) in enumerate(zip(result['bins'], process)):
        gradients = np.array([f['depth'].get('bin_gradient', np.full(n, np.nan))[i] for f in frames])
        b['depth_gradient'] = float(median(gradients)) if np.isfinite(gradients).any() else None
        b['process_samples'] = int(p['samples']); b['arc_samples'] = int(p['arc_samples'])
        b['arc_fraction'] = p['arc_samples']/p['samples'] if p['samples'] else None
        b['voltage_samples'] = int(p['voltage_samples']); b['voltage_support'] = p.get('voltage_support')
        enough = b['trace_usable_frames'] >= cfg.min_usable_frames
        supported = enough and b['trace_frame_support'] >= cfg.min_frame_support_fraction
        visible.append(supported)
        score, weight = .65*b['rgb_frame_support'], .65
        if b['depth_usable_frames'] >= cfg.min_usable_frames:
            score += .25*b['joint_frame_support']; weight += .25
        if p['samples']:
            corroboration = b['arc_fraction']
            if p['voltage_samples']: corroboration *= .7+.3*p['voltage_support']
            score += .1*corroboration; weight += .1
        # This is location support only. P/G verdicts remain separate.
        b['support_score'] = (b['trace_frame_support'] if cfg.trace_strategy=='depth' else float(score/weight)) if enough else None
    longest = run = 0
    for value in visible:
        run = run+1 if value else 0; longest = max(longest, run)
    result['trace_fraction'] = sum(visible)/n; result['longest_trace_fraction'] = longest/n
    if not any(b['trace_usable_frames'] >= cfg.min_usable_frames for b in result['bins']):
        result['identification'] = 'INSUFFICIENT_DATA'
    elif sum(visible)/n >= .5 and longest/n >= .4:
        result['identification'] = 'KERF_LIKE_TRACE'
    elif any(visible): result['identification'] = 'PARTIAL_TRACE_CANDIDATE'
    else: result['identification'] = 'NO_SUPPORTED_TRACE'
    return result


def aligned_process_samples(history, observation_stamp, *, retrospective=False, max_pose_bracket_s=.5, max_delivery_lag_s=2., voltage_median_window_s=.3, diagnostics=None):
    if retrospective:
        from kerf_retrospective_evidence import retrospective_samples
        yield from retrospective_samples(history, observation_stamp, max_pose_bracket_s=max_pose_bracket_s,
            max_delivery_lag_s=max_delivery_lag_s, voltage_median_window_s=voltage_median_window_s, diagnostics=diagnostics)
    else:
        yield from _legacy_aligned_process_samples(history, observation_stamp)


def _legacy_aligned_process_samples(history, observation_stamp):
    """Join measured FK at joint_stamp to recorded IO bracketing that time.

    Recorder arrival time only validates each stream's original freshness.
    No extrapolation, interpolation over state transitions, or IO/pose gaps
    above the existing 250 ms evidence bound. Duplicate source timestamps do
    not create additional spatial evidence. position_valid remains mandatory.
    IOStates has no hardware timestamp: io_stamp is its callback receipt time.
    """
    def ns(t): return int(t.sec)*1000000000+int(t.nanosec)
    first, last = ns(history.header.stamp), observation_stamp
    flags = ('output_on', 'transfer', 'cutting_state', 'analog_valid', 'analog_domain')
    io_by_time, poses = {}, {}
    for sample in sorted(history.samples, key=lambda x: ns(x.stamp)):
        received, it, jt = ns(sample.stamp), ns(sample.io_stamp), ns(sample.joint_stamp)
        if not first <= received < last: continue
        if sample.io_valid and first <= it < last and -5000000 <= received-it <= 250000000:
            old = io_by_time.get(it)
            # A changed state attached to the same IO timestamp is ambiguous.
            if it in io_by_time and (old is None or any(getattr(old, k) != getattr(sample, k) for k in flags)
                                    or old.analog_input_value != sample.analog_input_value):
                io_by_time[it] = None
            else: io_by_time[it] = sample
        elif first <= it < last and it not in io_by_time:
            io_by_time[it] = None  # Explicit invalid readings break interpolation.
        if first <= jt < last:
            # Keep a break at a rejected pose timestamp. Omitting it could
            # interpolate across a short stale-position hole using neighbors.
            fresh = -5000000 <= received-jt <= 250000000
            poses.setdefault(jt, sample if sample.position_valid and fresh else None)
    times = sorted(io_by_time)
    previous_time = None
    for t, pose in sorted(poses.items()):
        # Retain intervening IO too: a short arc dropout must not disappear
        # merely because neither measured joint pose landed inside it.
        span = ([io_by_time[x] for x in times[bisect_left(times, previous_time):bisect_right(times, t)]]
                if previous_time is not None else [])
        previous_time = t
        if pose is None:
            yield t, pose, None
            continue
        i = bisect_left(times, t)
        a = b = None
        if i < len(times) and times[i] == t:
            a = b = io_by_time[t]
        elif 0 < i < len(times) and times[i]-times[i-1] <= 250000000:
            a, b = io_by_time[times[i-1]], io_by_time[times[i]]
        if a is None or b is None or any(getattr(a, k) != getattr(b, k) for k in flags):
            yield t, pose, None
            continue
        value = a.analog_input_value
        if a is not b:
            f = (t-times[i-1])/(times[i]-times[i-1])
            value += f*(b.analog_input_value-value)
        arc_valid = bool(getattr(a,'arc_voltage_valid',False) and getattr(b,'arc_voltage_valid',False))
        arc_value = getattr(a,'arc_voltage_v',0.)
        if arc_valid and a is not b:arc_value += f*(b.arc_voltage_v-arc_value)
        continuous = all(x is not None and all(getattr(x,k)==getattr(a,k) for k in flags) for x in span)
        yield t, pose, SimpleNamespace(**{k:getattr(a,k) for k in flags}, analog_input_value=value,
                                      continuous=continuous, interval_io=span,
                                      arc_voltage_valid=arc_valid, arc_voltage_v=arc_value)


def process_voltage_supported(value, target=4., half_width=2., policy='band',
                              noise_floor=.2, max_voltage=10.):
    """Raw-input activity evidence, not calibrated arc voltage or cut quality."""
    if policy not in ('band', 'above_idle'):
        raise ValueError('voltage.policy must be band or above_idle')
    if not np.isfinite(value): return False
    if policy == 'above_idle': return noise_floor < value <= max_voltage
    return abs(value-target) <= half_width


def process_support(history, observation, n, voltage_enabled=False, voltage_source='raw_analog',
                    target=3.5, half_width=.5, first_observation_stamp=None, *,
                    voltage_policy='band', noise_floor=.2, max_voltage=10., retrospective=False, max_pose_bracket_s=.5, max_delivery_lag_s=2., voltage_median_window_s=.3):
    """Spatial correspondence from measured TCP; never spread telemetry over a plan interval."""
    bins = [dict(samples=0, arc_samples=0, voltage_samples=0, voltage_support=None) for _ in range(n)]
    if history is None or not observation.source_plan_id or not observation.source_execution_version:
        return bins, 'UNAVAILABLE'
    if (history.cut_id != observation.cut_id or history.plan_id != observation.source_plan_id or
        history.feature_id != observation.feature_name or history.execution_version != observation.source_execution_version or
        history.geometry_version != observation.geometry_version or history.pose_version != observation.pose_version or
        history.header.frame_id != observation.header.frame_id):
        return bins, 'LINEAGE_OR_FRAME_MISMATCH'
    if not history.arm_cut_requested: return bins, 'NO_ARM_CUT_REQUESTED'
    def xyz(p): return np.array([p.x, p.y, p.z], dtype=float)
    def ns(t): return int(t.sec)*1000000000+int(t.nanosec)
    pose = observation.cut_pose; q = pose.orientation
    cut_from_world = np.linalg.inv(transform_matrix(xyz(pose.position), [q.x, q.y, q.z, q.w]))
    a, b = xyz(observation.feature_start), xyz(observation.feature_end); delta = b-a
    if delta@delta <= 1e-8: raise ValueError('Invalid process feature extent')
    voltage = [[] for _ in range(n)]
    boundary = ns(observation.header.stamp) if first_observation_stamp is None else first_observation_stamp
    for stamp, sample, io in aligned_process_samples(history, boundary, retrospective=retrospective, max_pose_bracket_s=max_pose_bracket_s, max_delivery_lag_s=max_delivery_lag_s, voltage_median_window_s=voltage_median_window_s):
        if io is None:continue
        p = cut_from_world[:3, :3]@xyz(sample.tcp_position)+cut_from_world[:3, 3]
        if not np.isfinite(p).all(): continue
        s = (p-a)@delta/(delta@delta)
        if s < -1e-4 or s > 1.0001 or abs(p[2]) > .02: continue
        index = min(n-1, max(0, int(s*n))); out = bins[index]; out['samples'] += 1
        arc = bool(io.output_on and io.transfer and io.cutting_state)
        out['arc_samples'] += int(arc)
        if not arc or not voltage_enabled: continue
        valid = io.analog_valid and io.analog_domain == 1 if voltage_source == 'raw_analog' else io.arc_voltage_valid
        value = io.analog_input_value if voltage_source == 'raw_analog' else io.arc_voltage_v
        if valid and np.isfinite(value):
            voltage[index].append(float(process_voltage_supported(value,target,half_width,
                voltage_policy,noise_floor,max_voltage)) if voltage_policy=='above_idle'
                else float(np.exp(-.5*((value-target)/half_width)**2)))
    for out, values in zip(bins, voltage):
        out['voltage_samples'] = len(values)
        if values:
            out['voltage_support'] = float(np.mean(values) if voltage_policy=='above_idle' else np.median(values))
    if not any(b['samples'] for b in bins): return bins, 'NO_VALID_SPATIAL_SAMPLES'
    return bins, 'AVAILABLE_TRUNCATED' if history.truncated else 'AVAILABLE'
