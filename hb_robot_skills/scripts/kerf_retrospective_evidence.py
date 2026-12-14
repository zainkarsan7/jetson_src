"""Post-process measurement timestamps; never relax live control watchdogs."""
from bisect import bisect_left, bisect_right
from types import SimpleNamespace
from statistics import median
import math


def ns(t):
    return int(t.sec)*1000000000+int(t.nanosec)


def xyz(p):
    return tuple(float(getattr(p, k)) for k in 'xyz')


def finite_pose(p):
    return (all(math.isfinite(x) for x in xyz(p.tcp_position)+xyz(p.torch_axis))
            and .9 <= sum(x*x for x in xyz(p.torch_axis)) <= 1.1)


def retrospective_samples(history, observation_stamp, *, max_pose_bracket_s=.5,
                          max_delivery_lag_s=2., voltage_median_window_s=.3,
                          diagnostics=None):
    """Map each retained IO sample to a bracketing measured FK trajectory.

    position_valid is a live-age flag in this recorder. A finite FK pose whose
    only rejection was age is usable at joint_stamp, never at arrival time.
    No commanded-path fallback, extrapolation, or crossing torch-state changes.
    Raw history is immutable. Median filtering is bounded in time and applies
    only to valid analogue values inside one unchanged process-state episode.
    """
    for value, low, high in ((max_pose_bracket_s, .01, 1.),
                             (max_delivery_lag_s, .25, 10.),
                             (voltage_median_window_s, 0., 1.)):
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid retrospective evidence timing parameter')
    counts = diagnostics if diagnostics is not None else {}
    def count(key, amount=1): counts[key] = counts.get(key, 0)+amount
    first, last = ns(history.header.stamp), observation_stamp
    flags = ('output_on', 'transfer', 'cutting_state', 'analog_valid', 'analog_domain')
    io, poses = {}, {}
    for sample in sorted(history.samples, key=lambda x: ns(x.stamp)):
        received, it, jt = ns(sample.stamp), ns(sample.io_stamp), ns(sample.joint_stamp)
        if not first <= received < last: continue
        if first <= it < last:
            valid = sample.io_valid and -5000000 <= received-it <= 250000000
            if it not in io:
                io[it] = sample if valid else None
            elif (not valid or io[it] is None or
                  any(getattr(io[it], k) != getattr(sample, k) for k in flags) or
                  io[it].analog_input_value != sample.analog_input_value):
                io[it] = None
        if not first <= jt < last: continue
        age = received-jt
        late = 250000000 < age <= int(max_delivery_lag_s*1e9)
        valid = (finite_pose(sample) and -5000000 <= age <= int(max_delivery_lag_s*1e9)
                 and (sample.position_valid or late))
        if jt not in poses:
            poses[jt] = sample if valid else None
            if valid and late: count('late_pose_anchors_recovered')
        elif not valid or poses[jt] is None or any(abs(a-b)>1e-6 for a,b in
                zip(xyz(poses[jt].tcp_position)+xyz(poses[jt].torch_axis),
                    xyz(sample.tcp_position)+xyz(sample.torch_axis))):
            poses[jt] = None

    times, ptimes = sorted(io), sorted(poses)
    # Episode IDs prevent a median window crossing OFF, transfer loss, invalid
    # IO, or a real telemetry gap. No filtering of those digital predicates.
    episodes = {}; episode = 0; previous = None; filtered = {}
    for t in times:
        sample = io[t]
        if (previous is None or sample is None or io[previous] is None or
            t-previous > 250000000 or
            any(getattr(sample,k)!=getattr(io[previous],k) for k in flags)):
            episode += 1
        episodes[t] = episode; previous = t
    half = int(voltage_median_window_s*1e9/2)
    for t in times:
        sample = io[t]
        if sample is None: filtered[t] = None; continue
        raw = float(sample.analog_input_value)
        values = [io[x].analog_input_value for x in
                  times[bisect_left(times,t-half):bisect_right(times,t+half)]
                  if io[x] is not None and episodes[x]==episodes[t] and
                  io[x].analog_valid and io[x].analog_domain==1 and
                  math.isfinite(io[x].analog_input_value)]
        value = float(median(values)) if len(values)>=3 else raw
        if math.isfinite(raw) and value != raw: count('voltage_samples_filtered')
        filtered[t] = SimpleNamespace(**{k:getattr(sample,k) for k in flags},
            analog_input_value=value, raw_analog_input_value=raw,
            arc_voltage_valid=getattr(sample,'arc_voltage_valid',False),
            arc_voltage_v=getattr(sample,'arc_voltage_v',0.))

    previous = None
    for t in times:
        sample = filtered[t]; pose = None
        i = bisect_left(ptimes,t)
        if i < len(ptimes) and ptimes[i] == t:
            pose = poses[t]
        elif sample is not None and 0 < i < len(ptimes):
            ta,tb = ptimes[i-1],ptimes[i]; a,b = poses[ta],poses[tb]
            # A measured trajectory segment must have valid endpoints and no
            # digital process transition anywhere inside the bracket.
            span = times[bisect_left(times,ta):bisect_right(times,tb)]
            stable = all(filtered[x] is not None and episodes[x]==episodes[t] for x in span)
            if (a is not None and b is not None and stable and
                    tb-ta <= int(max_pose_bracket_s*1e9) and
                    sum((x-y)**2 for x,y in zip(xyz(a.tcp_position),xyz(b.tcp_position))) <= .01**2):
                f=(t-ta)/(tb-ta)
                p=[x+f*(y-x) for x,y in zip(xyz(a.tcp_position),xyz(b.tcp_position))]
                v=[x+f*(y-x) for x,y in zip(xyz(a.torch_axis),xyz(b.torch_axis))]
                length=math.sqrt(sum(x*x for x in v))
                if length>.9:
                    pose=SimpleNamespace(tcp_position=SimpleNamespace(**dict(zip('xyz',p))),
                        torch_axis=SimpleNamespace(**dict(zip('xyz',[x/length for x in v]))))
                    count('interpolated_voltage_positions')
        if pose is None or sample is None:
            count('unmapped_io_samples'); previous=None
            yield t,None,None
            continue
        sample.continuous=(previous is not None and t-previous<=250000000 and
                           episodes[t]==episodes[previous])
        sample.interval_io=([filtered[previous],sample] if sample.continuous else [])
        count('mapped_io_samples'); previous=t
        yield t,pose,sample


def compatible_laser(profile, ob):
    return (profile.cut_id==ob.cut_id and profile.feature_id==ob.feature_name and
            profile.geometry_version==ob.geometry_version and profile.pose_version==ob.pose_version and
            profile.local_context_id==ob.local_context.context_id and
            profile.source_execution_version<=ob.source_execution_version and
            profile.inspection_id<=ob.inspection_id and profile.sweep_completed and profile.registration_valid)


def accumulated_laser_cells(current, profiles, histories, ob):
    """Pool independent complete sweeps on unchanged exact spatial cells.

    Re-publishing an inspection replaces its aggregate, never adds votes.
    A subsequent dispatched cut invalidates only intersected cells. Different
    geometry/localization/feature epochs do not share counts. Welding requires
    a new cut/geometry identity, since it is unobservable to this software.
    """
    unique={}
    for p in list(profiles)+[current]:
        if p is None or not compatible_laser(p,ob): continue
        key=(p.inspection_id,p.feature_id)
        unique[key]=p
    matching=[h for h in histories if h.cut_id==ob.cut_id and h.feature_id==ob.feature_name and
              h.geometry_version==ob.geometry_version and h.pose_version==ob.pose_version and
              h.execution_version<=ob.source_execution_version]
    current_known=any(h.execution_version==ob.source_execution_version and
                      h.plan_id==ob.source_plan_id for h in matching)
    cells={}
    for p in unique.values():
        if p.source_execution_version!=ob.source_execution_version and not current_known: continue
        changes=[x for h in matching if p.source_execution_version<h.execution_version and h.arm_cut_requested
                 for x in h.attempted_intervals if x.segment_id==ob.feature_name]
        for b in p.bins:
            if b.interval.segment_id!=ob.feature_name or b.sample_cells<1:continue
            if not (len(b.cell_valid_readings)==len(b.cell_no_edge_readings)==
                    len(b.cell_median_width_m)==b.sample_cells):continue
            for i in range(b.sample_cells):
                a=b.interval.s0+(b.interval.s1-b.interval.s0)*i/b.sample_cells
                z=b.interval.s0+(b.interval.s1-b.interval.s0)*(i+1)/b.sample_cells
                if not 0<=a<z<=1 or any(min(z,x.s1)>max(a,x.s0)+1e-10 for x in changes):continue
                positive=int(b.cell_valid_readings[i]); negative=int(b.cell_no_edge_readings[i])
                width=b.cell_median_width_m[i]
                if positive<0 or negative<0 or (positive and (not math.isfinite(width) or width<=0)):continue
                key=(round(a,10),round(z,10))
                item=cells.setdefault(key,dict(s0=a,s1=z,positive=0,no_edge=0,width_sum=0.,scans=0))
                item['positive']+=positive;item['no_edge']+=negative;item['scans']+=1
                if positive:item['width_sum']+=positive*width
    for item in cells.values():
        item['width_m']=item.pop('width_sum')/item['positive'] if item['positive'] else float('nan')
    return cells


def measured_reentry_join(histories, ob, inboard_m, extra_m, *, target=4., half_width=2.,
                          voltage_policy='above_idle', noise_floor=.2, max_voltage=10.,
                          retrospective=True, max_pose_bracket_s=.5, max_delivery_lag_s=2.,
                          voltage_median_window_s=.3, provenance=None):
    """Recover a measured full-flange join across untouched later recuts.

    The source history, not an earlier green verdict, establishes the join.
    Require the current completed history and identical corrected geometry.
    Later dispatched intervals invalidate overlapping joins. Current measured
    G must still qualify independently; this never fills missing P.
    """
    from kerf_operational_support import xyz as vector, pose_matrix
    import numpy as np
    detail=provenance if provenance is not None else {}
    detail.clear();detail['reason']='no_eligible_measured_join'
    if (not retrospective or ob.feature_name not in ('top_flange','bottom_flange') or
            not all(math.isfinite(x) for x in (inboard_m,extra_m)) or
            not 0<inboard_m<=.02 or not 0<extra_m<=.02):return None
    # Select the latest snapshot per attempt, independently of arrival order.
    attempts={}
    for h in histories:
        if (h.cut_id!=ob.cut_id or h.feature_id!=ob.feature_name or
                h.geometry_version!=ob.geometry_version or h.pose_version!=ob.pose_version or
                h.header.frame_id!=ob.header.frame_id or ns(h.header.stamp)>=ns(ob.header.stamp) or
                h.execution_version>ob.source_execution_version):continue
        key=(h.execution_version,h.plan_id)
        if key not in attempts or ns(h.header.stamp)>ns(attempts[key].header.stamp):attempts[key]=h
    current=attempts.get((ob.source_execution_version,ob.source_plan_id))
    if current is None or not (current.feature_geometry_valid and current.attempt_finished and not current.truncated):
        detail['reason']='current_history_missing_or_incomplete';return None

    def same_geometry(a,b):
        # Numerical identity of the retained cut geometry, not a spatial gate.
        values_a=np.r_[vector(a.feature_start),vector(a.feature_end),vector(a.feature_inward),pose_matrix(a.cut_pose).ravel()]
        values_b=np.r_[vector(b.feature_start),vector(b.feature_end),vector(b.feature_inward),pose_matrix(b.cut_pose).ravel()]
        return (a.feature_geometry_valid and b.feature_geometry_valid and
                np.isfinite(values_a).all() and np.isfinite(values_b).all() and
                np.allclose(values_a,values_b,rtol=0.,atol=1e-8))

    ordered=sorted(attempts.values(),key=lambda h:(h.execution_version,ns(h.header.stamp),h.plan_id))
    options=dict(target=target,half_width=half_width,voltage_policy=voltage_policy,
        noise_floor=noise_floor,max_voltage=max_voltage,max_pose_bracket_s=max_pose_bracket_s,
        max_delivery_lag_s=max_delivery_lag_s,voltage_median_window_s=voltage_median_window_s)
    for source in reversed(ordered):
        if source.execution_version==current.execution_version and source.plan_id!=current.plan_id:continue
        if not same_geometry(source,current):
            detail['reason']='corrected_geometry_changed';continue
        join=_measured_reentry_join_from_history(source,ob,inboard_m,extra_m,**options)
        if join is None:continue
        later=[h for h in ordered if h.execution_version>source.execution_version]
        invalidated=False
        for h in later:
            if not h.arm_cut_requested:continue
            intervals=[x for x in h.attempted_intervals if x.segment_id==ob.feature_name]
            if (not same_geometry(source,h) or not intervals or
                    any(not (math.isfinite(x.s0) and math.isfinite(x.s1) and 0<=x.s0<x.s1<=1) for x in intervals)):
                detail['reason']='later_attempt_geometry_or_interval_unknown';invalidated=True;break
            if any(min(join[1],x.s1)>max(join[0],x.s0)+1e-10 for x in intervals):
                detail['reason']='later_cut_overlaps_join';invalidated=True;break
        if invalidated:continue
        detail.update(reason='measured_join_retained' if later else 'measured_current_join',
            source_plan_id=source.plan_id,source_execution_version=source.execution_version,
            source_stamp_ns=ns(source.header.stamp),current_plan_id=current.plan_id,
            current_execution_version=current.execution_version,retained=bool(later),
            later_attempts=len(later),source_motion_finished=bool(source.motion_finished))
        return join
    return None


def _measured_reentry_join_from_history(h, ob, inboard_m, extra_m, *, target, half_width,
        voltage_policy, noise_floor, max_voltage, max_pose_bracket_s, max_delivery_lag_s,
        voltage_median_window_s):
    """Qualify the local recipe as soon as its measured forward leg exists.

    A closed history may end in any later torch/process fault. Neither whole-cut
    completion nor later active episodes can revoke an already measured join.
    This establishes geometry only; the caller still requires measured G=1.
    """
    from kerf_operational_support import xyz as vector, pose_matrix
    from kerf_surface_support import process_voltage_supported
    import numpy as np
    if not (h.feature_geometry_valid and h.attempt_finished and
            not h.truncated and h.arm_cut_requested and len(h.attempted_intervals)==1):return None
    attempted=h.attempted_intervals[0]
    if attempted.segment_id!=ob.feature_name or abs(attempted.s0)>1e-8 or abs(attempted.s1-1)>1e-8:return None
    a,b,inward=vector(h.feature_start),vector(h.feature_end),vector(h.feature_inward)
    delta=b-a; length=float(np.linalg.norm(delta))
    if length<=2*(inboard_m+extra_m):return None
    inverse=np.linalg.inv(pose_matrix(h.cut_pose)); completed=[]; current=None; off_since=False
    for t,pose,io in retrospective_samples(h,ns(ob.header.stamp),max_pose_bracket_s=max_pose_bracket_s,
            max_delivery_lag_s=max_delivery_lag_s,voltage_median_window_s=voltage_median_window_s):
        active=io is not None and io.output_on and io.transfer and io.cutting_state
        if not active:
            if current is not None and len(current['s'])>=2:completed.append(current)
            current=None
            if io is not None and not io.output_on:off_since=True
            continue
        if current is None:
            current={'s':[],'off_before':off_since};off_since=False
        if pose is None or not (io.analog_valid and io.analog_domain==1 and math.isfinite(io.analog_input_value) and
                process_voltage_supported(io.analog_input_value,target,half_width,voltage_policy,noise_floor,max_voltage)):continue
        p=inverse[:3,:3]@vector(pose.tcp_position)+inverse[:3,3];axis=inverse[:3,:3]@vector(pose.torch_axis)
        incidence=float(axis@inward)
        if incidence<.2:continue
        distance=float((a-p)@inward)/incidence;hit=p+distance*axis;s=float((hit-a)@delta)/(length*length)
        if abs(hit[2])>.02 or not -.02<=distance<=.10 or not -.01<=s<=1.05:continue
        current['s'].append(s)
        # Stop at the first measured local recipe. Looking at the whole
        # forward leg (or counting all later episodes) lets an unrelated later
        # interruption erase evidence that was already established here.
        if len(current['s'])<2 or not current['off_before'] or not completed:continue
        back,forward=completed[-1]['s'],current['s'];lo,hi=max(back),min(forward)
        if ((back[0]-back[-1])*length<.0005 or (forward[-1]-forward[0])*length<.0005 or
                abs(lo*length-inboard_m)>.0005 or abs(hi*length-inboard_m-extra_m)>.0005 or
                not 0<lo<hi<.5 or (hi-lo)*length>extra_m+.001):continue
        return lo,hi
    return None
