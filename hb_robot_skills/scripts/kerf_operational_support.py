"""Operational kerf support. Scores are coverage indices, NOT probabilities.

P = spatial good-process coverage, G = detectable-gap cell coverage,
S = min(P,G). Geometry/cancellation authorization remains with the BT.
"""
import math
import numpy as np
from kerf_surface_support import transform_matrix, aligned_process_samples


def xyz(p): return np.array([p.x, p.y, p.z], dtype=float)
def ns(t): return int(t.sec)*1000000000+int(t.nanosec)
def pose_matrix(p):
    q = p.orientation
    return transform_matrix(xyz(p.position), [q.x, q.y, q.z, q.w])


def union_length(intervals, lo, hi):
    end = lo; total = 0.
    for a, b in sorted(intervals):
        a, b = max(lo, a), min(hi, b)
        if b > max(a, end): total += b-max(a, end)
        end = max(end, b)
    return min(hi-lo, total)


def merged(intervals):
    out = []
    for a, b in sorted(intervals):
        if b-a <= 1e-10: continue
        if out and a <= out[-1][1]+1e-10: out[-1] = (out[-1][0], max(b, out[-1][1]))
        else: out.append((a, b))
    return out


def intersection(a, b):
    return merged((max(x, u), min(y, v)) for x, y in a for u, v in b if min(y, v)>max(x, u))


def refine_partial_support(bins, processes, gaps, threshold=.8, prior=(), attempted=()):
    """Retain supported portions of a red bin instead of recutting its full width.

    Split only where measured process AND a measured laser cell support overlap.
    No endpoint extrapolation, inferred kerf width, or voltage threshold change.
    Visual location attributes retain their original acquisition-bin resolution.
    """
    out = []
    for b, p, g in zip(bins, processes, gaps):
        lo, hi = b['s0'], b['s1']
        pp = list(p.get('_good', ())); pk = list(p.get('_known', ()))
        gg = list(g.get('_good', ())); gk = list(g.get('_known', ()))
        retained = []
        for old in prior:
            if old['verdict'] != 1: continue
            pieces = [(max(lo, old['s0']), min(hi, old['s1']))]
            for a, z in attempted:
                pieces = [(u, v) for x, y in pieces for u, v in
                          ((x, min(y, a)), (max(x, z), y)) if v>u]
            retained.extend((x,y) for x,y in pieces if y>x)
        for spans in (pp, pk, gg, gk): spans.extend(retained)
        support = intersection(merged(pp), merged(gg))
        full = decide(p, g, threshold)
        # Existing green bins keep their configured acceptance semantics. A
        # partial/red/unknown bin is split at supported span boundaries only.
        cuts = [lo, hi]
        if full['verdict'] != 1:
            cuts += [max(lo, min(hi, x)) for ab in support for x in ab]
        cuts = sorted(set(cuts))
        for a, z in zip(cuts[:-1], cuts[1:]):
            if z-a <= 1e-10: continue
            item = dict(b, s0=a, s1=z)
            if len(cuts)==2 and not retained:
                item.update(full)
            else:
                ppart=dict(p=union_length(pp,a,z)/(z-a), p_coverage=union_length(pk,a,z)/(z-a))
                gpart=dict(g=union_length(gg,a,z)/(z-a), g_coverage=union_length(gk,a,z)/(z-a))
                item.update(decide(ppart,gpart,threshold))
                if item['verdict']==1:
                    item['reason']='measured_process_and_gap_subinterval'
            out.append(item)
    return out



def process_coverage(histories, ob, n, target=4., half_width=2.):
    """Use measured axis intersections, not commanded trajectory time or dwell.

    Interpolate only fresh adjacent samples <=250 ms apart. A complete attempt
    that never dispatched cut motion establishes zero delivered path, even if
    ignition/piercing occurred. Missing/truncated histories cannot establish it.
    Prior attempts retain positive coverage in original feature coordinates.
    """
    good, known = [], []
    latest_complete = False
    for h in histories:
        if (h.cut_id != ob.cut_id or h.feature_id != ob.feature_name or
            h.geometry_version != ob.geometry_version or h.pose_version != ob.pose_version or
            h.header.frame_id != ob.header.frame_id or not h.feature_geometry_valid or
            ns(h.header.stamp) >= ns(ob.header.stamp) or
            h.execution_version > ob.source_execution_version): continue
        current = h.plan_id == ob.source_plan_id and h.execution_version == ob.source_execution_version
        complete = bool(h.attempt_finished and not h.truncated)
        if current: latest_complete = complete
        attempted = [(x.s0, x.s1) for x in h.attempted_intervals
                     if x.segment_id == ob.feature_name and 0 <= x.s0 < x.s1 <= 1]
        if not attempted: continue
        if complete and not h.arm_cut_requested:
            known.extend(attempted)
            continue
        a, b, inward = xyz(h.feature_start), xyz(h.feature_end), xyz(h.feature_inward)
        delta = b-a; length = float(np.linalg.norm(delta))
        if length < .001: continue
        inverse = np.linalg.inv(pose_matrix(h.cut_pose))
        previous = None; reached = []
        for stamp, sample, io in aligned_process_samples(h, ns(ob.header.stamp)):
            if io is None:
                previous = None; continue
            p = inverse[:3, :3]@xyz(sample.tcp_position)+inverse[:3, 3]
            axis = inverse[:3, :3]@xyz(sample.torch_axis)
            incidence = float(axis@inward)
            if not np.isfinite(np.r_[p, axis]).all() or incidence < .2:
                previous = None; continue
            distance = float((a-p)@inward)/incidence
            hit = p+distance*axis
            s = float((hit-a)@delta)/(length*length)
            if abs(hit[2]) > .02 or not -.02 <= distance <= .10 or not -.01 <= s <= 1.01:
                previous = None; continue
            arc = bool(io.output_on and io.transfer and io.cutting_state)
            voltage_valid = io.analog_valid and io.analog_domain == 1 and math.isfinite(io.analog_input_value)
            assessed = not arc or voltage_valid
            supported = arc and voltage_valid and abs(io.analog_input_value-target) <= half_width
            if previous:
                old_t, old_s, old_assessed, old_good = previous
                # No bridging scheduler gaps or off-path transit/return motions.
                if io.continuous and 0 < stamp-old_t <= 250000000 and abs(s-old_s)*length <= .01:
                    lo, hi = sorted((old_s, s))
                    for aa, bb in attempted:
                        interval = max(lo, aa), min(hi, bb)
                        if interval[1] <= interval[0]: continue
                        if assessed and old_assessed: known.append(interval)
                        if supported and old_good and all(math.isfinite(x.analog_input_value) and
                                abs(x.analog_input_value-target)<=half_width for x in io.interval_io):
                            good.append(interval); reached.append(interval)
            previous = (stamp, s, assessed, supported)
        # Successful dispatch completion establishes untraversed planned tails
        # as absent process, but does NOT fill missing telemetry inside the path.
        # Interrupted/unrecorded regions remain unknown; no extrapolated voltage.
    good, known = merged(good), merged(known)
    bins = []
    for i in range(n):
        lo, hi = i/n, (i+1)/n
        p = union_length(good, lo, hi)*n
        coverage = max(p, union_length(known, lo, hi)*n)
        bins.append(dict(p=min(1., p), p_coverage=min(1., coverage),
                         _good=intersection(good,[(lo,hi)]), _known=intersection(known,[(lo,hi)])))
    return bins, latest_complete


def laser_coverage(profile, ob, n):
    bins = [dict(g=0., g_coverage=0.) for _ in range(n)]
    if profile is None: return bins, False
    if (profile.inspection_id != ob.inspection_id or profile.cut_id != ob.cut_id or
        profile.feature_id != ob.feature_name or profile.source_plan_id != ob.source_plan_id or
        profile.source_execution_version != ob.source_execution_version or
        profile.geometry_version != ob.geometry_version or profile.pose_version != ob.pose_version or
        profile.local_context_id != ob.local_context.context_id or
        not profile.sweep_completed or not profile.registration_valid): return bins, False
    for i in range(n):
        lo, hi = i/n, (i+1)/n
        good, known = [], []
        for b in profile.bins:
            if b.interval.segment_id != ob.feature_name or b.sample_cells < 1: continue
            cells = b.sample_cells
            if not (len(b.cell_valid_readings) == len(b.cell_no_edge_readings) ==
                    len(b.cell_median_width_m) == cells): continue
            for c in range(cells):
                aa = b.interval.s0+(b.interval.s1-b.interval.s0)*c/cells
                bb = b.interval.s0+(b.interval.s1-b.interval.s0)*(c+1)/cells
                width = b.cell_median_width_m[c]
                gap = b.cell_valid_readings[c] > 0 and math.isfinite(width) and width > 0
                if gap: good.append((aa, bb))
                if gap or b.cell_no_edge_readings[c] > 0: known.append((aa, bb))
        bins[i] = dict(g=min(1., max(0., union_length(good, lo, hi)*n)),
                       g_coverage=min(1., max(0., union_length(known, lo, hi)*n)),
                       _good=intersection(merged(good),[(lo,hi)]), _known=intersection(merged(known),[(lo,hi)]))
    return bins, True


def decide(p, g, threshold=.8):
    """Bounded evidence: unobserved coverage could still be good, never zero-fill."""
    pp, pc = p['p'], p['p_coverage']; gg, gc = g['g'], g['g_coverage']
    if not all(math.isfinite(x) and -1e-8 <= x <= 1+1e-8 for x in (pp, pc, gg, gc)):
        raise ValueError('Invalid P/G coverage')
    pp, pc, gg, gc = [min(1., max(0., x)) for x in (pp, pc, gg, gc)]
    score = min(pp, gg)
    if pp >= threshold-1e-9 and gg >= threshold-1e-9:
        verdict, reason = 1, 'process_and_gap_supported'
    elif pp+1-pc < threshold-1e-9:
        verdict, reason = 2, 'insufficient_process_support'
    elif gg+1-gc < threshold-1e-9:
        verdict, reason = 2, 'insufficient_gap_support'
    else: verdict, reason = 0, 'unavailable_process_or_gap_coverage'
    return dict(verdict=verdict, reason=reason,
                p=pp if pc > 0 else float('nan'),
                g=gg if gc > 0 else float('nan'),
                score=score if pc > 0 and gc > 0 else float('nan'),
                p_coverage=pc, g_coverage=gc)


def label(b):
    def fmt(x): return f'{x:.2f}' if math.isfinite(x) else '?'
    return f"P={fmt(b['p'])} G={fmt(b['g'])} S={fmt(b['score'])}" + (' UNASSESSED' if endpoint_excluded(b) else '')


ENDPOINT_EXCLUDED = 'endpoint_unassessed_excluded'


def endpoint_excluded(b):
    return b.get('verdict') == 0 and b.get('reason') == ENDPOINT_EXCLUDED


def exclude_unknown_endpoints(bins, length_m, max_m=.004, ready=True):
    """Workflow exclusion, NOT positive evidence or an estimate of the steel edge.

    Only a short contiguous unlocated UNKNOWN prefix/suffix next to a located,
    supported bin qualifies. Interior unknowns, measured negatives, incomplete
    acquisition, and an entirely unobserved feature remain recut candidates.
    P/G, classification, locations and the UNKNOWN enum are preserved.
    """
    if not ready or not bins or not math.isfinite(length_m) or length_m <= 0 or max_m <= 0:
        return bins
    result = [dict(b) for b in bins]
    for indices in (list(range(len(result))), list(reversed(range(len(result))))):
        pending = []
        for i in indices:
            b = result[i]
            if b['verdict'] == 0 and not b['trace_located']:
                pending.append(i)
                continue
            if pending and b['verdict'] == 1 and b['trace_located']:
                extent = sum(result[j]['s1']-result[j]['s0'] for j in pending)*length_m
                if extent <= max_m+1e-10:
                    for j in pending: result[j]['reason'] = ENDPOINT_EXCLUDED
            break
    return result


def color(verdict):
    return (40, 220, 60) if verdict == 1 else (240, 45, 45) if verdict == 2 else (150, 150, 150)
