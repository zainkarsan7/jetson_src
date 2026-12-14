"""Operational kerf support. Scores are coverage indices, NOT probabilities.

P = spatial good-process coverage, G = detectable-gap cell coverage,
S is policy-selected: legacy min(P,G) or gap-weighted support. Missing coverage
defines score bounds, not a probability. Motion authorization stays with the BT.
"""
import math
import numpy as np
from kerf_surface_support import transform_matrix, aligned_process_samples, process_voltage_supported


REGION_PREFIX = 'extremity_fraction_v1:'
GAP_LED_PREFIX = 'gap_led_fraction_v1:'
JOIN_PREFIX = ';reentry_join_v1:'


def base_policy(policy):
    return policy.split(';', 1)[0]


def reentry_join(policy):
    if ';' not in policy: return None
    base, suffix = policy.split(';', 1)
    if not suffix.startswith(JOIN_PREFIX[1:]): raise ValueError('Invalid join policy suffix')
    parts = suffix[len(JOIN_PREFIX)-1:].split(':')
    if len(parts)!=2 or any(not x or any(c not in '0123456789.eE+-' for c in x) for x in parts):
        raise ValueError('Invalid re-entry join bounds')
    a,z=map(float,parts)
    if not all(math.isfinite(v) for v in (a,z)) or not 0<a<z<.5:
        raise ValueError('Invalid re-entry join interval')
    return a,z


def with_reentry_join(policy, join):
    if join is None: return policy
    result=base_policy(policy)+JOIN_PREFIX+':'.join(format(x,'.17g') for x in join)
    reentry_join(result)
    return result



def is_gap_led_policy(policy):
    return base_policy(policy).startswith(GAP_LED_PREFIX)


def is_extremity_policy(policy):
    policy=base_policy(policy)
    return policy == 'extremity_10_80_10' or policy.startswith((REGION_PREFIX, GAP_LED_PREFIX))


def edge_fraction(policy):
    policy=base_policy(policy)
    if policy == 'extremity_10_80_10': return .1
    prefix = GAP_LED_PREFIX if is_gap_led_policy(policy) else REGION_PREFIX
    if not policy.startswith(prefix): return 0.
    value = policy[len(prefix):]
    if not value or any(c not in '0123456789.eE+-' for c in value):
        raise ValueError('Invalid resolved edge fraction')
    f = float(value)
    if not math.isfinite(f) or not 0 <= f < .5:
        raise ValueError('Resolved edge fraction must be in [0, .5)')
    return f


def resolve_region_policy(policy, feature_name, feature_length_m, inboard_m):
    if policy not in ('extremity_inboard', 'gap_led_inboard'): return policy
    if not math.isfinite(feature_length_m) or feature_length_m <= 0:
        raise ValueError('Original feature length must be positive')
    if not math.isfinite(inboard_m) or not 0 <= inboard_m <= .02:
        raise ValueError('flange_lead_in_m must be in [0, .02]')
    # Webs have no flange entry motion. For overlapping end regions disable
    # relaxation instead of silently eliminating the stricter middle region.
    f = inboard_m/feature_length_m if feature_name in ('top_flange','bottom_flange') else 0.
    if f >= .5: f = 0.
    return (GAP_LED_PREFIX if policy=='gap_led_inboard' else REGION_PREFIX)+format(f, '.17g')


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


def subtract_intervals(intervals, removed):
    pieces = merged(intervals)
    for a, z in merged(removed):
        pieces = [(u, v) for x, y in pieces for u, v in
                  ((x, min(y, a)), (max(x, z), y)) if v > u]
    return pieces


def refine_partial_support(bins, processes, gaps, threshold=.8, prior=(), attempted=(),
                           policy='minimum', gap_weight=.8):
    """Retain supported portions of a red bin instead of recutting its full width.

    Split only where measured process AND a measured laser cell support overlap.
    No endpoint extrapolation, inferred kerf width, or voltage threshold change.
    Visual location attributes retain their original acquisition-bin resolution.
    """
    validate_policy(policy, gap_weight, threshold)
    if policy in ('extremity_inboard','gap_led_inboard'): raise ValueError('Resolve regional policy using original feature length first')
    if base_policy(policy)=='gap_weighted' or is_extremity_policy(policy):
        return _refine_weighted_support(bins, processes, gaps, threshold, prior, attempted, gap_weight, policy)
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


def _refine_weighted_support(bins, processes, gaps, threshold, prior, attempted, weight, policy='gap_weighted'):
    """Preserve laser cell boundaries; never average a measured no-gap cell away.

    Retain the actual evidence spans from prior accepted intervals outside the
    new attempt. Fresh assessed laser cells supersede cached gap evidence,
    including outside that attempt. Acceptance must not manufacture P=1/G=1.
    """
    out = []
    keys = ('_process_good', '_process_known', '_gap_good', '_gap_known')
    for b, p, g in zip(bins, processes, gaps):
        lo, hi = b['s0'], b['s1']
        spans = [list(source.get(key, ())) for source, key in
                 ((p, '_good'), (p, '_known'), (g, '_good'), (g, '_known'))]
        current_gap_known = list(g.get('_known', ()))
        for old in prior:
            if old['verdict'] != 1: continue
            pieces = [(max(lo, old['s0']), min(hi, old['s1']))]
            for a, z in attempted:
                pieces = [(u, v) for x, y in pieces for u, v in
                          ((x, min(y, a)), (max(x, z), y)) if v > u]
            for dest, key in zip(spans, keys):
                retained = intersection(old.get(key, ()), pieces)
                if key in ('_gap_good', '_gap_known'):
                    retained = subtract_intervals(retained, current_gap_known)
                dest.extend(retained)
        pp, pk, gg, gk = [intersection(merged(x), [(lo, hi)]) for x in spans]
        # All spatial changes in gap evidence are retained, even if the whole
        # bin's average score would pass. This keeps a short negative/unknown
        # laser cell actionable beside good cells.
        f=edge_fraction(policy)
        boundaries = {x for x in (f,1-f) if lo < x < hi} if is_extremity_policy(policy) else set()
        join=reentry_join(policy)
        if join: boundaries.update(x for x in join if lo<x<hi)
        cuts = sorted({lo, hi} | {x for ab in gg+gk for x in ab} | boundaries)
        for a, z in zip(cuts[:-1], cuts[1:]):
            if z-a <= 1e-10: continue
            ppart = dict(p=union_length(pp,a,z)/(z-a), p_coverage=union_length(pk,a,z)/(z-a))
            gpart = dict(g=union_length(gg,a,z)/(z-a), g_coverage=union_length(gk,a,z)/(z-a))
            item = dict(b, s0=a, s1=z)
            edge = is_extremity_policy(policy) and extremity_interval(a,z,f)
            effective = .8 if edge else weight
            item.update(decide(ppart,gpart,threshold,'gap_weighted',effective))
            # Explicit canned-entry join: preserve P/coverage, use fully qualified
            # laser G only for missing process inside the measured entry bounds.
            # Fully measured bad P and missing/negative G retain normal scoring.
            if (not is_gap_led_policy(policy) and join and a>=join[0]-1e-10 and z<=join[1]+1e-10 and
                    ppart['p_coverage']<1.-1e-8 and gpart['g']>=1.-1e-9 and gpart['g_coverage']>=1.-1e-9):
                item.update(verdict=1,reason='flange_reentry_join_gap_confirmed',
                            score=gpart['g'],score_upper=gpart['g'],reentry_join=True)

            if is_gap_led_policy(policy):
                # Laser cells were qualified before this spatial split. Keep P,
                # coverage and weighted S unchanged; S is diagnostic here.
                if gpart['g_coverage']>=1.-1e-9 and gpart['g']>=1.-1e-9:
                    item.update(verdict=1,reason='qualified_laser_gap')
                elif gpart['g_coverage']>=1.-1e-9 and gpart['g']<=1e-9:
                    item.update(verdict=2,reason='measured_no_gap')
                else:
                    item.update(verdict=0,reason='laser_evidence_unassessed')
                item['decision_basis']='qualified_gap'
            if is_extremity_policy(policy):
                item['region']='edge' if edge else 'middle'
                item['edge_fraction']=f
                item['effective_gap_weight']=effective
            for key, data in zip(keys,(pp,pk,gg,gk)):
                item[key] = intersection(data,[(a,z)])
            out.append(item)
    return out


def validate_policy(policy, gap_weight, threshold=.8):
    join=reentry_join(policy)
    policy=base_policy(policy)
    if join and (is_gap_led_policy(policy) or not (is_extremity_policy(policy) or policy=='gap_weighted')):
        raise ValueError('Join requires a spatial weighted policy')
    if policy not in ('minimum', 'gap_weighted', 'extremity_inboard', 'gap_led_inboard') and not is_extremity_policy(policy):
        raise ValueError('Unknown support_policy: '+policy)
    if is_extremity_policy(policy): edge_fraction(policy)
    if not math.isfinite(gap_weight) or not .5 <= gap_weight <= 1.:
        raise ValueError('gap_weight must be in [.5, 1]')
    if not math.isfinite(threshold) or not .5 < threshold <= 1.:
        raise ValueError('acceptance_threshold must be in (.5, 1]')



def process_coverage(histories, ob, n, target=4., half_width=2., *,
                     voltage_policy='band', noise_floor=.2, max_voltage=10., retrospective=False, max_pose_bracket_s=.5, max_delivery_lag_s=2., voltage_median_window_s=.3, diagnostics=None):
    """Use measured axis intersections, not commanded trajectory time or dwell.

    Align valid IO with measured poses; retrospective mode also recovers late
    poses at their source timestamps within bounded brackets. A complete attempt
    that never dispatched cut motion establishes zero delivered path, even if
    ignition/piercing occurred. Missing/truncated histories cannot establish it.
    Torch-off repositioning/recovery never supplies process coverage. A new
    dispatched attempt supersedes older negative coverage inside its interval;
    missing/stale cutting positions remain unassessed. Prior positive coverage
    is retained in original feature coordinates.
    """
    good, known = [], []
    latest_complete = False
    # Arrival order is not execution order (including transient-local replay).
    for h in sorted(histories, key=lambda h: (h.execution_version, ns(h.header.stamp), h.plan_id)):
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
        if not h.arm_cut_requested:
            continue
        # An earlier no-cut/negative attempt cannot fill telemetry holes in a
        # later recut. Keep earlier positive spans separately, below.
        known = subtract_intervals(known, attempted)
        a, b, inward = xyz(h.feature_start), xyz(h.feature_end), xyz(h.feature_inward)
        delta = b-a; length = float(np.linalg.norm(delta))
        if length < .001: continue
        inverse = np.linalg.inv(pose_matrix(h.cut_pose))
        previous = None
        for stamp, sample, io in aligned_process_samples(h, ns(ob.header.stamp), retrospective=retrospective, max_pose_bracket_s=max_pose_bracket_s, max_delivery_lag_s=max_delivery_lag_s, voltage_median_window_s=voltage_median_window_s, diagnostics=diagnostics):
            if io is None or not io.output_on:
                # Recovery, re-entry connections and tail returns are torch
                # OFF. They are not observations of failed cutting. Reset the
                # chain so interpolation cannot cross an OFF motion either.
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
            supported = arc and voltage_valid and process_voltage_supported(
                io.analog_input_value,target,half_width,voltage_policy,noise_floor,max_voltage)
            if previous:
                old_t, old_s, old_assessed, old_good = previous
                # No bridging scheduler gaps or off-path transit/return motions.
                if io.continuous and 0 < stamp-old_t <= 250000000 and abs(s-old_s)*length <= .01:
                    lo, hi = sorted((old_s, s))
                    for aa, bb in attempted:
                        interval = max(lo, aa), min(hi, bb)
                        if interval[1] <= interval[0]: continue
                        if assessed and old_assessed: known.append(interval)
                        if supported and old_good and all(process_voltage_supported(x.analog_input_value,
                                target,half_width,voltage_policy,noise_floor,max_voltage) for x in io.interval_io):
                            good.append(interval)
            previous = (stamp, s, assessed, supported)
        # No completion flag, OFF return or nominal trajectory fills an
        # unmeasured part of a dispatched cut. Voltage is not extrapolated.
    good = merged(good)
    known = merged(known + good)
    bins = []
    for i in range(n):
        lo, hi = i/n, (i+1)/n
        p = union_length(good, lo, hi)*n
        coverage = max(p, union_length(known, lo, hi)*n)
        bins.append(dict(p=min(1., p), p_coverage=min(1., coverage),
                         _good=intersection(good,[(lo,hi)]), _known=intersection(known,[(lo,hi)])))
    return bins, latest_complete


def validate_laser_consensus(min_readings=3, min_fraction=.6):
    if isinstance(min_readings, bool) or not isinstance(min_readings, int) or min_readings < 1:
        raise ValueError('laser.min_gap_readings must be a positive integer')
    if not math.isfinite(min_fraction) or not .5 < min_fraction <= 1.:
        raise ValueError('laser.min_gap_fraction must be in (.5, 1]')


def laser_cell_support(positive, no_edge, width, min_readings=3, min_fraction=.6, min_assessed=0):
    """Qualify one spatial cell; invalid sensor replies never vote no-gap.

    More than one positive and agreement against assessed NO_EDGE readings are
    required. Too few replies remain unassessed, not an invented zero width.
    Counts come from unique timestamp-checked readings in the laser receiver.
    """
    total = positive + no_edge
    if positive < 0 or no_edge < 0 or (positive and (not math.isfinite(width) or width <= 0)):
        return False, False, 'invalid_cell_evidence'
    if total < max(min_readings, min_assessed):
        return False, False, 'insufficient_assessed_readings'
    fraction = positive / total
    if fraction < min_fraction - 1e-12:
        return False, True, 'insufficient_gap_agreement'
    if positive < min_readings:
        return False, False, 'insufficient_positive_readings'
    return True, True, 'gap_consensus'


def laser_coverage(profile, ob, n, min_readings=3, min_fraction=.6, diagnostics=None, *,
                   profiles=(), histories=(), accumulate=False, min_assessed=0):
    validate_laser_consensus(min_readings, min_fraction)
    bins = [dict(g=0., g_coverage=0.) for _ in range(n)]
    if profile is None: return bins, False
    if (profile.inspection_id != ob.inspection_id or profile.cut_id != ob.cut_id or
        profile.feature_id != ob.feature_name or profile.source_plan_id != ob.source_plan_id or
        profile.source_execution_version != ob.source_execution_version or
        profile.geometry_version != ob.geometry_version or profile.pose_version != ob.pose_version or
        profile.local_context_id != ob.local_context.context_id or
        not profile.sweep_completed or not profile.registration_valid): return bins, False
    pooled={}
    if accumulate:
        from kerf_retrospective_evidence import accumulated_laser_cells
        pooled=accumulated_laser_cells(profile,profiles,histories,ob)
    good, known = [], []
    for b in profile.bins:
        if b.interval.segment_id != ob.feature_name or b.sample_cells < 1: continue
        cells = b.sample_cells
        if not (len(b.cell_valid_readings) == len(b.cell_no_edge_readings) ==
                len(b.cell_median_width_m) == cells): continue
        for c in range(cells):
            aa = b.interval.s0+(b.interval.s1-b.interval.s0)*c/cells
            bb = b.interval.s0+(b.interval.s1-b.interval.s0)*(c+1)/cells
            positive, no_edge = int(b.cell_valid_readings[c]), int(b.cell_no_edge_readings[c])
            item=pooled.get((round(aa,10),round(bb,10)), {})
            positive=item.get('positive',positive);no_edge=item.get('no_edge',no_edge)
            width=item.get('width_m',b.cell_median_width_m[c])
            gap, assessed, reason = laser_cell_support(positive, no_edge,
                width, min_readings, min_fraction, min_assessed)
            if gap: good.append((aa, bb))
            if assessed: known.append((aa, bb))
            if diagnostics is not None:
                diagnostics.append(dict(s0=aa, s1=bb, positive=positive, no_edge=no_edge,
                    width_m=width, gap=gap, assessed=assessed, reason=reason, scans=item.get('scans',1)))
    good, known = merged(good), merged(known)
    for i in range(n):
        lo, hi = i/n, (i+1)/n
        bins[i] = dict(g=min(1., max(0., union_length(good, lo, hi)*n)),
                       g_coverage=min(1., max(0., union_length(known, lo, hi)*n)),
                       _good=intersection(good,[(lo,hi)]), _known=intersection(known,[(lo,hi)]))
    return bins, True


def decide(p, g, threshold=.8, policy='minimum', gap_weight=.8):
    """Bounded evidence: unobserved coverage could still be good, never zero-fill."""
    validate_policy(policy, gap_weight, threshold)
    if is_extremity_policy(policy) or policy in ('extremity_inboard','gap_led_inboard'):
        raise ValueError('Regional policy requires refine_partial_support with original-feature intervals')
    pp, pc = p['p'], p['p_coverage']; gg, gc = g['g'], g['g_coverage']
    if not all(math.isfinite(x) and -1e-8 <= x <= 1+1e-8 for x in (pp, pc, gg, gc)):
        raise ValueError('Invalid P/G coverage')
    pp, pc, gg, gc = [min(1., max(0., x)) for x in (pp, pc, gg, gc)]
    if pp > pc+1e-8 or gg > gc+1e-8:
        raise ValueError('Support exceeds measured coverage')
    if policy == 'gap_weighted':
        score = gap_weight*gg+(1-gap_weight)*pp
        upper = min(1., score+gap_weight*(1-gc)+(1-gap_weight)*(1-pc))
        if score >= threshold-1e-9:
            verdict, reason = 1, 'gap_weighted_support'
        elif upper < threshold-1e-9:
            verdict, reason = 2, 'insufficient_weighted_support'
        else:
            verdict, reason = 0, 'unavailable_weighted_support'
        return dict(verdict=verdict, reason=reason,
                    p=pp if pc > 0 else float('nan'), g=gg if gc > 0 else float('nan'),
                    score=score, score_upper=upper, p_coverage=pc, g_coverage=gc)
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
    return f"P={fmt(b['p'])} G={fmt(b['g'])} S={fmt(b['score'])}" + (' EDGE' if b.get('region')=='edge' else ' MID' if b.get('region')=='middle' else '') + (' JOIN:G' if b.get('reentry_join') else '') + (' G_RULE' if b.get('decision_basis')=='qualified_gap' else '') + (' UNASSESSED' if endpoint_excluded(b) else '')


EXTREMITY_UNASSESSED = 'extremity_10pct_unknown_unassessed'


def extremity_interval(s0, s1, fraction=.1):
    return fraction>0 and 0 <= s0 < s1 <= 1 and (s1 <= fraction+1e-10 or s0 >= 1-fraction-1e-10)


def exclude_extremity_unknowns(bins, ready=False, policy="extremity_10_80_10"):
    """Only completed evidence; UNKNOWN at original-feature ends stays grey.

    Require supported interior evidence so a wholly unobserved/uncut feature
    cannot acquire exempt ends. Measured negatives and all middle UNKNOWNs
    remain candidates. No geometry, P/G, score, or verdict is changed.
    """
    f=edge_fraction(policy)
    if not ready or not any(b['verdict']==1 and b['s0']>=f-1e-10 and
                            b['s1']<=1-f+1e-10 for b in bins):
        return bins
    result=[dict(b) for b in bins]
    for b in result:
        if b['verdict']==0 and extremity_interval(b['s0'],b['s1'],f):
            b['edge_fraction']=f
            b['reason']=EXTREMITY_UNASSESSED if policy=='extremity_10_80_10' else 'extremity_unknown_unassessed'
    return result


ENDPOINT_EXCLUDED = 'endpoint_unassessed_excluded' 
ENDPOINT_PROCESS_UNASSESSED = 'endpoint_gap_confirmed_process_unassessed'
FLANGE_EDGE_UNASSESSED = 'flange_endpoint_unlocated_unassessed'


def endpoint_excluded(b):
    if b.get('reason') in (EXTREMITY_UNASSESSED,'extremity_unknown_unassessed'):
        return b.get('verdict')==0 and extremity_interval(b['s0'],b['s1'],b.get('edge_fraction',.1))
    if b.get('reason') == FLANGE_EDGE_UNASSESSED:
        return b.get('verdict') in (0, 2) and not b.get('trace_located', True)
    return b.get('verdict') == 0 and b.get('reason') in (
        ENDPOINT_EXCLUDED, ENDPOINT_PROCESS_UNASSESSED)


def gap_confirmed_process_missing(b):
    """Complete gap evidence with no measured process, not measured bad process."""
    p, pc = b.get('p', float('nan')), b.get('p_coverage', float('nan'))
    g, gc = b.get('g', float('nan')), b.get('g_coverage', float('nan'))
    return (b.get('verdict') == 0 and math.isfinite(pc) and 0 <= pc <= 1e-9 and
            (math.isnan(p) or p == 0.) and
            all(math.isfinite(x) and 1-1e-9 <= x <= 1 for x in (g, gc)))


def exclude_unknown_endpoints(bins, length_m, max_m=.004, ready=True,
                              process_gap_max_m=.006):
    """Workflow exclusion, NOT positive evidence or an estimate of the steel edge.

    The original unlocated-end rule retains its own bound. A separate bound
    allows a terminal run with complete gap evidence and no process coverage,
    including located bins. Both require an adjacent located KERF anchor.
    Interior unknowns, measured negatives, incomplete acquisition, and an
    entirely unobserved feature remain recut candidates.
    P/G, classification, locations and the UNKNOWN enum are preserved.
    """
    if not ready or not bins or not math.isfinite(length_m) or length_m <= 0:
        return bins
    result = [dict(b) for b in bins]
    policies = (
        (max_m, lambda b: b['verdict'] == 0 and not b['trace_located'], ENDPOINT_EXCLUDED),
        (process_gap_max_m, gap_confirmed_process_missing, ENDPOINT_PROCESS_UNASSESSED))
    for limit, eligible, reason in policies:
        if not math.isfinite(limit) or limit <= 0: continue
        for indices in (range(len(result)), reversed(range(len(result)))):
            pending = []
            for i in indices:
                b = result[i]
                if eligible(b):
                    pending.append(i)
                    continue
                if pending and b['verdict'] == 1 and b['trace_located']:
                    extent = sum(result[j]['s1']-result[j]['s0'] for j in pending)*length_m
                    if extent <= limit+1e-10:
                        for j in pending: result[j]['reason'] = reason
                break
    return result


def exclude_unlocated_flange_edges(bins, feature, length_m, max_m=.010, ready=True):
    """Bounded edge uncertainty, not evidence of a gap or material boundary.

    Only the unlocated prefix/suffix before a located KERF anchor qualifies.
    Measured green intervals may occur inside that prefix. A located negative
    stops the exclusion. Keep every P/G value and raw verdict, including red;
    only the recut disposition changes. At most 20% of either end is eligible.
    """
    if (not ready or feature not in ('top_flange', 'bottom_flange') or not bins or
            not math.isfinite(length_m) or length_m <= 0 or
            not math.isfinite(max_m) or max_m <= 0):
        return bins
    result = [dict(b) for b in bins]
    band = min(max_m / length_m, .2)
    for reverse in (False, True):
        pending = []
        indices = range(len(result)-1, -1, -1) if reverse else range(len(result))
        for i in indices:
            b = result[i]
            if b['verdict'] == 1:
                if b['trace_located']:
                    for j in pending: result[j]['reason'] = FLANGE_EDGE_UNASSESSED
                    break
                continue
            distance = 1-b['s0'] if reverse else b['s1']
            if (b['verdict'] in (0, 2) and not b['trace_located'] and
                    distance <= band + 1e-10):
                pending.append(i)
            else:
                break
    return result


def color(verdict):
    return (40, 220, 60) if verdict == 1 else (240, 45, 45) if verdict == 2 else (150, 150, 150)
