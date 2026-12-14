from kerf_operational_support import exclude_extremity_unknowns, is_extremity_policy, edge_fraction, resolve_region_policy, with_reentry_join, is_gap_led_policy
from kerf_retrospective_evidence import measured_reentry_join
#!/usr/bin/env python3
"""Passive bounded RGB-D/process kerf identification; no services/actions to hardware."""
import os
for _key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_key] = '1'
import collections
import dataclasses
import threading
import time
import math
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from kerf_operational_support import process_coverage, laser_coverage, decide, label, color, refine_partial_support, merged, exclude_unknown_endpoints, exclude_unlocated_flange_edges, endpoint_excluded, validate_policy, validate_laser_consensus
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage, CameraInfo
from hb_robot_interfaces.msg import (KerfObservation, KerfProcessHistory,
                                     KerfIdentification, KerfIdentificationBin, KerfLaserProfile)
from kerf_surface_support import (Config, analyse_observation, image_array, transform_matrix,
                                  fuse_support, project, process_support)


def xyz(p): return [p.x, p.y, p.z]
def matrix(p):
    t = p.position if hasattr(p, 'position') else p.translation
    q = p.orientation if hasattr(p, 'orientation') else p.rotation
    return transform_matrix(xyz(t), [q.x, q.y, q.z, q.w])
def ns(t): return int(t.sec)*1000000000+int(t.nanosec)
def number(value): return float('nan') if value is None else float(value)


class KerfIdentificationEngine:
    """Transport-free inference. Called synchronously by InspectCut's worker.

    Publishers are output sinks; none of them supply input or acknowledge work.
    The offline ROS adapter may use the bounded queue helpers separately.
    """
    def __init__(self, parameters, outputs, logger):
        self.logger = logger
        for name, output in outputs.items(): setattr(self, name, output)
        cv2.setNumThreads(1)
        values = {f.name: parameters.get('surface.'+f.name, getattr(Config(), f.name))
                  for f in dataclasses.fields(Config)}
        self.cfg = Config(**values)
        self.logger.info('[KERF LOCATOR] strategy=%s depth_native_pixels=1 temporal_tolerance_mm=%.2f; '
                         'RGB contrast is %s; P/G scores are independent of trace location' %
                         (self.cfg.trace_strategy,self.cfg.depth_temporal_tolerance_mm,
                          'diagnostic only' if self.cfg.trace_strategy=='depth' else 'the legacy location gate'))
        self.acceptance = float(parameters.get('acceptance_threshold', .8))
        self.support_policy = str(parameters.get('support_policy', 'gap_led_inboard'))
        self.flange_lead_in_m = float(parameters.get('flange_lead_in_m', .008))
        resolve_region_policy('extremity_inboard','top_flange',1.,self.flange_lead_in_m)
        self.flange_retry_extra_inboard_m=float(parameters.get('flange_retry_extra_inboard_m', .001))
        if not math.isfinite(self.flange_retry_extra_inboard_m) or not 0<=self.flange_retry_extra_inboard_m<=.02:
            raise ValueError('flange_retry_extra_inboard_m must be in [0,.02]')
        self.gap_weight = float(parameters.get('gap_weight', .5))
        validate_policy(self.support_policy, self.gap_weight, self.acceptance)
        self.laser_accumulate = bool(parameters.get('laser.accumulate_scans', True))
        self.laser_min_assessed = int(parameters.get('laser.min_assessed_readings', 5))
        if not 1 <= self.laser_min_assessed <= 100: raise ValueError('Invalid laser.min_assessed_readings')
        self.laser_min_gap_readings = parameters.get('laser.min_gap_readings', 3)
        self.laser_min_gap_fraction = float(parameters.get('laser.min_gap_fraction', .6))
        validate_laser_consensus(self.laser_min_gap_readings, self.laser_min_gap_fraction)
        self.score_formula = ('E:0.8G+0.2P M:%.1fG+%.1fP' % (self.gap_weight,1-self.gap_weight)
                              if is_extremity_policy(self.support_policy) or self.support_policy=='extremity_inboard' else
                              'S=%.2fG+%.2fP' % (self.gap_weight,1-self.gap_weight)
                              if self.support_policy=='gap_weighted' else 'S=min(P,G)')
        if self.support_policy=='gap_led_inboard' or is_gap_led_policy(self.support_policy):
            self.score_formula='verdict=qualified G | S=weighted diagnostic'
            self.logger.info('[KERF GAP POLICY] qualified_G_one=KERF assessed_G_zero=NO_SUPPORT '
                'missing_G=measurement_pending missing_P_cannot_veto_gap=1 '
                'weighted_S=diagnostic known_recut_intervals_returned_independently=1 '
                'unassessed_flange_ends=configured_inboard_distance interior_unknown=measurement_pending')
        if self.support_policy in ('extremity_inboard','gap_led_inboard'):
            self.logger.info('[KERF REGION CONFIG] edge_length_source=flange_lead_in_m inboard_mm=%.3f original_feature_length=per_observation webs=middle_only overlapping_ends=middle_only' % (1000*self.flange_lead_in_m))
        if is_extremity_policy(self.support_policy):
            self.logger.info('[KERF REGION POLICY] original_feature_s: edge=[0,0.1]U[0.9,1] '
                             'middle=[0.1,0.9] edge_gap_weight=0.8 middle_gap_weight=%.3f '
                             'unknown_edge=unassessed_after_complete_acquisition_and_interior_support '
                             'middle_unknown_and_measured_negative=recut recut_interval_not_rescaled=1' % self.gap_weight)
        self.logger.info('[KERF SUPPORT POLICY] policy=%s %s threshold=%.3f '
                         'score_semantics=evidence_lower_bound missing=bounded_not_renormalized '
                         'through_thickness=NOT_ASSESSED' %
                         (self.support_policy,self.score_formula,self.acceptance))
        self.endpoint_unknown_max_m = float(parameters.get('endpoint_unknown_max_m', .004))
        if not math.isfinite(self.endpoint_unknown_max_m) or not 0 <= self.endpoint_unknown_max_m <= .02:
            raise ValueError('endpoint_unknown_max_m must be in [0, .02]; zero disables exclusion')
        self.endpoint_process_unknown_max_m = float(parameters.get('endpoint_process_unknown_max_m', .006))
        self.flange_endpoint_unlocated_max_m = float(parameters.get('flange_endpoint_unlocated_max_m', .010))
        if not math.isfinite(self.flange_endpoint_unlocated_max_m) or not 0 <= self.flange_endpoint_unlocated_max_m <= .02:
            raise ValueError('flange_endpoint_unlocated_max_m must be in [0, .02]')
        if not math.isfinite(self.endpoint_process_unknown_max_m) or not 0 <= self.endpoint_process_unknown_max_m <= .02:
            raise ValueError('endpoint_process_unknown_max_m must be in [0, .02]; zero disables this exclusion')
        if not (self.support_policy=='gap_led_inboard' or is_gap_led_policy(self.support_policy)):
            self.logger.info('[KERF ENDPOINT POLICY] unlocated_unknown_limit_mm=%.1f '
                             'gap_confirmed_missing_process_limit_mm=%.1f; complete_acquisition=required '
                             'adjacent_located_kerf=required interior_unknown=recut measured_negative=recut '
                             'excluded_endpoints=grey_unassessed' %
                             (self.endpoint_unknown_max_m*1000,self.endpoint_process_unknown_max_m*1000))
            self.logger.info('[KERF FLANGE EDGE POLICY] unlocated_limit_mm=%.1f max_fraction_each_end=0.20; '
                             'complete_acquisition=required located_kerf_anchor=required '
                             'unlocated_red_or_unknown=unassessed interior_and_located_negative=recut raw_P_G_verdict=retained' %
                             (self.flange_endpoint_unlocated_max_m*1000))
        self.lasers = collections.OrderedDict()
        self.bin_size = float(parameters.get('bin_size_m', .002))
        self.voltage_enabled = bool(parameters.get('voltage.enabled', False))
        self.voltage_source = str(parameters.get('voltage.source', 'raw_analog'))
        self.voltage_target = float(parameters.get('voltage.target', 4.))
        self.voltage_half_width = float(parameters.get('voltage.half_width', 2.))
        if self.voltage_source not in ('raw_analog', 'arc_voltage') or not math.isfinite(self.voltage_target) or not (
                math.isfinite(self.voltage_half_width) and self.voltage_half_width > 0):
            raise ValueError('Invalid voltage support settings')
        self.voltage_policy = str(parameters.get('voltage.policy', 'above_idle'))
        self.voltage_noise_floor = float(parameters.get('voltage.noise_floor_v', .2))
        self.voltage_max = float(parameters.get('voltage.max_v', 10.))
        if self.voltage_policy not in ('band','above_idle') or not (
                math.isfinite(self.voltage_noise_floor) and math.isfinite(self.voltage_max) and
                0. <= self.voltage_noise_floor < self.voltage_max):
            raise ValueError('Invalid voltage activity policy or bounds')
        if self.voltage_policy=='above_idle' and self.voltage_source!='raw_analog':
            raise ValueError('above_idle policy requires raw_analog voltage')
        self.voltage_kwargs = dict(voltage_policy=self.voltage_policy,
            noise_floor=self.voltage_noise_floor,max_voltage=self.voltage_max,
            retrospective=bool(parameters.get('process.retrospective_mapping', True)),
            max_pose_bracket_s=float(parameters.get('process.max_pose_bracket_s', .5)),
            max_delivery_lag_s=float(parameters.get('process.max_delivery_lag_s', 2.)),
            voltage_median_window_s=float(parameters.get('voltage.median_window_s', .3)))
        bounds = ((self.voltage_noise_floor,self.voltage_max) if self.voltage_policy=='above_idle'
                  else (self.voltage_target-self.voltage_half_width,self.voltage_target+self.voltage_half_width))
        self.voltage_bounds = bounds
        self.logger.info('[KERF PROCESS ACCOUNTING] version=3 spatial_evidence=torch_output_on_only '
                         'torch_off_motion=excluded delayed_positions=retrospective_bracketed_mapping raw_voltage=retained '
                         'new_attempt=supersedes_prior_negative_inside_interval '
                         'prior_positive=retained freshness_limits=unchanged')
        self.logger.info('[KERF PROCESS POLICY] voltage_policy=%s source=%s '
                         'floor_v=%.3f ceiling_v=%.3f requires=output_on+transfer+cutting_state '
                         'P=measured_spatial_coverage voltage_support=%s '
                         'not_cut_quality=1' % (self.voltage_policy,self.voltage_source,*bounds,
                         'activity_fraction' if self.voltage_policy=='above_idle' else 'legacy_target_similarity'))
        if not .0005 <= self.bin_size <= .01: raise ValueError('Invalid bin_size_m')
        self.cv = threading.Condition(); self.queue = collections.deque(); self.stopping = False
        self.pending_observations = set()
        self.last_results = collections.OrderedDict()
        self.histories = collections.OrderedDict(); self.revision = 0; self.dropped = 0
        self.groups = collections.OrderedDict()
        self.accepted_cache = collections.OrderedDict()

    def get_logger(self): return self.logger

    def refresh(self):
        for group in list(self.groups.values()): self.publish_result(group)

    def enqueue(self, message):
        key = self.observation_key(message)
        with self.cv:
            if key in self.pending_observations: return
            if len(self.queue) >= 4:
                old, _ = self.queue.popleft()
                self.pending_observations.discard(self.observation_key(old)); self.dropped += 1
            self.pending_observations.add(key)
            self.queue.append((message, time.monotonic())); self.cv.notify()

    @staticmethod
    def observation_key(ob):
        return (ob.inspection_id, ob.feature_name, ns(ob.header.stamp))

    def republish_results(self):
        # Serialize small result sends with cache replacement so a heartbeat
        # cannot send an older result after a newly published invalidation.
        with self.cv:
            for result in self.last_results.values(): self.result_pub.publish(result)

    def is_current_visual(self, group):
        # Late process/laser updates may recompute older groups for their own
        # result joins, but must not replace the currently displayed feature.
        newest=max(self.groups.values(),key=lambda g:(g['ob'].inspection_id,ns(g['ob'].header.stamp)))
        return group is newest

    def reject_observation(self, ob, error):
        key=(ob.inspection_id,ob.cut_id,ob.feature_name,ob.source_plan_id,
             ob.source_execution_version,ob.geometry_version,ob.pose_version,ob.local_context.context_id)
        with self.cv:
            cached=self.last_results.get(key)
            # Drawing/logging can fail after a valid result was already sent.
            # Do not turn a diagnostic failure into rejection of processed data.
            if cached is not None and ns(cached.header.stamp)==ns(ob.header.stamp): return
            msg=KerfIdentification();msg.header=ob.header;msg.inspection_id=ob.inspection_id
            msg.cut_id=ob.cut_id;msg.feature_id=ob.feature_name;msg.source_plan_id=ob.source_plan_id
            msg.source_execution_version=ob.source_execution_version;msg.geometry_version=ob.geometry_version
            msg.pose_version=ob.pose_version;msg.local_context_id=ob.local_context.context_id
            msg.identification='FRAME_REJECTED';msg.process_status=str(error)[:500]
            self.last_results[key]=msg
            while len(self.last_results)>4:self.last_results.popitem(last=False)
            self.result_pub.publish(msg)

    def history(self, message):
        if len(message.samples) > 2400: return
        key = (message.cut_id, message.plan_id, message.feature_id, message.execution_version,
               ns(message.header.stamp))
        with self.cv:
            old = self.histories.get(key)
            if old and ns(old.header.stamp) >= ns(message.header.stamp): return
            self.histories[key] = message; self.histories.move_to_end(key)
            while len(self.histories) > 64: self.histories.popitem(last=False)
            self.revision += 1; self.cv.notify()

    def laser(self, message):
        with self.cv:
            self.lasers[(message.inspection_id, message.feature_id)] = message
            while len(self.lasers) > 64: self.lasers.popitem(last=False)
            self.revision += 1; self.cv.notify()

    def run(self):
        seen_revision = 0
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.stopping or self.queue or seen_revision != self.revision, timeout=.5)
                if self.stopping: return
                item = self.queue.popleft() if self.queue else None
                revision = self.revision
            try:
                if item: self.consume(*item)
                if revision != seen_revision:
                    for group in list(self.groups.values()): self.publish_result(group)
                seen_revision = revision
            except Exception as error:
                self.get_logger().warning('[KERF IDENTIFICATION] frame excluded: '+str(error))
                if item:self.reject_observation(item[0],error)
            finally:
                if item:
                    with self.cv: self.pending_observations.discard(self.observation_key(item[0]))

    def consume(self, ob, received):
        began = time.monotonic()
        if not ob.inspection_id: raise ValueError('Observation has no inspection identity; rebuild InspectCut')
        if not ob.cut_id or not ob.feature_name: raise ValueError('Missing observation scope')
        key = (ob.inspection_id, ob.cut_id, ob.feature_name, ob.source_plan_id,
               ob.source_execution_version, ob.geometry_version, ob.pose_version, ob.local_context.context_id)
        group = self.groups.get(key)
        if group and ns(ob.header.stamp) in group['stamps']:
            with self.cv:
                result = self.last_results.get(key)
                if result is not None: self.result_pub.publish(result)
            return
        rgb, depth = image_array(ob.rgb), image_array(ob.depth)
        info = ob.camera_info
        if rgb.shape[:2] != depth.shape or depth.shape != (info.height, info.width):
            raise ValueError('Aligned RGB/depth/calibration dimensions disagree')
        if ob.camera_pose.header.frame_id != ob.header.frame_id or ob.camera_pose.child_frame_id != info.header.frame_id:
            raise ValueError('Observation/calibration TF frames disagree')
        k = np.asarray(info.k).reshape(3, 3); d = np.zeros(8)
        if len(info.d) and (len(info.d) not in (5, 8) or info.distortion_model not in ('plumb_bob', 'rational_polynomial')):
            raise ValueError('Unsupported raw RGB distortion model')
        if len(info.d): d[:len(info.d)] = info.d
        if not np.isfinite(k).all() or not np.isfinite(d).all() or k[0, 0] <= 0 or k[1, 1] <= 0:
            raise ValueError('Invalid camera intrinsics')
        world_from_cut, world_from_camera = matrix(ob.cut_pose), matrix(ob.camera_pose.transform)
        camera_from_cut = np.linalg.inv(world_from_camera)@world_from_cut
        frame = analyse_observation(rgb, depth, k, d, camera_from_cut, xyz(ob.feature_start),
                                    xyz(ob.feature_end), xyz(ob.feature_inward), self.cfg, self.bin_size)
        if group is None:
            group = dict(frames=collections.deque(maxlen=32), stamps=set(), ob=ob, first_stamp=ns(ob.header.stamp))
            self.groups[key] = group
            while len(self.groups) > 4: self.groups.popitem(last=False)
        group['ob'] = ob; group['stamps'].add(ns(ob.header.stamp))
        # Only small per-bin aggregates are retained across frames.
        if len(group['stamps']) > 64: group['stamps'] = set(sorted(group['stamps'])[-64:])
        small_depth = {k: v for k, v in frame['depth'].items() if k != 'residual_mm'}
        compact=dict(rgb=frame['rgb'], depth=small_depth, trace=frame['trace'])
        if 'depth_trace' in frame: compact['depth_trace']=frame['trace']
        group['frames'].append(compact)
        group['image'] = rgb; group['frame'] = frame
        result = self.publish_result(group)
        try:
            if self.is_current_visual(group) and self.strip_pub.get_subscription_count():
                strip = np.uint8(np.clip(np.nan_to_num(frame['strip'])*255, 0, 255))
                self.publish_image(self.strip_pub, strip, ob.rgb.header)
            if self.is_current_visual(group) and self.depth_pub.get_subscription_count():
                self.publish_image(self.depth_pub,self.depth_overlay(frame),ob.rgb.header)
        except Exception as error:
            self.get_logger().warning('[KERF STRIP DIAGNOSTIC] '+str(error))
        self.get_logger().info('[KERF IDENTIFICATION FRAME] feature=%s frames=%d result=%s located_fraction=%.3f '
            'longest=%.3f plane=%s noise_mm=%.3f raw_depth_pixels=%d stride=%d process=%s '
            'processing_ms=%.1f queue_ms=%.1f dropped=%d' %
            (ob.feature_name, len(group['frames']), result['identification'], result['trace_fraction'],
             result['longest_trace_fraction'], frame['depth']['plane_reason'], frame['depth']['noise_mm'],
             frame['raw_depth_pixels'], frame['depth_stride'], result['process_status'],
             (time.monotonic()-began)*1000, (began-received)*1000, self.dropped))

    def publish_result(self, group):
        ob = group['ob']; n = len(group['frames'][0]['rgb']['s'])
        feature_length=float(np.linalg.norm(np.asarray(xyz(ob.feature_end))-np.asarray(xyz(ob.feature_start))))
        policy=resolve_region_policy(self.support_policy,ob.feature_name,feature_length,self.flange_lead_in_m)
        if group.get('region_policy')!=policy:
            group['region_policy']=policy
            f=edge_fraction(policy)
            self.logger.info('[KERF REGION BOUNDS] feature=%s policy=%s original_length_mm=%.3f inboard_mm=%.3f edge=[0,%.9f]U[%.9f,1] middle=[%.9f,%.9f] edge_length_mm=%.3f recut_interval_not_rescaled=1' %
                (ob.feature_name,policy,1000*feature_length,1000*self.flange_lead_in_m,f,1-f,f,1-f,1000*f*feature_length))
        key = (ob.cut_id, ob.source_plan_id, ob.feature_name, ob.source_execution_version)
        with self.cv:
            candidates = [h for k, h in self.histories.items()
                          if k[:4] == key and ns(h.header.stamp) < group['first_stamp']]
            history = max(candidates, key=lambda h: ns(h.header.stamp), default=None)
        p, status = process_support(history, ob, n, self.voltage_enabled, self.voltage_source,
                                    self.voltage_target, self.voltage_half_width, group['first_stamp'], **self.voltage_kwargs)
        result = fuse_support(list(group['frames']), self.cfg, p); result['process_status'] = status
        with self.cv:
            histories = list(self.histories.values())
            laser = self.lasers.get((ob.inspection_id, ob.feature_name))
            laser_profiles = list(self.lasers.values())
        mapping_counts={}
        processes, process_complete = process_coverage(histories, ob, n, self.voltage_target, self.voltage_half_width, diagnostics=mapping_counts, **self.voltage_kwargs)
        mapping_key=tuple(sorted(mapping_counts.items()))
        if group.get('mapping_reported')!=mapping_key:
            group['mapping_reported']=mapping_key
            self.logger.info('[KERF RETROSPECTIVE PROCESS] feature=%s counts=%s voltage_median_ms=%.1f pose_bracket_ms=%.1f delivery_bound_ms=%.1f; raw_voltage=retained planned_motion_fallback=none live_watchdogs=unchanged' %
                (ob.feature_name, mapping_counts, self.voltage_kwargs['voltage_median_window_s']*1000,
                 self.voltage_kwargs['max_pose_bracket_s']*1000,self.voltage_kwargs['max_delivery_lag_s']*1000))
        laser_cells = []
        gaps, laser_complete = laser_coverage(laser, ob, n,
            self.laser_min_gap_readings, self.laser_min_gap_fraction, laser_cells,
            profiles=laser_profiles,histories=histories,accumulate=self.laser_accumulate,min_assessed=self.laser_min_assessed)
        laser_summary = tuple((c['positive'],c['no_edge'],c['reason']) for c in laser_cells)
        if laser_complete and group.get('laser_reported') != laser_summary:
            group['laser_reported'] = laser_summary
            sparse=[c for c in laser_cells if not c['assessed']]
            self.logger.info('[KERF LASER ACCUMULATION] feature=%s enabled=%d min_assessed=%d max_scans_per_cell=%d sparse_cells=%d sparse=%s; duplicate_inspections=replace changed_material_cells=reset' %
                (ob.feature_name,self.laser_accumulate,self.laser_min_assessed,
                 max((c['scans'] for c in laser_cells),default=0),len(sparse),
                 str([(round(c['s0'],6),round(c['s1'],6),c['positive'],c['no_edge'],c['scans']) for c in sparse[:12]])))
            reasons = collections.Counter(c['reason'] for c in laser_cells)
            rejected = merged((c['s0'],c['s1']) for c in laser_cells if c['positive'] and not c['gap'])
            self.logger.info('[KERF LASER CONSENSUS] feature=%s cells=%d supported=%d no_support=%d unknown=%d '
                'min_positive=%d min_fraction=%.3f denominator=positive_plus_no_edge invalid_replies=excluded '
                'predicates=%s rejected_positive_s={%s}; raw_widths_and_counts=laser_profile accumulated_counts=diagnostic_log' %
                (ob.feature_name,len(laser_cells),sum(c['gap'] for c in laser_cells),
                 sum(c['assessed'] and not c['gap'] for c in laser_cells),
                 sum(not c['assessed'] for c in laser_cells),self.laser_min_gap_readings,
                 self.laser_min_gap_fraction,dict(reasons),
                 ','.join('[%.6f,%.6f]'%v for v in rejected) or 'none'))
        if not self.voltage_enabled or self.voltage_source != 'raw_analog':
            processes = [dict(p=0., p_coverage=0.) for _ in range(n)]
            process_complete = False
        join=None;join_provenance={'reason':'awaiting_complete_evidence'}
        if is_gap_led_policy(policy):
            join_provenance={'reason':'qualified_gap_policy_does_not_require_motion_join'}
        if (not is_gap_led_policy(policy) and laser_complete and process_complete and len(group['frames'])>=self.cfg.min_usable_frames and
                (is_extremity_policy(policy) or policy=='gap_weighted')):
            join=measured_reentry_join(histories,ob,self.flange_lead_in_m,self.flange_retry_extra_inboard_m,
                target=self.voltage_target,half_width=self.voltage_half_width,provenance=join_provenance,**self.voltage_kwargs)
        policy=with_reentry_join(policy,join)
        join_report=(join,laser_complete,process_complete,tuple(sorted(join_provenance.items())))
        if group.get('reentry_reported')!=join_report:
            group['reentry_reported']=join_report
            self.logger.info('[KERF REENTRY JOIN] feature=%s measured_join=%s configured_entry_mm=%.3f extra_mm=%.3f '
                'source_plan=%s source_execution=%d current_plan=%s current_execution=%d retained=%d reason=%s '
                'source_motion_finished=%d whole_cut_completion_required=0 qualification=measured_local_sequence '
                'rule=G_one_with_missing_P raw_P_preserved=1 outside_join_policy=unchanged through_thickness=NOT_ASSESSED' %
                (ob.feature_name,('[s0=%.9f,s1=%.9f] width_mm=%.3f'%(join[0],join[1],1000*feature_length*(join[1]-join[0]))) if join else 'none',
                 1000*self.flange_lead_in_m,1000*self.flange_retry_extra_inboard_m,
                 join_provenance.get('source_plan_id','none'),join_provenance.get('source_execution_version',0),
                 ob.source_plan_id,ob.source_execution_version,int(join_provenance.get('retained',False)),
                 join_provenance['reason'],int(join_provenance.get('source_motion_finished',False))))
        prior_key=(ob.cut_id,ob.feature_name,ob.geometry_version,ob.pose_version)
        if laser is not None and not laser.registration_valid:
            self.accepted_cache.pop(prior_key, None)
        prior=self.accepted_cache.get(prior_key, ())
        attempted=[(x.s0,x.s1) for x in ob.attempted_intervals if x.segment_id==ob.feature_name]
        result['bins']=refine_partial_support(result['bins'],processes,gaps,self.acceptance,prior,attempted,
                                              policy,self.gap_weight)
        joined=[(b['s0'],b['s1']) for b in result['bins'] if b.get('reentry_join')]
        if joined and group.get('reentry_accepted')!=joined:
            group['reentry_accepted']=joined
            self.logger.info('[KERF REENTRY JOIN ACCEPTED] feature=%s intervals=%s evidence=qualified_laser_gap '
                'P=retained_not_filled S=G only_at_measured_join=1' % (ob.feature_name,joined))
        for b in result['bins']:
            b['trace_located'] = b['label'] in ('RGB_TRACE_ONLY', 'TRACE_WITH_DEPTH_SUPPORT','DEPTH_TRACE','DEPTH_EDGE_CANDIDATE')
        if laser_complete and len(group['frames'])>=self.cfg.min_usable_frames:
            cache_keys=('s0','s1','verdict','reason','p','g','score','p_coverage','g_coverage',
                        '_process_good','_process_known','_gap_good','_gap_known')
            self.accepted_cache[prior_key]=[{k:b[k] for k in cache_keys if k in b} for b in result['bins']]
            while len(self.accepted_cache)>16:self.accepted_cache.popitem(last=False)
        if is_extremity_policy(policy):
            result['bins']=exclude_extremity_unknowns(result['bins'],
                ready=laser_complete and (process_complete or is_gap_led_policy(policy)) and len(group['frames'])>=self.cfg.min_usable_frames,policy=policy)
        else:
            result['bins']=exclude_unknown_endpoints(result['bins'],
                float(np.linalg.norm(np.asarray(xyz(ob.feature_end))-np.asarray(xyz(ob.feature_start)))),
                self.endpoint_unknown_max_m, ready=laser_complete and process_complete and
                len(group['frames'])>=self.cfg.min_usable_frames,
                process_gap_max_m=self.endpoint_process_unknown_max_m)
            result['bins']=exclude_unlocated_flange_edges(result['bins'],ob.feature_name,
                float(np.linalg.norm(np.asarray(xyz(ob.feature_end))-np.asarray(xyz(ob.feature_start)))),
                self.flange_endpoint_unlocated_max_m,ready=laser_complete and process_complete and
                len(group['frames'])>=self.cfg.min_usable_frames)
        excluded = any(endpoint_excluded(b) for b in result['bins'])
        result['identification'] = (('KERF_ENDPOINTS_UNASSESSED' if excluded else 'KERF')
            if all(b['verdict']==1 or endpoint_excluded(b) for b in result['bins']) else
            'NO_SUPPORT' if any(b['verdict']==2 and not endpoint_excluded(b) for b in result['bins']) else 'UNKNOWN')
        msg = KerfIdentification(); msg.header = ob.header; msg.inspection_id = ob.inspection_id
        msg.cut_id = ob.cut_id; msg.feature_id = ob.feature_name; msg.source_plan_id = ob.source_plan_id
        msg.local_context_id = ob.local_context.context_id; msg.source_execution_version = ob.source_execution_version
        msg.geometry_version = ob.geometry_version; msg.pose_version = ob.pose_version
        msg.acceptance_threshold = self.acceptance; msg.laser_complete = laser_complete; msg.process_complete = process_complete
        msg.support_policy = policy; msg.gap_weight = self.gap_weight
        msg.feature_length_m = float(np.linalg.norm(np.asarray(xyz(ob.feature_end))-np.asarray(xyz(ob.feature_start))))
        msg.frames = len(group['frames']); msg.dropped_frames = self.dropped
        msg.identification = result['identification']; msg.process_status = status
        msg.trace_fraction = float(result['trace_fraction']); msg.longest_trace_fraction = float(result['longest_trace_fraction'])
        msg.through_thickness = 'NOT_ASSESSED'; msg.voltage_source = self.voltage_source
        msg.voltage_scoring_enabled = self.voltage_enabled
        labels = {'INSUFFICIENT_DATA': 0, 'NO_TRACE_SUPPORT': 1, 'RGB_TRACE_ONLY': 2, 'TRACE_WITH_DEPTH_SUPPORT': 3,
                  'DEPTH_TRACE':4,'DEPTH_EDGE_CANDIDATE':5}
        for b in result['bins']:
            item = KerfIdentificationBin(); item.s0 = b['s0']; item.s1 = b['s1']; item.classification = labels[b['label']]
            item.trace_offset_m = b['median_axial_mm']/1000; item.rgb_contrast = b['median_rgb_contrast']
            item.rgb_support_fraction = b['rgb_frame_support']; item.rgb_depth_support_fraction = b['joint_frame_support']
            item.local_depth_response_m = number(b['median_depth_mm'])/1000; item.depth_gradient = number(b['depth_gradient'])
            item.usable_rgb_frames = b['rgb_usable_frames']; item.usable_depth_frames = b['depth_usable_frames']
            item.missing_depth_fraction = number(b['median_missing_depth_fraction'])
            item.process_samples = b['process_samples']; item.arc_samples = b['arc_samples']; item.arc_fraction = number(b['arc_fraction'])
            item.voltage_samples = b['voltage_samples']; item.voltage_support = number(b['voltage_support'])
            item.support_score = number(b['score'])
            item.verdict = b['verdict']; item.process_support = b['p']; item.gap_support = b['g']
            item.combined_support = b['score']; item.process_coverage = b['p_coverage']; item.gap_coverage = b['g_coverage']
            item.reason = b['reason']; item.trace_located = b['trace_located']; msg.bins.append(item)
        group_key = (ob.inspection_id, ob.cut_id, ob.feature_name, ob.source_plan_id,
                     ob.source_execution_version, ob.geometry_version, ob.pose_version, ob.local_context.context_id)
        with self.cv:
            self.last_results[group_key] = msg
            while len(self.last_results)>4: self.last_results.popitem(last=False)
            self.result_pub.publish(msg)
        try:
            current_visual=self.is_current_visual(group)
            if current_visual: self.publish_markers(group, result)
            if current_visual and 'image' in group and (self.overlay_pub.get_subscription_count() or self.main_overlay_pub.get_subscription_count()):
                overlay = self.overlay(group['image'], group['frame'], ob, result)
                self.publish_image(self.overlay_pub, overlay, ob.rgb.header)
                self.publish_image(self.main_overlay_pub, overlay, ob.rgb.header)
                self.info_pub.publish(ob.camera_info)
        except Exception as error:
            self.get_logger().warning('[KERF VISUALIZATION] '+str(error))
        summary = (msg.identification, msg.laser_complete, msg.process_complete, msg.frames,
                   tuple((b.verdict, round(b.process_coverage, 3), round(b.gap_coverage, 3)) for b in msg.bins))
        if group.get('reported') != summary:
            group['reported'] = summary
            labels = collections.Counter(b['label'] for b in result['bins'])
            self.get_logger().info('[KERF TRACE GATES] feature=%s processed_frames=%d min_frames=%d located=%d/%d '
                'locator=%s rgb_contrast_min=%.3f rgb_gate_applied=%d frame_fraction_min=%.3f labels=%s voltage_policy=%s voltage_bounds_v=[%.3f,%.3f] '
                'decision_scope=per_bin policy=%s base_gap_weight=%.3f location_fallback=projected_not_observed' %
                (ob.feature_name,msg.frames,self.cfg.min_usable_frames,sum(b['trace_located'] for b in result['bins']),len(result['bins']),
                 self.cfg.trace_strategy,self.cfg.rgb_min_contrast,int(self.cfg.trace_strategy=='rgb'),self.cfg.min_frame_support_fraction,dict(labels),
                 self.voltage_policy,*self.voltage_bounds,
                 policy,self.gap_weight))
            supported=merged((b['s0'],b['s1']) for b in result['bins'] if b['verdict']==1)
            residual=merged((b['s0'],b['s1']) for b in result['bins'] if
                (b['verdict']==2 if is_gap_led_policy(policy) else b['verdict']!=1) and not endpoint_excluded(b))
            pending=merged((b['s0'],b['s1']) for b in result['bins'] if b['verdict']==0 and not endpoint_excluded(b))
            unassessed=merged((b['s0'],b['s1']) for b in result['bins'] if endpoint_excluded(b))
            def intervals(values): return ','.join('[%.6f,%.6f]'%v for v in values) or 'none'
            self.get_logger().info('[KERF SPATIAL SUPPORT] feature=%s acquisition_bins=%d verdict_intervals=%d '
                'supported_s={%s} recut_s={%s} measurement_s={%s} unassessed_endpoints_s={%s} threshold=%.3f decision=%s process=measured_axis_union gap=laser_cells; '
                'partial_supported_intervals_retained=1 through_thickness=NOT_ASSESSED' %
                (ob.feature_name,n,len(result['bins']),intervals(supported),intervals(residual),intervals(pending),intervals(unassessed),self.acceptance,
                 'qualified_gap_S_diagnostic' if is_gap_led_policy(policy) else 'weighted_score'))
            unknown = [b for b in result['bins'] if b['verdict']==0]
            if unknown:
                def unknown_spans(predicate):
                    return intervals(merged((b['s0'],b['s1']) for b in unknown if predicate(b)))
                self.get_logger().info('[KERF UNKNOWN GATES] feature=%s missing_process_s={%s} '
                    'missing_gap_s={%s} partial_process_s={%s} partial_gap_s={%s} '
                    'gap_confirmed_process_unassessed_s={%s} endpoint_process_limit_mm=%.1f; '
                    'missing_coverage_is_not_measured_failure excluded_endpoints_remain_grey' %
                    (ob.feature_name,unknown_spans(lambda b:b['p_coverage']==0),
                     unknown_spans(lambda b:b['g_coverage']==0),
                     unknown_spans(lambda b:0<b['p_coverage']<1),
                     unknown_spans(lambda b:0<b['g_coverage']<1),
                     unknown_spans(lambda b:b['reason']=='endpoint_gap_confirmed_process_unassessed'),
                     self.endpoint_process_unknown_max_m*1000))
            for b in result['bins']:
                self.get_logger().debug('[KERF SUPPORT] feature=%s s=[%.4f,%.4f] %s verdict=%s '
                    'P_coverage=%.3f G_coverage=%.3f trace=%s offset_mm=%.2f reason=%s' %
                    (ob.feature_name,b['s0'],b['s1'],label(b),('UNKNOWN','KERF','NO_SUPPORT')[b['verdict']],
                     b['p_coverage'],b['g_coverage'],b['trace_located'],b['median_axial_mm'],b['reason']))
        return result

    def publish_markers(self, group, result):
        ob = group['ob']; world = matrix(ob.cut_pose)
        start, end = np.asarray(xyz(ob.feature_start)), np.asarray(xyz(ob.feature_end))
        out = MarkerArray(); clear = Marker(); clear.action = Marker.DELETEALL; out.markers.append(clear)
        for i, b in enumerate(result['bins']):
            local = start+np.array([b['s0'], b['s1']])[:,None]*(end-start)
            if b['trace_located']: local[:,2] += b['median_axial_mm']/1000
            points = local@world[:3,:3].T+world[:3,3]
            rgb = color(0 if endpoint_excluded(b) else b['verdict'])
            m = Marker(); m.header = ob.header; m.ns=ob.feature_name+('/located_support' if b['trace_located'] else '/projected_support'); m.id=i; m.type=Marker.LINE_STRIP
            m.action=Marker.ADD; m.pose.orientation.w=1.; m.scale.x=.0015
            m.color.r,m.color.g,m.color.b=[x/255 for x in rgb]; m.color.a=1.
            m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in points]; out.markers.append(m)
            text=Marker(); text.header=ob.header; text.ns=ob.feature_name+'/kerf_support_labels'; text.id=i
            text.type=Marker.TEXT_VIEW_FACING; text.action=Marker.ADD; text.pose.orientation.w=1.
            mid=points.mean(axis=0); mid[2]+=.012+(i%5)*.014
            text.pose.position=Point(x=float(mid[0]),y=float(mid[1]),z=float(mid[2])); text.scale.z=.0025
            source={'DEPTH_TRACE':'depth','DEPTH_EDGE_CANDIDATE':'depth edges; interior missing'}.get(b['label'],'image')
            text.color=m.color; text.text=label(b).replace(' ', '\n')+('\n'+source if b['trace_located'] else ('\nendpoint unassessed' if endpoint_excluded(b) else '\nprojected'))
            out.markers.append(text)
        self.marker_pub.publish(out)

    def overlay(self, rgb, frame, ob, result):
        image = rgb.copy(); start, end = frame['start'], frame['end']
        def pixels(s, z, transform=None):
            points = start+np.asarray(s)[:, None]*(end-start); points[:, 2] += np.asarray(z)/1000
            transform = frame['camera_from_cut'] if transform is None else transform
            camera = points@transform[:3, :3].T+transform[:3, 3]
            return project(camera, frame['k'], frame['d'])
        def line(uv, color, thickness=1):
            for a, b in zip(uv[:-1], uv[1:]):
                if not np.isfinite(np.r_[a, b]).all() or max(abs(np.r_[a, b])) > 100000: continue
                ok, aa, bb = cv2.clipLine((0, 0, image.shape[1], image.shape[0]), tuple(np.rint(a).astype(int)), tuple(np.rint(b).astype(int)))
                if ok: cv2.line(image, aa, bb, color, thickness, cv2.LINE_AA)
        ss = np.linspace(0, 1, 31)
        if ob.local_context.context_id:
            nominal = np.linalg.inv(matrix(ob.local_context.correction))@matrix(ob.cut_pose)
            transform = np.linalg.inv(matrix(ob.camera_pose.transform))@nominal
            uv = pixels(ss, np.zeros(len(ss)), transform)
            for i in range(0, len(uv)-1, 2): line(uv[i:i+2], (255, 176, 32))
        line(pixels(ss, np.zeros(len(ss))), (0, 255, 255))
        for interval in ob.attempted_intervals:
            if interval.segment_id == ob.feature_name:
                line(pixels(np.linspace(interval.s0, interval.s1, 20), np.zeros(20)), (255, 255, 255), 1)
        b = result['bins']; centres = np.array([(x['s0']+x['s1'])/2 for x in b])
        uv = pixels(centres, np.array([x['median_axial_mm'] if x['trace_located'] else 0. for x in b]))
        for i, p in enumerate(uv):
            if not np.isfinite(p).all() or not (0 <= p[0] < image.shape[1] and 0 <= p[1] < image.shape[0]): continue
            supported = b[i]['trace_located']
            rgb_color = color(0 if endpoint_excluded(b[i]) else b[i]['verdict'])
            cv2.circle(image, tuple(np.rint(p).astype(int)), 3, rgb_color, -1 if b[i]['trace_located'] else 1, cv2.LINE_AA)
            if i and supported and b[i-1]['trace_located']:
                line(uv[i-1:i+1], rgb_color, 2)
        # Keep labels legible even when 2 mm bins project to only a few pixels.
        # Every bin's P/G/S is in RViz and the result message; this image shows a
        # compact representative readout, prioritizing unsupported bins.
        font=.36 if image.shape[1]>=600 else .27
        cv2.rectangle(image, (0, 0), (image.shape[1]-1, 43), (20,20,20), -1)
        cv2.putText(image, 'KERF: green | NO SUPPORT: red | UNKNOWN: grey', (5,14),cv2.FONT_HERSHEY_SIMPLEX,font,(255,255,255),1)
        cv2.putText(image, 'P=process G=gap '+self.score_formula+(' JOIN:G' if any(b.get('reentry_join') for b in result['bins']) else '')+' | not separation', (5,29),cv2.FONT_HERSHEY_SIMPLEX,font,(255,255,255),1)
        note=(' | projected, not observed' if not any(x['trace_located'] for x in b) else '')+' | %s frames=%d/%d'%(self.cfg.trace_strategy,result['frames'],self.cfg.min_usable_frames)
        cv2.putText(image,ob.feature_name+' | '+result['identification']+' | located %d/%d'%(sum(x['trace_located'] for x in b),len(b))+note,(5,41),cv2.FONT_HERSHEY_SIMPLEX,font,(255,255,255),1)
        chosen=[i for i,x in enumerate(b) if x['verdict']==2][:4]
        for i in np.linspace(0,len(b)-1,4).astype(int):
            if i not in chosen and len(chosen)<4:chosen.append(int(i))
        top=max(45,image.shape[0]-14*len(chosen)-4)
        cv2.rectangle(image,(0,top),(image.shape[1]-1,image.shape[0]-1),(20,20,20),-1)
        for row,i in enumerate(sorted(chosen)):
            text='s=%.3f  '%centres[i]+label(b[i])
            cv2.putText(image,text,(5,top+12+14*row),cv2.FONT_HERSHEY_SIMPLEX,font,color(0 if endpoint_excluded(b[i]) else b[i]['verdict']),1,cv2.LINE_AA)
        return image

    @staticmethod
    def depth_overlay(frame):
        # Rectified feature ribbon; intentionally not a full camera image.
        depth=frame['depth_strip_mm'];finite=np.isfinite(depth)
        scaled=np.uint8(np.clip((np.nan_to_num(depth)+10.)/20.*255,0,255))
        image=cv2.applyColorMap(scaled,cv2.COLORMAP_TURBO)[:,:,::-1]
        image[~finite]=255
        image=cv2.resize(image,(608,300),interpolation=cv2.INTER_NEAREST)
        low,high=float(frame['axial_grid'][0]),float(frame['axial_grid'][-1])
        def y(z):return int(round((z-low)/(high-low)*299))
        cv2.line(image,(0,y(0)),(607,y(0)),(0,255,255),1)
        trace=frame.get('trace',frame['rgb'])
        for i,s in enumerate(trace['s']):
            if not trace['observed'][i]:continue
            kind=trace.get('kind',np.ones(len(trace['s']),int))[i]
            cv2.circle(image,(int(round(s*607)),y(trace['axial_mm'][i])),3,(255,165,0) if kind==2 else (0,255,0),-1)
        banner=np.full((42,608,3),20,np.uint8)
        cv2.putText(banner,'Depth from modeled face: clipped -10 to +10 mm; white=no return',(4,14),cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,255),1)
        cv2.putText(banner,'Green=recess candidate | orange=bounded missing corridor | s: 0 -> 1',(4,31),cv2.FONT_HERSHEY_SIMPLEX,.35,(255,255,255),1)
        return np.vstack([banner,image])

    @staticmethod
    def publish_image(publisher, image, header):
        ok, data = cv2.imencode('.jpg', image[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        if ok:
            msg = CompressedImage(); msg.header = header; msg.format = 'rgb8; jpeg compressed bgr8'
            msg.data = data.tobytes(); publisher.publish(msg)

    def close(self):
        with self.cv: self.stopping = True; self.cv.notify_all()
        self.worker.join()

