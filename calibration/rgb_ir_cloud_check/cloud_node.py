#!/usr/bin/env python3
"""Snapshot original/corrected clouds in robot base; NEVER publishes TF or commands."""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import threading
import time
import cv2
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState, PointCloud2, PointField
from std_msgs.msg import String
import tf2_ros
from capture_node import CaptureNode
from capture_core import save_batch, stamp_ns
from comparison_core import SettlingWindow, rigid_matrix
from cloud_core import load_models, analyze_frame, compare_baseline
from evaluate_offline import angle_deg


def tf_matrix(msg):
    t,q=msg.transform.translation,msg.transform.rotation
    return rigid_matrix([t.x,t.y,t.z],[q.x,q.y,q.z,q.w])


def cloud_message(points, rgb, frame, stamp):
    data=np.empty(len(points),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('rgb','<u4')])
    for i,k in enumerate(('x','y','z')): data[k]=points[:,i]
    data['rgb']=(rgb[0]<<16)|(rgb[1]<<8)|rgb[2]
    m=PointCloud2();m.header.frame_id=frame;m.header.stamp=stamp
    m.height=1;m.width=len(points);m.is_bigendian=False;m.is_dense=True
    m.fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32 if i<3 else PointField.UINT32,count=1)
              for i,n in enumerate(('x','y','z','rgb'))]
    m.point_step=16;m.row_step=m.width*16;m.data=data.tobytes()
    return m


class CloudNode(CaptureNode):
    def __init__(self, output, candidate, base_frame):
        self.models=load_models(candidate)
        self.base_frame=base_frame
        self.joint_lock=threading.Lock()
        self.window=SettlingWindow(2.,.002,.005,1.)
        self.joint_names=['ur10e_'+n+'_joint' for n in ('shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3')]
        self.baseline=None
        super().__init__(output,node_name='rgb_ir_cloud_check')
        self.tf_buffer=tf2_ros.Buffer(cache_time=Duration(seconds=120))
        self.tf_listener=tf2_ros.TransformListener(self.tf_buffer,self)
        self.joint_sub=self.create_subscription(JointState,'/joint_states',self.on_joints,
            QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pubs={name:self.create_publisher(PointCloud2,'~/'+name,retained)
            for name in ('original','corrected','board_rgb','baseline/original','baseline/corrected','baseline/board_rgb')}
        self.metrics_pub=self.create_publisher(String,'~/metrics',retained)
        candidate_bytes=Path(candidate).read_bytes()
        (self.folder/'candidate_DIAGNOSTIC_ONLY.json').write_bytes(candidate_bytes)
        self.candidate_sha=hashlib.sha256(candidate_bytes).hexdigest()
        config=dict(board_fixed_between_poses=True,base_frame=base_frame,
            calibration_modified=False,robot_commands=False,registration='none',
            candidate='extrinsics_only',candidate_sha256=self.candidate_sha,
            cloud_limit_points=20000,cloud_depth_range_m=[.25,2.],
            settling_s=2.,joint_span_rad=.002,joint_velocity_rad_s=.005,joint_feedback_limit_s=1.,
            tf_wait_s=5.,tf_latest_fallback=False,
            created_utc=datetime.now(timezone.utc).isoformat())
        (self.folder/'session.json').write_text(json.dumps(config,indent=2))
        self.publish_state('IDLE','Fix board in place. Move robot manually; capture after settling. Image subscriptions off.')

    def publish_state(self,state,message,**extra):
        if state=='IDLE': message='Fix board in place. Move robot manually; capture after settling. Image subscriptions off.'
        if state=='COMPLETE': message='Snapshot saved; robot may move. Keep board fixed for ALL poses.'
        extra['board_must_remain_fixed']=True
        super().publish_state(state,message,**extra)

    def on_joints(self,msg):
        try:
            idx=[msg.name.index(n) for n in self.joint_names]
            q=np.array([msg.position[i] for i in idx])
            v=np.array([msg.velocity[i] for i in idx]) if len(msg.velocity)==len(msg.name) else None
            stamp=stamp_ns(msg.header.stamp)/1e9
            age=self.get_clock().now().nanoseconds/1e9-stamp
            with self.joint_lock:
                if not -.01<=age<=1.:
                    self.window.samples.clear();self.window.quiet_since=None;self.window.epoch+=1
                else: self.window.add(stamp,q,v)
        except (ValueError,IndexError): pass

    def settled(self):
        with self.joint_lock:
            ready,reason=self.window.ready(self.get_clock().now().nanoseconds/1e9)
            return ready,reason,self.window.epoch

    def health(self,request,response):
        ready,reason,epoch=self.settled()
        response.success=True
        response.message=json.dumps(dict(self.status,stationary=ready,settling_reason=reason,
            base_frame=self.base_frame,baseline_saved=self.baseline is not None,joint_epoch=epoch))
        return response

    def capture(self,request,response):
        if self.state in ('ACQUIRING','PROCESSING'):
            response.success=False;response.message='Capture already active; wait for COMPLETE'
            return response
        ready,reason,epoch=self.settled()
        if not ready:
            response.success=False;response.message='Capture not started: '+reason
            return response
        self.capture_epoch=epoch
        return super().capture(request,response)

    def process(self,pairs,folder):
        try:
            ready,reason,epoch=self.settled()
            if not ready or epoch!=self.capture_epoch:
                raise ValueError('Stationary capture invalid: '+reason+' or feedback/motion epoch changed')
            # Lookup exact image times while main executor continues receiving TF.
            transforms=[]
            for rgb,ir,depth,ri,di in pairs:
                stamp=Time.from_msg(depth.header.stamp)
                if rgb.header.frame_id!='rgb_camera_link': raise ValueError('Unexpected RGB optical frame')
                transforms.append(tf_matrix(self.tf_buffer.lookup_transform(
                    self.base_frame,rgb.header.frame_id,stamp,timeout=Duration(seconds=5.))))
            translation_span=max(float(np.linalg.norm(T[:3,3]-transforms[0][:3,3])) for T in transforms)
            rotation_span=max(angle_deg(T[:3,:3] @ transforms[0][:3,:3].T) for T in transforms)
            if translation_span>.0005 or rotation_span>.05:
                raise ValueError(f'Camera moved across exposures: {translation_span*1000:.3f} mm, {rotation_span:.4f} deg')
            report,preview=save_batch(folder,pairs,self.cancel)
            frames=[];clouds=[]
            for i,T in enumerate(transforms,1):
                p=folder/f'frame_{i:02d}.json'
                meta=json.loads(p.read_text())
                meta.update(uses_robot_tf=True,board_placement='Fixed board throughout this multi-robot-pose session',
                    tf_stamp_ns=stamp_ns(pairs[i-1][2].header.stamp),base_frame=self.base_frame,
                    base_from_rgb=T.tolist(),calibration_modified=False)
                p.write_text(json.dumps(meta,indent=2))
            if report['quality']['usable'] and not self.cancel.is_set():
                for i,T in enumerate(transforms,1):
                    frame,cloud=analyze_frame(folder/f'frame_{i:02d}.json',T,self.models)
                    frame['base_frame']=self.base_frame
                    frames.append(frame);clouds.append(cloud)
                    (folder/f'frame_{i:02d}_comparison.json').write_text(json.dumps(frame,indent=2,allow_nan=False))
                # Save all per-exposure points, but publish only the middle frame;
                # there is no accumulation, cloud alignment or fusion.
                for i,cloud in enumerate(clouds,1):
                    np.savez_compressed(folder/f'frame_{i:02d}_clouds_base.npz',**cloud)
                middle=frames[1]
                new_baseline=self.baseline is None
                base=middle if new_baseline else self.baseline
                comparison=compare_baseline(middle,base)
                medians={name:float(np.median([f['metrics'][name]['depth_minus_rgb_plane_median_mm'] for f in frames]))
                         for name in ('original','corrected')}
                details=dict(capture_index=self.index,base_frame=self.base_frame,candidate_sha256=self.candidate_sha,
                    selected_exposure=2,exposure_stamp_ns=middle['native_depth_stamp_ns'],
                    original_vs_rgb_plane_mm=medians['original'],corrected_vs_rgb_plane_mm=medians['corrected'],
                    tf_translation_span_mm=translation_span*1000,tf_rotation_span_deg=rotation_span,
                    comparison_to_baseline=comparison,baseline_capture=1 if new_baseline else base['capture_index'],
                    production_modified=False,no_fusion=True)
                if self.cancel.is_set(): raise ValueError('Capture canceled before publication')
                middle['capture_index']=self.index
                if new_baseline:
                    self.baseline=middle
                    details['baseline_capture']=self.index
                    (self.folder/'baseline.json').write_text(json.dumps(middle,indent=2,allow_nan=False))
                colors={'original':(255,70,60),'corrected':(0,230,255),'board_rgb':(70,255,60)}
                pub_start=time.monotonic()
                for name,cloud in clouds[1].items():
                    msg=cloud_message(cloud,colors[name],self.base_frame,pairs[1][2].header.stamp)
                    self.cloud_pubs[name].publish(msg)
                    if new_baseline: self.cloud_pubs['baseline/'+name].publish(msg)
                details['cloud_publish_elapsed_ms']=(time.monotonic()-pub_start)*1000
                self.metrics_pub.publish(String(data=json.dumps(details,allow_nan=False)))
                self.get_logger().info('[RGB IR CLOUD] '+json.dumps(details,allow_nan=False))
                (folder/'comparison.json').write_text(json.dumps(details,indent=2,allow_nan=False))
                report['comparison']=details
            report['board_must_remain_fixed']=True
            (folder/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False))
            self.results.put((report,preview,None))
        except Exception as error:
            folder.mkdir(exist_ok=True)
            (folder/'failure.json').write_text(json.dumps(dict(error=str(error),usable=False)))
            self.results.put((None,b'',str(error)))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--candidate',required=True)
    parser.add_argument('--base-frame',default='ur10e_base')
    parser.add_argument('--output',default=str(Path.home()/'ros2_pac_ws/calibration_data/rgb_ir_cloud_check'))
    args,ros_args=parser.parse_known_args()
    cv2.setNumThreads(1);rclpy.init(args=ros_args)
    node=CloudNode(args.output,args.candidate,args.base_frame)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
