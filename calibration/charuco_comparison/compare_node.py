#!/usr/bin/env python3
"""On-demand stationary ChArUco snapshots; never commands robot motion or TF."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import threading
import time
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState, CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger
from azure_kinect_ros2_driver_codex.msg import RGBDFrame
import tf2_ros
from comparison_core import BoardDetector, SettlingWindow, image_array, rigid_matrix, depth_comparison, mean_transform, compare_pose


def ns(stamp): return int(stamp.sec)*1000000000+int(stamp.nanosec)


def tf_matrix(msg):
    t, q = msg.transform.translation, msg.transform.rotation
    return rigid_matrix([t.x,t.y,t.z], [q.x,q.y,q.z,q.w])


class ComparisonNode(Node):
    def __init__(self, cfg, output):
        super().__init__('charuco_comparison')
        self.cfg, self.output = cfg, output
        self.detector = BoardDetector(cfg)
        self.lock = threading.Lock()
        self.latest = None
        self.rx_count = 0
        self.window = SettlingWindow(cfg['settle_s'], cfg['joint_span_rad'], cfg['joint_velocity_rad_s'], cfg['joint_max_gap_s'])
        self.joint_names = ['ur10e_'+s+'_joint' for s in ('shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3')]
        self.joints = []
        self.busy = False
        self.pending = threading.Event(); self.stop_event = threading.Event(); self.cancel_event = threading.Event()
        self.capture_number = 0; self.request_ns = 0
        self.records = []; self.last_status = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.rgbd_sub = self.create_subscription(RGBDFrame, cfg['rgbd_topic'], self.on_rgbd, qos)
        self.create_subscription(JointState, cfg['joint_topic'], self.on_joints, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.buffer = tf2_ros.Buffer(cache_time=Duration(seconds=20))
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '~/status', latched)
        self.preview_pub = self.create_publisher(CompressedImage, '~/preview/compressed', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, '~/capture', self.capture)
        self.create_service(Trigger, '~/cancel', self.cancel)
        self.create_service(Trigger, '~/health', self.health)
        self.output.mkdir(parents=True, exist_ok=False)
        (output/'config.yaml').write_text(yaml.safe_dump(cfg))
        (output/'environment.json').write_text(json.dumps({'opencv':cv2.__version__, 'opencv_module':cv2.__file__,
            'base_frame':cfg['base_frame'], 'source':'RGBDFrame from one SDK capture',
            'camera_model':'live raw RGB CameraInfo K and D; OpenCV undistortion',
            'registration':'none', 'calibration_modified':False}, indent=2))
        self.worker = threading.Thread(target=self.run, daemon=True); self.worker.start()
        self.publish_status('ready', 'Call /charuco_comparison/capture after positioning; node checks settling', output=str(output), board=cfg['board'])

    def publish_status(self, state, reason, **extra):
        key=(state,reason)
        if key == self.last_status and not extra: return
        self.last_status = key
        data={'state':state, 'reason':reason, 'capture':self.capture_number, 'received_frames':self.rx_count, **extra}
        text=json.dumps(data, allow_nan=False)
        self.status_pub.publish(String(data=text))
        temp=self.output/'status.tmp';temp.write_text(text);temp.replace(self.output/'status.json')
        self.get_logger().info(text)

    def on_rgbd(self, msg):
        with self.lock: self.latest=msg; self.rx_count+=1

    def on_joints(self, msg):
        try:
            indices=[msg.name.index(n) for n in self.joint_names]
            q=np.array([msg.position[i] for i in indices])
            v=np.array([msg.velocity[i] for i in indices]) if len(msg.velocity)==len(msg.name) else None
            stamp=ns(msg.header.stamp)/1e9;now=self.get_clock().now().nanoseconds/1e9
            with self.lock:
                if stamp<=0 or now-stamp>self.cfg['joint_max_gap_s'] or now-stamp<-.01:
                    self.window.samples.clear();self.window.quiet_since=None;self.window.epoch+=1
                    return
                self.window.add(stamp,q,v);self.joints=q.tolist()
        except (ValueError,IndexError): pass

    def capture(self, request, response):
        with self.lock:
            if self.busy:
                response.success=False;response.message='Capture already running; observe /charuco_comparison/status';return response
            self.busy=True;self.capture_number+=1;self.request_ns=self.get_clock().now().nanoseconds
            self.cancel_event.clear();self.pending.set()
        response.success=True;response.message=f'Capture {self.capture_number} queued; wait for complete on /charuco_comparison/status before moving'
        return response

    def cancel(self, request, response):
        self.cancel_event.set();response.success=True;response.message='Cancellation requested; previous captures retained';return response

    def health(self, request, response):
        ready,reason,epoch,quiet_since,msg,joints=self.snapshot()
        data={'stationary':ready, 'settling_reason':reason, 'busy':self.busy,
              'received_frames':self.rx_count, 'matched_publishers':self.count_publishers(self.cfg['rgbd_topic']),
              'base_frame':self.cfg['base_frame'], 'output':str(self.output)}
        if msg is not None:
            age=(self.get_clock().now().nanoseconds-ns(msg.rgb.header.stamp))/1e9
            frame=msg.rgb.header.frame_id
            try:
                detail=self.buffer.can_transform(self.cfg['base_frame'],frame,Time.from_msg(msg.rgb.header.stamp),return_debug_tuple=True) if frame else (False,'Empty optical frame')
                tf_ready=bool(detail[0]);data['tf_detail']=str(detail)
            except Exception as error:
                tf_ready=False;data['tf_error']=str(error)
            latest_tf_ready=bool(self.buffer.can_transform(self.cfg['base_frame'],frame,Time())) if frame else False
            data.update(image_age_s=age, optical_frame=frame, width=msg.rgb.width,
                        height=msg.rgb.height, depth_encoding=msg.depth.encoding, image_time_tf_available=tf_ready,
                        tf_chain_available=latest_tf_ready, capture_tf_wait_s=self.cfg['tf_wait_s'])
            response.success=bool(latest_tf_ready and -.01<=age<=self.cfg['max_image_age_s'])
        else:
            response.success=False
        response.message=json.dumps(data,allow_nan=False)
        return response

    def snapshot(self):
        with self.lock:
            ready,reason=self.window.ready(self.get_clock().now().nanoseconds/1e9)
            return ready,reason,self.window.epoch,self.window.quiet_since,self.latest,list(self.joints)

    def analyze(self, msg):
        cfg=self.cfg;info=msg.camera_info
        frame=msg.rgb.header.frame_id;stamp=msg.rgb.header.stamp
        stamps={'rgb':ns(stamp),'depth':ns(msg.depth.header.stamp),'pair':ns(msg.header.stamp),'info':ns(info.header.stamp)}
        if not frame or info.header.frame_id!=frame or msg.depth.header.frame_id!=frame:
            raise ValueError('RGB, aligned depth and CameraInfo must use the same optical frame')
        if abs(stamps['rgb']-stamps['depth'])/1e9>cfg['max_rgb_depth_skew_s']:
            raise ValueError('RGB/depth exposure timestamps exceed configured skew')
        rgb=image_array(msg.rgb);depth=image_array(msg.depth)
        if depth.ndim!=2 or rgb.shape[:2]!=depth.shape or (info.height,info.width)!=depth.shape:
            raise ValueError('RGB/depth/CameraInfo dimensions differ')
        if info.distortion_model not in ('plumb_bob','rational_polynomial'):
            raise ValueError('Unsupported distortion model: '+info.distortion_model)
        k=np.asarray(info.k,dtype=float).reshape(3,3);d=np.asarray(info.d,dtype=float)
        if not np.isfinite(k).all() or not np.isfinite(d).all() or k[0,0]<=0 or k[1,1]<=0:
            raise ValueError('Invalid live intrinsics')
        tcam,chess,ids,rgb_report=self.detector.detect(rgb,k,d)
        tf_start=time.monotonic()
        lookup=lambda a,b: tf_matrix(self.buffer.lookup_transform(a,b,Time.from_msg(stamp),timeout=Duration(seconds=cfg['tf_wait_s'])))
        base_from_camera=lookup(cfg['base_frame'],frame)
        base_from_tool=lookup(cfg['base_frame'],cfg['tool_frame'])
        tool_from_camera=lookup(cfg['tool_frame'],frame)
        tf_wait_ms=(time.monotonic()-tf_start)*1000
        closure=float(np.linalg.norm(base_from_camera-base_from_tool@tool_from_camera))
        if closure>1e-5: raise ValueError('Image-time TF chain is inconsistent')
        base_from_board=base_from_camera@tcam
        depth_report,arrays=depth_comparison(depth,k,d,tcam,self.detector.width,self.detector.height,cfg)
        depth_report['rgb_normal_base']=(base_from_camera[:3,:3]@depth_report['rgb_normal_camera']).tolist()
        depth_report['depth_normal_base']=(base_from_camera[:3,:3]@depth_report['depth_normal_camera']).tolist()
        depth_report['depth_centroid_base_m']=(base_from_camera[:3,:3]@depth_report['depth_centroid_camera_m']+base_from_camera[:3,3]).tolist()
        preview=rgb.copy();cv2.aruco.drawDetectedCornersCharuco(preview,chess,ids)
        cv2.drawFrameAxes(preview,k,d,cv2.Rodrigues(tcam[:3,:3])[0],tcam[:3,3],.05)
        center=(base_from_board@np.array([self.detector.width/2,self.detector.height/2,0,1]))[:3]
        text=f'RGB {rgb_report["corners"]} corners RMS {rgb_report["reprojection_rms_px"]:.2f}px | depth normal {depth_report["normal_residual"]["median_mm"]:+.2f}mm'
        cv2.putText(preview,text,(8,22),cv2.FONT_HERSHEY_SIMPLEX,.43,(0,255,255),1,cv2.LINE_AA)
        arrays['depth_points_base']=arrays['depth_points_camera']@base_from_camera[:3,:3].T+base_from_camera[:3,3]
        arrays['chess_corners_px']=chess.reshape(-1,2);arrays['chess_ids']=ids.ravel()
        obj=self.detector.object_points[ids.ravel()]
        arrays['rgb_board_corners_base']=obj@base_from_board[:3,:3].T+base_from_board[:3,3]
        report={'stamps_ns':stamps,'optical_frame':frame,'base_frame':cfg['base_frame'],
            'image_age_at_analysis_s':(self.get_clock().now().nanoseconds-stamps['rgb'])/1e9,
            'rgb_depth_skew_ms':(stamps['rgb']-stamps['depth'])/1e6,
            'camera_info':{'width':info.width,'height':info.height,'K':k.tolist(),'D':d.tolist(),'model':info.distortion_model},
            'camera_from_board':tcam.tolist(),'base_from_board':base_from_board.tolist(),
            'base_from_camera':base_from_camera.tolist(),'base_from_tool':base_from_tool.tolist(),
            'tool_from_camera':tool_from_camera.tolist(),'tf_chain_closure':closure,'tf_lookup_elapsed_ms':tf_wait_ms,
            'board_center_base_m':center.tolist(),'rgb':rgb_report,'depth':depth_report}
        report['camera_calibration_sha256']=hashlib.sha256(json.dumps(
            {'info':report['camera_info'],'tool_from_camera':report['tool_from_camera']},
            sort_keys=True).encode()).hexdigest()
        return {'report':report,'arrays':arrays,'rgb':rgb,'depth':depth,'preview':preview,'stamp':stamp}

    def run(self):
        while not self.stop_event.is_set():
            if not self.pending.wait(.2): continue
            self.pending.clear()
            deadline=time.monotonic()+self.cfg['capture_timeout_s'];accepted=[];epoch=None;last_stamp=self.request_ns
            last_failure='waiting for frames';preview=None
            try:
                while time.monotonic()<deadline and not self.stop_event.is_set():
                    if self.cancel_event.is_set(): raise RuntimeError('Operator canceled capture')
                    ready,reason,current_epoch,quiet_since,msg,joints=self.snapshot()
                    if epoch is not None and current_epoch!=epoch:
                        accepted=[];epoch=None
                        self.publish_status('waiting','Motion or joint feedback gap: reacquiring this pose')
                    if not ready:
                        self.publish_status('waiting',reason);time.sleep(.1);continue
                    if msg is None:
                        self.publish_status('waiting','No RGBD frame received');time.sleep(.1);continue
                    stamp=ns(msg.rgb.header.stamp);age=(self.get_clock().now().nanoseconds-stamp)/1e9
                    boundary=max(self.request_ns,int((quiet_since+self.cfg['settle_s'])*1e9))
                    if stamp<=last_stamp or stamp<boundary or age<-.01 or age>self.cfg['max_image_age_s']:
                        self.publish_status('waiting','Waiting for a fresh RGBD exposure after settling');time.sleep(.1);continue
                    last_stamp=stamp
                    try:
                        sample=self.analyze(msg);sample['report']['joint_names']=self.joint_names;sample['report']['joints_rad']=joints
                    except Exception as error:
                        last_failure=str(error)
                        self.publish_status('waiting',last_failure)
                        # Retain one failed-view preview for diagnosis, without a stream.
                        if preview is None:
                            try:
                                preview=image_array(msg.rgb)
                                cv2.imwrite(str(self.output/f'capture_{self.capture_number:03d}_waiting.png'),preview)
                            except Exception: pass
                        time.sleep(.5);continue
                    still_ready,_,after_epoch,_,_,_=self.snapshot()
                    if not still_ready or after_epoch!=current_epoch:
                        accepted=[];epoch=None;continue
                    epoch=current_epoch;accepted.append(sample)
                    self.publish_status('capturing',f'Accepted {len(accepted)}/{self.cfg["frames_per_capture"]} stationary frames')
                    if len(accepted)>=self.cfg['frames_per_capture']:
                        self.save_capture(accepted);break
                    time.sleep(.2)
                else:
                    raise RuntimeError('Capture ended without sufficient frames: '+last_failure)
            except Exception as error:
                self.publish_status('failed',str(error),previous_captures=len(self.records))
            finally:
                with self.lock: self.busy=False

    def save_capture(self, samples):
        destination=self.output/f'pose_{self.capture_number:03d}';destination.mkdir()
        poses=[]
        for i,s in enumerate(samples,1):
            prefix=destination/f'frame_{i:02d}'
            prefix.with_suffix('.json').write_text(json.dumps(s['report'],indent=2,allow_nan=False))
            cv2.imwrite(str(prefix)+'_rgb.png',s['rgb']);cv2.imwrite(str(prefix)+'_overlay.png',s['preview'])
            np.savez_compressed(str(prefix)+'_samples.npz',depth_m=s['depth'],**s['arrays'])
            poses.append(np.asarray(s['report']['base_from_board']))
        average=mean_transform(poses)
        center=np.array([self.detector.width/2,self.detector.height/2,0.,1.])
        centers=np.stack([(p@center)[:3] for p in poses])
        baseline=np.asarray(self.records[0]['base_from_board_mean']) if self.records else average
        report={'capture':self.capture_number,'frames':len(samples),'base_from_board_mean':average.tolist(),
            'board_center_base_m':(average@center)[:3].tolist(),
            'within_pose_center_spread_mm':(np.ptp(centers,axis=0)*1000).tolist(),
            'versus_first_capture':compare_pose(average,baseline,self.detector.width,self.detector.height),
            'depth_normal_median_mm':float(np.median([s['report']['depth']['normal_residual']['median_mm'] for s in samples])),
            'depth_plane_tilt_deg':float(np.median([s['report']['depth']['plane_tilt_vs_rgb_deg'] for s in samples])),
            'reprojection_rms_px':float(np.mean([s['report']['rgb']['reprojection_rms_px'] for s in samples])),
            'directory':str(destination),'note':'Within-pose averaging only; no cloud fusion, ICP or calibration update'}
        signatures=[s['report']['camera_calibration_sha256'] for s in samples]
        report['camera_calibration_sha256']=signatures[0]
        report['calibration_unchanged_within_capture']=len(set(signatures))==1
        report['calibration_matches_first_capture']=not self.records or signatures[0]==self.records[0]['camera_calibration_sha256']
        self.records.append(report)
        (destination/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        (self.output/'comparison.json').write_text(json.dumps(self.records,indent=2,allow_nan=False))
        s=samples[-1];image=CompressedImage();image.header.stamp=s['stamp'];image.header.frame_id=s['report']['optical_frame'];image.format='bgr8; jpeg compressed bgr8'
        image.data=cv2.imencode('.jpg',s['preview'],[cv2.IMWRITE_JPEG_QUALITY,90])[1].tobytes();self.preview_pub.publish(image)
        self.publish_status('complete','Stationary comparison saved; next pose may be moved',summary=report)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',default=str(Path(__file__).with_name('config.yaml')))
    parser.add_argument('--output-root',default=str(Path.home()/'ros2_pac_ws/.codex_charuco_comparison_20261202/captures'))
    args,ros_args=parser.parse_known_args()
    cfg=yaml.safe_load(Path(args.config).read_text())
    cv2.setNumThreads(1)
    output=Path(args.output_root).expanduser()/datetime.now(timezone.utc).strftime('session_%Y%m%d_%H%M%S_%f')
    rclpy.init(args=ros_args);node=ComparisonNode(cfg,output)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.stop_event.set();node.cancel_event.set();node.worker.join(timeout=2)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__': main()
