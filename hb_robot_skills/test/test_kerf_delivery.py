"""Delivery protocol regression tests without ROS or robot communication."""
import ast,collections,threading,time,unittest
from pathlib import Path
from types import SimpleNamespace as O

source=Path(__file__).resolve().parents[1]/'scripts/kerf_identification_engine.py'
tree=ast.parse(source.read_text())
node=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='KerfIdentificationEngine')
methods=[x for x in node.body if isinstance(x,ast.FunctionDef) and x.name in
         ('enqueue','observation_key','republish_results','consume','is_current_visual','reject_observation')]
ns={'time':time,'ns':lambda t:t.sec*10**9+t.nanosec,'KerfIdentification':lambda:O(frames=0,bins=[])}
module=ast.Module(body=[ast.ClassDef(name='Protocol',bases=[],keywords=[],body=methods,decorator_list=[])],type_ignores=[])
exec(compile(ast.fix_missing_locations(module),str(source),'exec'),ns)

def observation(t=1):
    return O(inspection_id=42,cut_id='cut',feature_name='web',source_plan_id='plan',source_execution_version=4,
             geometry_version=2,pose_version=3,local_context=O(context_id='local'),
             header=O(stamp=O(sec=t,nanosec=0)))

class DeliveryTests(unittest.TestCase):
    def make(self):
        p=ns['Protocol']();p.cv=threading.Condition();p.queue=collections.deque();p.pending_observations=set();p.dropped=0
        p.last_results=collections.OrderedDict();p.groups={};p.sent=[];p.result_pub=O(publish=p.sent.append)
        return p

    def test_pending_retransmissions_do_not_consume_integration_slots(self):
        p=self.make()
        for _ in range(10):p.enqueue(observation())
        self.assertEqual(len(p.queue),1);self.assertEqual(p.dropped,0)
        p.enqueue(observation(2));self.assertEqual(len(p.queue),2)

    def test_already_processed_exposure_replies_without_reanalysis(self):
        p=self.make();ob=observation()
        key=(42,'cut','web','plan',4,2,3,'local');p.groups[key]={'stamps':{10**9}}
        reply=O(frames=1);p.last_results[key]=reply
        # Observation intentionally has no RGB/depth: a retransmission must
        # never enter image analysis or increase the count of usable frames.
        p.consume(ob,time.monotonic());self.assertEqual(p.sent,[reply]);self.assertEqual(reply.frames,1)
        p.republish_results();self.assertEqual(p.sent,[reply,reply])

    def test_latest_invalidation_is_republished_instead_of_previous_success(self):
        p=self.make();p.last_results['key']=O(laser_complete=True)
        p.last_results['key']=O(laser_complete=False)
        p.republish_results();self.assertFalse(p.sent[-1].laser_complete)

    def test_delayed_old_feature_results_cannot_replace_current_visuals(self):
        p=self.make();old={'ob':observation(1)};new={'ob':observation(2)}
        new['ob'].inspection_id=43;p.groups={'old':old,'new':new}
        self.assertTrue(p.is_current_visual(new));self.assertFalse(p.is_current_visual(old))
        old['ob'].header.stamp.sec=999
        self.assertFalse(p.is_current_visual(old))

    def test_bad_frame_returns_scoped_rejection_instead_of_retrying_forever(self):
        p=self.make();ob=observation()
        p.reject_observation(ob,ValueError('Aligned RGB/depth/calibration dimensions disagree'))
        result=p.sent[-1]
        self.assertEqual(result.identification,'FRAME_REJECTED');self.assertEqual(result.frames,0)
        self.assertEqual(result.header,ob.header);self.assertEqual(result.source_plan_id,'plan')
        p.republish_results();self.assertEqual(p.sent[-1],result)

if __name__=='__main__':unittest.main()
