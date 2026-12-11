"""DDS integration of cone tail -> measured road merge -> existing lane contract."""
import json,os,signal,subprocess,tempfile,time,unittest
from pathlib import Path
try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image,LaserScan
    from std_msgs.msg import String,Float32
    from std_srvs.srv import SetBool
    from orda_interfaces.msg import OrdaDriveCommand
except ImportError:rclpy=None
from hanyang_autonomy.cone_detection import ConeObservation,ConeCandidate,ConeGate,ConeConfig,encode_observation
from hanyang_autonomy.protocol import DrivingResult,encode_result
from hanyang_autonomy.road_detection import RoadObservation,road_payload

@unittest.skipIf(rclpy is None,'Requires ROS build')
class ExitRosTests(unittest.TestCase):
    def test_asphalt_handoff_waits_for_external_driver_then_selects_it(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID','0'),'42')
        rclpy.init();n=Node('exit_integration_probe');statuses=[];commands=[]
        n.create_subscription(String,'/autonomy/main/status',lambda m:statuses.append(json.loads(m.data)),100)
        n.create_subscription(OrdaDriveCommand,'/orda/vehicle/command',commands.append,100)
        publishers={}
        for key,kind,topic in [('image',Image,'/orda/camera/front/image_raw'),('scan',LaserScan,'/orda/scan'),
            ('speed',Float32,'/orda/vehicle/speed'),('cone',String,'/autonomy/cone/observations'),
            ('road',String,'/autonomy/cone/road_entry_observations'),('lane',String,'/autonomy/lane/result')]:
            publishers[key]=n.create_publisher(kind,topic,1)
        client=n.create_client(SetBool,'/autonomy/main/enable_cone_test')
        with tempfile.TemporaryDirectory() as folder:
            params=Path(folder)/'params.yaml'
            params.write_text('hanyang_autonomy:\n  ros__parameters:\n    cone_input_mode: observations\n    cone_test_mode: true\n    cone_exit_min_distance_m: 0.1\n')
            log=(Path(folder)/'ros.log').open('w+')
            child=subprocess.Popen(['ros2','launch','hanyang_autonomy','participant.launch.py',f'params_file:={params}',
                                    'enable_cone_observer:=false','enable_road_observer:=false',
                                    'enable_lane:=false','enable_object_detection:=false','enable_perception_judge:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            origin=time.monotonic();seen=set()
            def pump(seconds,full=True,aligned=False,moving=False,lane_valid=False):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    self.assertIsNone(child.poll())
                    stamp=10**10+round((time.monotonic()-origin)*10**9)
                    image,scan=Image(),LaserScan()
                    for m in (image,scan):m.header.stamp.sec=stamp//10**9;m.header.stamp.nanosec=stamp%10**9
                    scan.angle_min=-1.57079632679;scan.angle_increment=.0261799388
                    scan.range_min=.15;scan.range_max=35.;scan.ranges=[float('inf')]*121
                    pair=((1.1,3.),(1.3,-3.))
                    points=((.3,3.),(.5,-3.))+pair if full else pair
                    candidates=tuple(ConeCandidate(i,x,y,5,.5,.9) for i,(x,y) in enumerate(points))
                    gates=(ConeGate(0,1,.4,0.,6.),ConeGate(2,3,1.2,0.,6.)) if full else (ConeGate(0,1,1.2,0.,6.),)
                    cone=ConeObservation(stamp,True,'test',candidates,gates,full,.8 if full else 0.)
                    road=RoadObservation(stamp,True,.9,(2.6,-1.5) if aligned else (8.,0.),(.5,.8660254037844386) if aligned else (0.,1.),1. if aligned else 0.,False)
                    messages={'image':image,'scan':scan,'speed':Float32(data=.6 if moving else 0.),
                        'cone':String(data=encode_observation(cone,ConeConfig())),
                        'road':String(data=road_payload(road)),
                        'lane':String(data=encode_result(DrivingResult(stamp,lane_valid,0.,.9 if lane_valid else 0.)))}
                    for key,m in messages.items():publishers[key].publish(m)
                    until=time.monotonic()+.05
                    while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.005)
                    if statuses:seen.add(statuses[-1]['cone_phase'])
            try:
                deadline=time.monotonic()+12
                while not client.service_is_ready() or not statuses:
                    self.assertLess(time.monotonic(),deadline);pump(.1)
                pump(.5)
                future=client.call_async(SetBool.Request(data=True))
                rclpy.spin_until_future_complete(n,future,timeout_sec=2)
                self.assertTrue(future.result().success,future.result().message)
                pump(.5,moving=True)
                pump(.8,full=False,moving=True)
                self.assertIn('MERGE',seen)
                self.assertFalse(statuses[-1]['cone_completed'])
                pump(6.8,full=False,aligned=True,moving=True)
                self.assertTrue(statuses[-1]['cone_completed'])
                self.assertEqual(statuses[-1]['cone_phase'],'HANDOFF')
                self.assertEqual(commands[-1].target_speed_mps,0.)
                self.assertEqual(statuses[-1]['reason'],'lane_invalid')
                pump(.6,full=False,aligned=True,lane_valid=True)
                self.assertEqual(statuses[-1]['mode'],'LANE')
                self.assertGreater(commands[-1].target_speed_mps,0.)
                self.assertEqual(n.count_publishers('/orda/vehicle/command'),1)
                pump(.4,full=False,aligned=True,lane_valid=False)
                self.assertEqual(commands[-1].target_speed_mps,0.)
                self.assertEqual(statuses[-1]['reason'],'lane_invalid')
                future=client.call_async(SetBool.Request(data=False))
                rclpy.spin_until_future_complete(n,future,timeout_sec=2)
                pump(.4,full=True)
                future=client.call_async(SetBool.Request(data=True))
                rclpy.spin_until_future_complete(n,future,timeout_sec=2)
                self.assertTrue(future.result().success,future.result().message)
                pump(.4,full=True)
                self.assertFalse(statuses[-1]['cone_completed'])
                self.assertEqual(statuses[-1]['route_mode'],'CONE')
                self.assertEqual(statuses[-1]['cone_phase'],'TRACK')
            finally:
                if child.poll() is None:
                    os.killpg(child.pid,signal.SIGINT)
                    try:child.wait(timeout=5)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
                log.close();n.destroy_node();rclpy.shutdown()
