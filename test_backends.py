import importlib.util
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from backends.base import Profile, ROS2, MUJOCO, ROBODOJO, DEMO
from backends.ros2 import Observer
from server import Console


class BackendTests(unittest.TestCase):
    def test_profile(self):
        self.assertTrue(ROBODOJO.allows('studio'))
        self.assertTrue(MUJOCO.allows("studio"))
        for p in (DEMO,ROS2):
            self.assertFalse(p.allows('studio'))
        with self.assertRaises(ValueError):
            Profile('arm','Robot','device',('jog',))
        with self.assertRaises(TypeError):
            Console('unknown','example')

    def test_no_motion_on_device(self):
        c=Console(ROS2,'telemetry')
        with self.assertRaises(ValueError):
            c.run(None,None,None)
        self.assertFalse(any(c.profile.allows(op) for op in ROBODOJO.operations))

    def test_sensor_updates(self):
        c=Console(ROS2,'hardware')
        ob=Observer(c)
        with patch('backends.ros2.time.monotonic',return_value=10):
            ob.joints(SimpleNamespace(name=['j1','j2'],position=[1.5,float('nan')]))
            self.assertEqual(c.state['jointState'],{'j1':1.5})
            self.assertEqual(c.state['status'],'observing')
        with patch('backends.ros2.time.monotonic',return_value=13):
            ob.check()
            self.assertEqual(c.state['jointState'],{})
            self.assertEqual(c.state['status'],'offline')

    @unittest.skipUnless(importlib.util.find_spec('mujoco'),'optional MuJoCo')
    def test_physics(self):
        from backends.mujoco_x5 import X5
        sim=X5()
        start=sim.telemetry()
        sim.jog(dict(op='jog',kind='joint',axis=0,direction=1,arm='left',preset='normal'))
        self.assertAlmostEqual(sim.telemetry()['left']['joints'][0],3,delta=.1)
        sim.jog(dict(op='velocity',kind='velocity',arm='right',preset='fine',delta=[.001,0,0,0,0,0]))
        self.assertGreater(sim.telemetry()['right']['tcp'][0],start['right']['tcp'][0])
        sim.reset()
        self.assertEqual(sim.telemetry(),start)
