import math
import unittest
from unittest.mock import patch

from teleop import Velocity, TTL


class StickTests(unittest.TestCase):
    def setUp(self):
        self.v = Velocity()
        clock = patch('teleop.time.monotonic',return_value=100.)
        self.now = clock.start()
        self.addCleanup(clock.stop)
        self.data = dict(axes=[1,1,1,0,0,-1],arm='left',speed='normal',stamp=100.)

    def test_expire_and_rearm(self):
        self.v.submit(self,self.data)
        self.now.return_value += TTL+.01
        self.assertIsNone(self.v.read(.04))
        with self.assertRaises(ValueError):
            self.v.submit(self,dict(self.data,stamp=self.now.return_value))
        self.v.stop(self)
        self.now.return_value += .01
        self.v.submit(self,dict(self.data,stamp=self.now.return_value))
        self.assertTrue(self.v.read(.04))

    def test_latest_only_and_bounded(self):
        self.v.submit(self,self.data)
        self.v.submit(self,dict(self.data,arm='right'))
        c=self.v.read(.04)
        self.assertEqual(c['arm'],'right')
        self.assertAlmostEqual(math.hypot(*c['delta'][:3]),.105*.04)
        self.assertAlmostEqual(c['delta'][5],math.radians(-35)*.04)
        self.v.stop()
        self.assertIsNone(self.v.read(.04))
        with self.assertRaises(ValueError):
            self.v.submit(self,self.data)

    def test_exclusive_and_validation(self):
        self.v.submit(self,self.data)
        other=object()
        with self.assertRaises(ValueError):
            self.v.submit(other,self.data)
        self.v.stop(other)
        self.assertTrue(self.v.read(.04))
        for x in (2,float('nan'),True):
            with self.assertRaises(ValueError):
                self.v.submit(self,dict(self.data,axes=[x]*6))


class BridgeTests(unittest.TestCase):
    def test_jitter_does_not_cut_off_continuous_input(self):
        from stick_bridge import Challenges, MAX_LIFE
        b=Challenges()
        v=Velocity()
        data=dict(axes=[.5,0,0,0,0,0],arm='left',speed='normal')
        with patch('teleop.time.monotonic') as clock:
            for i in range(30):
                b.issue(100+i*.04)
                if i<6:continue
                clock.return_value=100+i*.04+.01
                t=100+(i-6)*.04
                v.submit(self,b.accept(dict(data,stamp=t),clock.return_value))
                self.assertIsNotNone(v.read(.04))
                self.assertLessEqual(v.deadline,t+MAX_LIFE+1e-8)
                self.assertLessEqual(v.deadline,clock.return_value+TTL)
            clock.return_value+=TTL+.001
            self.assertIsNone(v.read(.04))

    def test_stop_blocks_inflight_and_replayed_packets(self):
        from stick_bridge import Challenges
        b=Challenges()
        b.issue(1.)
        b.stop(1.12)
        self.assertIsNone(b.accept(dict(stamp=1.),1.14))
        b.issue(1.16)
        self.assertIsNotNone(b.accept(dict(stamp=1.16),1.28))
        self.assertIsNone(b.accept(dict(stamp=1.16),1.29))
        for stamp in [1.16,1.55,float('nan')]:
            with self.assertRaises(ValueError):
                b.accept(dict(stamp=stamp),1.53)
