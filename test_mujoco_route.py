"""Web adapter integration with the bundled X5 scene. No display required."""
import importlib.util
import unittest

from backends.base import MUJOCO
from server import Console


class SnapshotTests(unittest.TestCase):
    def test_reset_drops_late_render(self):
        c=Console(MUJOCO,'egg')
        old=c.frame_epoch
        c.publish({})
        c.publish({'old':None},epoch=old,depth={'old':None},frameTick=9)
        self.assertFalse(c.frames)
        self.assertNotIn('frameTick',c.state)


@unittest.skipUnless(importlib.util.find_spec('mujoco'),'optional MuJoCo')
class X5RouteTests(unittest.TestCase):
    def setUp(self):
        from backends.mujoco_x5 import X5
        from backends.mujoco_route import Routes
        self.scene=X5()
        self.route=Routes(self.scene)

    def send(self,cmd,side='left',text='',rate=1):
        self.route.command(dict(cmd=cmd,arm=side,text=text,rate=rate),{},None)

    def finish(self):
        for _ in range(500):
            if not self.route.busy:
                return
            self.route.step(None,None,.04)
        self.fail('Route failed to terminate')

    def test_dual_update_and_500hz(self):
        for arm in ['left','right']:
            self.send('ready',arm)
        self.finish()
        self.send('run',text='-170 -250 145 1 stop\n-190 -270 125 1 stop')
        self.send('run','right','160 -250 145 1 stop\n140 -270 125 1 stop')
        before=self.scene.bench.elapsed
        self.route.step(None,None,.04)
        self.assertEqual(self.scene.bench.elapsed-before,20)
        self.assertTrue(self.route.info()['plans']['left']['path'])
        self.send('patch',text='2 -190 -270 135 1 stop')
        self.finish()
        for side,goal in [('left',135),('right',125)]:
            self.assertAlmostEqual(self.scene.telemetry()[side]['tcp'][2],goal,delta=.1)
        self.scene.reset()
        self.assertEqual(self.scene.bench.elapsed,0)
        self.assertFalse(self.scene.bench.observer.estimate.any())

    def test_egg_holder(self):
        # Known-geometry regression based on the upstream check_lid sequence.
        self.send('ready')
        self.finish()
        for y in [-238,-332]:
            for x in [-308,-232]:
                pts=[(x,y,115,'stop'),(x,y,28,'close'),(x,y,115,'stop'),
                     (x+230,y,115,'stop'),(x+230,y,32,'open'),(x+230,y,115,'stop')]
                self.send('run',text='\n'.join(f'{u} {v} {z} .65 {a}' for u,v,z,a in pts))
                self.finish()
        self.assertEqual(self.scene.bench.t.score,90)
        self.send('home')
        self.finish()
        self.send('ready','right')
        self.finish()
        arc=[(-142,139),(-162,149),(-182,154),(-202,154),(-222,149),
             (-242,139),(-262,119),(-282,99),(-287,54)]
        rows=['140 -270 169 .55 stop','84 -122 169 .55 stop','84 -122 129 .55 close']
        rows.extend(f'84 {y} {z} .55 stop' for y,z in arc[:-1])
        rows.append('84 -287 54 .55 open')
        self.send('run','right','\n'.join(rows))
        self.finish()
        self.send('home','right')
        self.finish()
        for _ in range(10):
            self.scene.advance()
        self.assertEqual(self.scene.bench.t.score,100)

    def test_insert_tubes(self):
        from backends.mujoco_x5 import X5, tube_routes
        from backends.mujoco_route import Routes
        self.scene=X5('insert_tubes')
        self.route=Routes(self.scene)
        t=self.scene.bench.t
        for side in ('left','right'):
            arm=self.scene.telemetry()[side]
            self.assertLess(max(map(abs,arm['joints'])),.01)
            self.assertAlmostEqual(arm['tcp'][2],156.5,delta=1)
            self.send('ready',side)
            self.finish()
        for i,paths in enumerate(tube_routes()):
            self.assertLess(abs(t.rot[i,8]),.01)
            self.assertAlmostEqual(t.p[i,2],34,delta=1)
            for arm in ('left','right'):
                self.send('run',arm,paths[arm])
                self.finish()
                for _ in range(40):
                    self.scene.advance()
                if arm=='left':
                    self.assertGreater(t.rot[i,8],.99)
                    self.assertAlmostEqual(t.p[i,0],0,delta=1)
            self.assertAlmostEqual(t.p[i,2],56,delta=1)
            self.assertEqual(t.tilt,0)
        for arm in ('left','right'):
            self.send('home',arm)
            self.finish()
        for _ in range(10):
            self.scene.advance()
        self.assertEqual(t.score,100)
        self.scene.reset()
        self.assertEqual(t.score,0)
        self.assertLess(max(abs(t.rot[:,8])),.01)
