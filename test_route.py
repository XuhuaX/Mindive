import unittest
import numpy as np
from studio import Studio, unproject
from views import project_matrix

class Routes(unittest.TestCase):
    def test_patch(self):
        s=Studio()
        a=s.arms['right']
        a.ready=True
        arms={'right':{'tcp':[140,-270,125]}}
        def submit(cmd,text,rate=1):
            s.command(dict(cmd=cmd,text=text,arm='right',rate=rate),arms,None)
        submit('run','140 -270 135 1 stop\n140 -270 110 1 close')
        a.elapsed=.5
        before=a.pieces[0].at(.5)[0]
        submit('patch','1 140 -270 140 1 stop',2)
        np.testing.assert_allclose(a.pieces[0].at(0)[0],before)
        self.assertEqual(a.pieces[0].T,.5)
        self.assertEqual(a.pieces[1].T,.5)
        a.elapsed=.3
        self.assertEqual(a.locked,1)
        with self.assertRaises(ValueError):submit('patch','1 140 -270 145 1 stop',2)
        submit('patch','2 140 -270 90 1 stop',.25)
        self.assertEqual(a.pieces[1].T,4)
        self.assertEqual(a.remaining,.2)
        self.assertFalse(s.arms['left'].busy)

    def test_pick(self):
        T=np.eye(4)
        T[:3,3]=[0,0,1.765]
        f=(np.ones((720,960)),np.array([[800,0,480],[0,800,360],[0,0,1]]),T)
        xyz=unproject(f,.4,.45)
        self.assertEqual(xyz[2],0)
        q=project_matrix(f)@np.r_[xyz,1]
        np.testing.assert_allclose(q[:2]/q[2],[384.5/960,324.5/720],atol=1e-5)


class Timing(unittest.TestCase):
    def test_timer(self):
        from server import TaskTimer
        t=TaskTimer()
        self.assertEqual(t.info(50)['status'],'idle')
        for i in range(600):
            t.accept(50+i)
        self.assertEqual(t.info(650)['commands'],600)
        t.finish(650.012)
        t.accept(700)
        t.finish(701)
        self.assertEqual(t.info(900),dict(status='completed',commands=600,elapsedMs=600012))

    def test_dual_grip(self):
        s=Studio()
        arms={side:{'tcp':[x,-270,125]} for side,x in [('left',-190),('right',140)]}
        for side,arm in s.arms.items():
            arm.ready=True
            x=arms[side]['tcp'][0]
            s.command(dict(arm=side,cmd='run',rate=1,
                           text=f'{x} -270 125 .2 close\n{x} -270 125 .2 open'),arms,None)
        actions=[]
        for i in range(5):
            s.step(arms,actions.append,.04)
        self.assertEqual(len(actions),1)
        self.assertEqual(set(actions[0]['sticks']),set(s.arms))
        for i in range(17):
            self.assertFalse(s.step(arms,actions.append,.04))
        self.assertTrue(all(a.hold==0 for a in s.arms.values()))
        for i in range(5):
            s.step(arms,actions.append,.04)
        self.assertEqual(len(actions),2)

    def test_completion_and_reset(self):
        from server import Console
        from unittest.mock import patch
        from backends.base import DEMO
        c=Console(DEMO,'stack_blocks')
        class End(BaseException):pass
        history=[]
        ops=iter(['step','step','step','reset',None])
        def next_command():
            history.append(c.timer.info(90))
            op=next(ops)
            if not op:raise End()
            return dict(op=op,id=len(history))
        c.commands.get_nowait=next_command
        with patch('server.time.sleep'),self.assertRaises(End):
            c.run(lambda _:None,lambda:None,lambda _:{'cam':1},
                  completed=lambda:len(history)>=2)
        self.assertEqual([x['status'] for x in history],['idle','running','completed','completed','idle'])
        self.assertEqual(history[2],history[3])
        self.assertEqual(history[-1]['commands'],0)

    def test_any_order_no_arm_condition(self):
        from views import stacked
        def block(x,z):
            return np.array([x,0,z]),z-.0175,z+.0175
        blocks=[block(.001,.035),block(0,0),block(0,.07)]
        self.assertTrue(stacked(blocks,.015))
        self.assertFalse(stacked(blocks[:2],.015))
        self.assertFalse(stacked(blocks[:2]+[block(0,.15)],.015))
        self.assertFalse(stacked(blocks[:2]+[block(.03,.07)],.015))


class RoutePerformance(unittest.TestCase):
    def test_capture_budget(self):
        from server import route_frame_due
        self.assertFalse(route_frame_due(1.05,1,1))
        self.assertFalse(route_frame_due(1.20,1,2))
        self.assertTrue(route_frame_due(1.12,1,3))
        self.assertTrue(route_frame_due(1.33,1,2))

    def test_rtf(self):
        from server import RouteStats
        stats=RouteStats()
        stats.add(.04,.10,.1,0)
        metrics=stats.add(.04,.22,.10,.12)
        self.assertEqual(metrics,dict(rtf=.25,seconds=.32,steps=2,frames=1,
                                      stepMs=100.,captureMs=120.))

    def test_terminal_accuracy(self):
        from studio import Arm
        a=Arm('right')
        a.ready=True
        a.submit(dict(cmd='run',text='140 -270 125 .2 stop\n140 -270 125 .2 close'),[140,-270,125])
        a.elapsed=.16
        actions=[]
        a.step(dict(tcp=[141,-270,125]),actions.append,.04)
        self.assertEqual(a.index,0)
        a.step(dict(tcp=[140.7,-270,125]),actions.append,.04)
        self.assertEqual(a.index,1)


class RouteBuffers(unittest.TestCase):
    def test_snapshot_expires_every_physics_step(self):
        from types import SimpleNamespace as NS
        from unittest.mock import MagicMock
        from route_io import JointSnapshot
        sim=NS(_sim_step_counter=40)
        robot=object()
        source=MagicMock()
        q=np.arange(8,dtype=np.float32)
        read=source.detach.return_value.cpu.return_value.numpy
        read.return_value=q
        cache=JointSnapshot(sim,{id(robot):NS(data=NS(joint_pos=[source]))})
        cache.read(robot,[0,1])[0][:]=0
        q[0]=5
        np.testing.assert_equal(cache.read(robot,[0,1])[0],[0,1])
        np.testing.assert_equal(cache.read(robot,[6,7])[0],[6,7])
        self.assertEqual(read.call_count,1)
        sim._sim_step_counter+=1
        self.assertEqual(cache.read(robot,[0])[0][0],5)
        self.assertEqual(read.call_count,2)

    def test_batch_and_restore(self):
        from types import SimpleNamespace as NS
        from unittest.mock import MagicMock, patch
        from route_io import route_io
        import sys
        robots=[NS(robot_type='arm',ee_type='gripper',arm_name=side,gripper_name=side+'ee',
                   arm_joint_indices=list(range(6)),gripper_joint_indices=[6,7]) for side in ('L','R')]
        arts=[MagicMock(),MagicMock()]
        manager=NS(robot_list=robots,robot_key=arts,process_name=str,get_joint=None,
                   get_end_effector_real_val=None,control_robot=None)
        env=NS(sim=NS(device='cpu'),num_envs=1,robot_manager=manager)
        cmd=MagicMock()
        cmd.get_action.return_value={r.arm_name:dict(position=np.arange(6)+i,velocity=0)
                                     for i,r in enumerate(robots)}
        cmd.get_action.return_value.update(Lee=dict(position=[.01,.01]),Ree=dict(position=[.02,.02]))
        with patch.dict(sys.modules,torch=NS(as_tensor=lambda batch,device:batch)):
            with self.assertRaises(RuntimeError),route_io(env):
                manager.control_robot([cmd])
                raise RuntimeError('stop')
        self.assertIsNone(manager.control_robot)
        self.assertIsNone(manager.get_joint)
        cmd.get_action.assert_called_once()
        for i,art in enumerate(arts):
            pos=art.set_joint_position_target.call_args_list
            np.testing.assert_equal(pos[0].args[0],[np.arange(6)+i])
            np.testing.assert_allclose(pos[1].args[0],[[.01*(i+1)]*2])
            np.testing.assert_equal(art.set_joint_velocity_target.call_args.args[0],np.zeros((1,6)))
