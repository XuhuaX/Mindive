"""Single-environment X5 buffer transfers during a SuperServo step."""
from contextlib import contextmanager
import numpy as np


class JointSnapshot:
    """Reuse readings only until the next Isaac physics substep."""
    def __init__(self, sim, devices):
        self.sim, self.devices = sim, devices
        self.stamp = None
        self.values = {}

    def read(self, robot, indices):
        stamp = self.sim._sim_step_counter
        if self.stamp != stamp:
            self.values.clear()
            self.stamp = stamp
        key = id(robot)
        if key not in self.values:
            self.values[key] = self.devices[key].data.joint_pos[0].detach().cpu().numpy().copy()
        return {0: self.values[key][list(indices)].copy()}


@contextmanager
def route_io(env):
    manager = env.robot_manager
    robots = manager.robot_list
    if (env.num_envs != 1 or len(robots) != 2 or
            any(r.robot_type != 'arm' or r.ee_type != 'gripper' or
                len(r.arm_joint_indices)!=6 or len(r.gripper_joint_indices)!=2
                for r in robots)):
        yield
        return

    import torch
    devices = {id(r): a for r,a in zip(robots,manager.robot_key)}
    cache = JointSnapshot(env.sim,devices)
    original = manager.control_robot
    def reader(attr, fallback):
        def get(robot,env_idx_list=None):
            if env_idx_list is not None and 0 not in env_idx_list:
                return fallback(robot,env_idx_list)
            return cache.read(robot,getattr(robot,attr))
        return get

    def control(meta_control_list=None):
        if not meta_control_list or not hasattr(meta_control_list[0],'get_action'):
            return original(meta_control_list)
        # The upstream control queue already interpolated the joints. Keep
        # its own measured-width rate limiter and mimic calculation intact.
        action=meta_control_list[0].get_action(manager,env_idx=0)
        batch=np.empty((2,14),dtype=np.float32)
        for i,r in enumerate(robots):
            arm=action[manager.process_name(r.arm_name)]
            batch[i,:6]=arm['position']
            batch[i,6:12]=arm['velocity']
            batch[i,12:]=action[manager.process_name(r.gripper_name)]['position']
        targets=torch.as_tensor(batch,device=env.sim.device)
        for i,r in enumerate(robots):
            art=devices[id(r)]
            art.set_joint_position_target(targets[i:i+1,:6],joint_ids=r.arm_joint_indices)
            art.set_joint_velocity_target(targets[i:i+1,6:12],joint_ids=r.arm_joint_indices)
            art.set_joint_position_target(targets[i:i+1,12:],joint_ids=r.gripper_joint_indices)

    replacements=dict(get_joint=reader('arm_joint_indices',manager.get_joint),
                      get_end_effector_real_val=reader('gripper_joint_indices',manager.get_end_effector_real_val),
                      control_robot=control)
    saved={k:vars(manager)[k] for k in replacements if k in vars(manager)}
    try:
        vars(manager).update(replacements)
        yield
    finally:
        for k in replacements:
            vars(manager).pop(k,None)
        vars(manager).update(saved)
