"""SuperServo X5 camera definitions from control.py, in table coordinates."""
import numpy as np

TABLE = .765
OFFICIAL_VIEWS = {
    'top': ((-.124,.186,.855), (1,0,0), (0,.875,-.484), 27),
    'front': ((-.04,-1.21,.54), (1,0,0), (0,.405,.914), 36),
    'side': ((.76,-.16,.48), (-.12,.993,0), (-.39,-.047,.919), 31),
}


# Head is 175 mm forward of the stock mount. Low counter-angle for stacking.
VIEWS = {
    'cam_head': ((0,-.235,.78), (1,0,0), (0,.987,.16), 56),
    'side': ((.94,.56,.465), (-.635,.773,0), (-.252,-.207,.945), 42),
}

def install():
    from env.camera_manager.camera_manager import REAL_MAP
    for name, (*_, fov) in VIEWS.items():
        aperture = 20 * np.tan(np.deg2rad(fov / 2))
        REAL_MAP['route_'+name] = dict(resolution=(960,720), focal_length=10.,
            horizontal_aperture=float(aperture*4/3), vertical_aperture=float(aperture),
            clipping_range=(.005,10.))


def calibration(frame):
    # Legacy Isaac frames use the RoboDojo tabletop. Other backends supply Z.
    return (*frame,TABLE) if len(frame)==3 else frame


def project_matrix(frame):
    depth,K,T,z0 = calibration(frame)
    h,w = depth.shape
    R = np.diag([1,-1,-1]) @ T[:3,:3].T
    return (np.diag([1/w,1/h,1]) @ K @ R @
            np.column_stack((np.eye(3), ([0,0,z0]-T[:3,3])*1000))).tolist()


class Contacts:
    """Test both finger links against the same block using PhysX contact pairs."""
    def __init__(self, env, articulation, robot):
        from env.scene_manager.contact_monitor import create_contact_view
        lm = env.scene_manager.layout_manager
        paths = articulation.root_physx_view.link_paths[0]
        fingers = [paths[articulation.body_names.index(n)] for n in robot.gripper_finger_links]
        self.pairs = []
        self.dt = env.sim.physics_dt
        for label in lm.get_labels_by_prefix(prefix='block_',env_idx=0):
            obj = lm.get_scene_object(0,lm.get_instance_name(0,label))
            self.pairs.append([create_contact_view(path,obj.usd_prim_path,
                f'{robot.arm_name}_{label}_{i}',max_contact_count=32) for i,path in enumerate(fingers)])

    def read(self):
        from env.scene_manager.contact_monitor import read_contact_points
        if not self.pairs:
            return None
        for pair in self.pairs:
            contacts = [read_contact_points(view,self.dt) for view in pair]
            if any(c is None for c in contacts):
                return None
            if all(np.any(np.abs(c[1]) > 0) for c in contacts):
                return True
        return False


def encode_depth(frame):
    """Camera-space depth in tenths of a millimetre, zero marks missing data."""
    import json
    import zlib
    depth,K,T,z0=calibration(frame)
    h,w=depth.shape
    header=json.dumps([w,h,K.tolist(),T.tolist(),z0]).encode()
    values=np.where((depth>0)&(depth<5),depth,0)
    raw=np.rint(values*10000).astype('<u2')
    return header+b'\n'+zlib.compress(raw.tobytes(),1)


class StackGoal:
    """RoboDojo's horizontal tolerances plus a check for vertical gaps."""
    labels=('block_0','block_1','block_2')

    def __init__(self,env):
        self.layout=env.scene_manager.layout_manager
        self.threshold=env._stacked_xy_thresholds()[0]
        self.vertices={}
        for label in self.labels:
            name=self.layout.get_instance_name(0,label)
            obj=self.layout.get_scene_object(0,name)
            self.vertices[label]=np.asarray(obj.local_collision_vertices).reshape(-1,3)

    def __call__(self):
        from transforms3d.quaternions import quat2mat
        blocks=[]
        for label in self.labels:
            p,q=self.layout.get_instance_pose(0,label)
            if not np.isfinite(p).all() or not np.isfinite(q).all():
                return False
            z=self.vertices[label] @ quat2mat(q)[2] + p[2]
            blocks.append((p,float(z.min()),float(z.max())))
        return stacked(blocks,self.threshold)


def stacked(blocks,threshold):
    # is_stacked defaults to no maximum Z separation. An overhead pass must
    # not finish the clock before the block has settled onto its neighbour.
    tower=sorted(blocks,key=lambda b:b[0][2])
    return len(tower)==3 and all(
        np.linalg.norm(upper[0][:2]-lower[0][:2])<=threshold and
        upper[0][2]-lower[0][2]>=.005 and abs(upper[1]-lower[2])<=.0015
        for lower,upper in zip(tower,tower[1:]))
