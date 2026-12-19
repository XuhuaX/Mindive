# Run once from the RoboDojo repository root. Original configs are untouched.
from pathlib import Path
import yaml
root=Path("env_cfg")
def read(path): return yaml.safe_load((root/path).read_text())
def write(path, data): (root/path).write_text(yaml.safe_dump(data,sort_keys=False))
c=read("camera/camera_config.yml")
for a in c["annotator"].values():
    a["distance_to_image_plane_capture"]=dict(type="distance_to_image_plane",device="cpu")
write("camera/studio_depth.yml",c)
e=read("arx_x5.yml")
e["config"]["camera"]="studio_depth"
e["observation"]["vision"].update(depth=True,intrinsic_matrix=True,extrinsic_matrix=True)
write("studio_x5.yml",e)

from views import VIEWS, TABLE
from transforms3d.quaternions import mat2quat
import numpy as np
for name,(p,x,y,_) in VIEWS.items():
    x=x/np.linalg.norm(x)
    z=np.cross(x,y)
    z/=np.linalg.norm(z)
    q=mat2quat(np.column_stack((x,np.cross(z,x),z)))
    c[name]=dict(camera=dict(type='route_'+name,mesh='pinhole',
                 pos=[p[0],p[1],p[2]+TABLE],ori=q.tolist()))
    c['annotator'][name]=c['annotator']['common'].copy()
write('camera/route_depth.yml',c)
e['config']['camera']='route_depth'
write('route_x5.yml',e)
