"""Start one backend per process. No implicit switch from simulation to hardware."""
import argparse
import os
import sys
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description='Mindive')
    parser.add_argument('backend',choices=('demo','robodojo','mujoco','ros2'))
    parser.add_argument('--port',type=int,default=8791)
    parser.add_argument('--joints',default='/joint_states')
    parser.add_argument('--camera',action='append',default=[],metavar='TOPIC')
    parser.add_argument('--task',choices=('fill_egg_holder','insert_tubes'),help='MuJoCo task')
    args=parser.parse_args()
    if args.task and args.backend!='mujoco':
        parser.error('--task is for MuJoCo only')
    if not 1024<=args.port<=65532:
        parser.error('Use a port from 1024 to 65532')
    os.environ.update(WEB_PORT=str(args.port),BROWSER_PORT=str(args.port))
    if args.backend=='ros2':
        from backends.ros2 import monitor
        return monitor(args.joints,args.camera)
    os.environ['STICK_PORT']=str(args.port+2)
    if args.backend=='robodojo':
        os.environ['MINDIVE_PYTHON']=sys.executable
        os.execvp('bash',['bash',str(Path(__file__).with_name('studio.sh'))])
    if args.backend=='mujoco':
        from backends.mujoco_x5 import launch
        return launch(args.task or "fill_egg_holder")
    else:
        from backends.demo import launch
    launch()


if __name__=='__main__':
    main()
