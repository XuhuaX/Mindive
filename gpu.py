"""Launch from the RoboDojo root with its Isaac Lab Python environment."""
import io
import sys
from pathlib import Path
from types import ModuleType

from backends.base import ROBODOJO, Simulation
from server import Console, JOG_STEPS

root = Path.cwd()
sys.path.insert(0, str(root))
sys.path.insert(1, str(root / "XPolicyLab"))
# Kit can import a different top-level utils package during startup.
if (root / "utils" / "load_file.py").is_file() and not (root / "utils" / "__init__.py").exists():
    upstream_utils = ModuleType("utils")
    upstream_utils.__path__ = [str(root / "utils"), str(root / "XPolicyLab" / "utils")]
    sys.modules["utils"] = upstream_utils
task_index = sys.argv.index("--task_name")
console = Console(ROBODOJO, sys.argv[task_index + 1])


class LocalController:
    def __init__(self, **kwargs):
        pass

    def call(self, func_name):
        if func_name != "reset":
            raise ValueError(f"Unexpected policy call: {func_name}")

    def close(self):
        pass


class StopConsole(BaseException):
    pass


def launch():
    from src.eval_client import main as upstream
    from src.eval_client import eval_env
    from PIL import Image
    from route_io import route_io
    import numpy as np
    from transforms3d.euler import quat2euler
    from transforms3d.quaternions import axangle2quat, qmult

    from views import TABLE, VIEWS, Contacts, StackGoal, install, project_matrix
    from transforms3d.quaternions import quat2mat
    install()
    create = upstream.create_eval_env
    eval_env.WsModelClient = LocalController
    environment = None

    def create_console_env(*args, **kwargs):
        nonlocal environment
        env = environment = create(*args, **kwargs)
        env._stream_vision = lambda *_args: None
        manager = env.robot_manager
        robots = {robot.arm_name.split("_")[0]: robot for robot in manager.robot_list
                  if robot.type == "target" and robot.ee_type == "gripper"}
        supported = set(robots) == {"left", "right"}
        home = {}
        contacts = {}
        origin_tick = None
        # RoboDojo's last_commanded_gripper stores a rate-limited intermediate
        # setpoint. Keep the requested endpoints separately, in action units.
        grip_goals = {}

        def normalize(robot, opening):
            lo, hi = robot.gripper_scale
            normalized = (opening - lo) / (hi - lo)
            if robot.gripper_move["sign"] != 1:
                normalized = 1 - normalized
            return float(np.clip(normalized, 0, 1))

        def grip_target(side, fallback):
            # Contact keeps the fingers wider than commanded. Following the
            # measured width would unload the position drive on the next jog.
            robot = robots[side]
            key = manager.process_name(robot.gripper_name)
            return grip_goals.get(key, fallback)

        def measure(side):
            robot = robots[side]
            joints = manager.get_joint(robot, env_idx_list=[0])[0]
            pose = manager.get_real_endpose(robot, env_idx_list=[0])[0]
            opening = manager.get_end_effector_real_val(robot, env_idx_list=[0])[0][0]
            return joints, pose, normalize(robot, opening)

        def set_target(side, command, measured):
            kind = command["kind"]
            distance, degrees = JOG_STEPS[command["preset"]]
            joints, pose, opening = measured[side]
            robot = robots[side]
            if kind == "joint":
                axis, direction = command["axis"], command["direction"]
                articulation = manager.robot_key[manager.robot_list.index(robot)]
                lower, upper = articulation.data.soft_joint_pos_limits[0, robot.arm_joint_indices[axis]].tolist()
                joints[axis] = np.clip(joints[axis] + direction * np.deg2rad(degrees), lower, upper)
            elif kind in ("position", "rotation", "velocity"):
                vector = (np.asarray(command["delta"][3:]) if kind=="velocity" else np.asarray(command["vector"], dtype=float) if "vector" in command
                          else np.eye(3)[command["axis"]] * command["direction"])
                if kind == "position":
                    pose[:3] += vector * distance
                else:
                    if kind=="velocity":
                        pose[:3]+=command["delta"][:3]
                        degrees=180/np.pi
                    magnitude = np.linalg.norm(vector)
                    if magnitude:
                        rotation = axangle2quat(vector / magnitude, magnitude * np.deg2rad(degrees))
                        pose[3:] = qmult(rotation, pose[3:])
                result = manager.solve_ik(pose.tolist(), env_idx=0, robot=robot)
                if result["status"] != "Success":
                    raise ValueError("末端目标不可达，请缩小步长或先用关节模式调整")
                solution = np.asarray(result["joint_value"]).reshape(joints.shape)
                if not np.isfinite(solution).all() or np.max(np.abs(solution - joints)) > np.deg2rad(25):
                    raise ValueError("该目标需要较大的关节变化，请缩小步长")
                joints = solution
            elif kind == "ready":
                dest = np.asarray(command["joints"])
                delta = dest - joints
                joints = joints + delta / max(1., np.max(np.abs(delta))/np.deg2rad(6))
                lo,hi = robot.gripper_scale
                opening = (.029-lo)/(hi-lo)
            elif kind == "home":
                if command.get("bounded"):
                    opening = 1.
                joints = joints + np.clip(home[side]-joints, -np.deg2rad(12), np.deg2rad(12)) if command.get("bounded") else home[side].copy()
            else:
                opening = float(command["direction"] > 0)
            measured[side] = joints, pose, opening

        def jog(command):
            if not supported:
                raise ValueError("当前机器人配置不支持双臂微调")
            measured = {}
            for name in robots:
                joints, pose, opening = measure(name)
                measured[name] = joints, pose, grip_target(name, opening)
            targets = command["sticks"] if command["op"] in ("stick","route") else {command["arm"]: command}
            for side, spec in targets.items():
                set_target(side, spec, measured)
                if command["op"]=="route" and spec["kind"]=="gripper":
                    robot=robots[side]
                    q,pose,_=measured[side]
                    measured[side]=q,pose,normalize(robot,.029 if spec["direction"]>0 else .003)
            action = {}
            for name, (joint_values, _, gripper) in measured.items():
                target = robots[name]
                action[manager.process_name(target.arm_name)] = joint_values
                action[manager.process_name(target.gripper_name)] = [gripper]
            advance(action)
            if command["op"]!="route" and any(spec["kind"] == "gripper" for spec in targets.values()):
                # Paused mode has no idle physics. Reapply the goal through
                # RoboDojo's normal rate limiter for 0.24 s of simulation.
                hold_grips(round(.24 / env.sim.step_dt))

        def hold_grips(count):
            hold = {}
            for robot in robots.values():
                key = manager.process_name(robot.gripper_name)
                if key not in grip_goals:
                    continue
                fraction = grip_goals[key]
                if robot.gripper_move["sign"] != 1:
                    fraction = 1 - fraction
                lo, hi = robot.gripper_scale
                primary = lo + fraction * (hi - lo)
                _, scale, offset = robot.gripper_move["mimic"]
                hold[key] = {"position": [primary, primary * scale + offset]}
            for _ in range(max(1, count)):
                manager.control_manager.push([0], [[hold]])
                env.step(env_idx_list=[0])

        from concurrent.futures import ThreadPoolExecutor
        encoders=ThreadPoolExecutor(max_workers=4,thread_name_prefix="preview")

        def encode_rgb(rgb):
            image=Image.fromarray(rgb)
            image.thumbnail((960,720))
            with io.BytesIO() as stream:
                image.save(stream,"JPEG",quality=78)
                return "image/jpeg",stream.getvalue()

        def capture(_tick):
            env.obs_manager.render_for_capture()
            observation = env.obs_manager.get_obs(env_idx_list=[0])[0]
            frames = {}
            console.depth={}
            for key, camera in observation.get("vision", {}).items():
                if camera.get("color") is None:
                    continue
                if "depth" in camera:
                    console.depth[str(key)]=tuple(np.array(camera[k],copy=True) for k in ("depth","intrinsic_matrix","extrinsic_matrix"))
                rgb = np.asarray(camera["color"], dtype=np.uint8)[..., :3]
                # Buffer ownership remains with this capture until all workers finish.
                frames[str(key)] = encoders.submit(encode_rgb, rgb)
            frames={key:f.result() for key,f in frames.items()}
            if not frames:
                raise RuntimeError("当前配置没有 RGB 相机帧，请检查 observation 和 camera 配置")
            console.update(arms=feedback(),simTime=round((env.sim._sim_step_counter-origin_tick)*env.sim.physics_dt,3),
                           projections={k:project_matrix(v) for k,v in console.depth.items() if k in VIEWS})
            return frames

        def feedback(full=True):
            telemetry = {}
            if supported:
                for side in robots:
                    joints, pose, opening = measure(side)
                    home.setdefault(side, joints.copy())
                    if not full:
                        tcp=pose[:3]+.144*quat2mat(pose[3:])[:,0]-[0,0,TABLE]
                        telemetry[side]=dict(tcp=tcp*1000,joints=np.rad2deg(joints))
                        continue
                    if np.isfinite(joints).all() and np.isfinite(pose).all() and np.isfinite(opening):
                        robot = robots[side]
                        if side not in contacts:
                            try:
                                art = manager.robot_key[manager.robot_list.index(robot)]
                                contacts[side] = Contacts(env,art,robot)
                            except Exception as exc:
                                print("Contact view unavailable",repr(exc))
                                contacts[side] = None
                        try:
                            dual = contacts[side].read() if contacts[side] else None
                        except Exception as exc:
                            print("Contact data unavailable",repr(exc))
                            contacts[side] = None
                            dual = None
                        fingers = manager.get_end_effector_real_val(robot,env_idx_list=[0])[0]
                        tcp = pose[:3] + .144*quat2mat(pose[3:])[:,0] - [0,0,TABLE]
                        telemetry[side] = {
                            "tcp": (1000*tcp).tolist(),
                            "gap": round(float(sum(fingers)*1000),1),
                            "dual": dual,
                            "joints": np.rad2deg(joints).tolist(),
                            "position": (pose[:3] * 1000).tolist(),
                            "rotation": np.rad2deg(quat2euler(pose[3:])).tolist(),
                            "opening": round(opening * 100),
                            "openingTarget": round(grip_target(side, opening) * 100, 1),
                        }
            return telemetry

        def advance(action):
            if env.end_flag[0] or not env.success[0]:
                raise ValueError("仿真异常终止，请重置场景")
            if action:
                env.take_action({key: np.asarray(values) for key, values in action.items()})
                for robot in robots.values():
                    key = manager.process_name(robot.gripper_name)
                    if key in action:
                        grip_goals[key] = float(np.clip(action[key][0], 0, 1))
            else:
                if supported and grip_goals:
                    hold_grips(int(env.obs_manager.collect_interval))
                else:
                    for _ in range(max(1,int(env.obs_manager.collect_interval))):
                        env.sim_step(render=False)
                env.reward_manager.step(env_idx_list=[0])

        def interactive():
            nonlocal origin_tick
            origin_tick = env.sim._sim_step_counter
            seed = list(env.env_seeds)
            # Keep the benchmark configuration unchanged outside this interactive session.
            goal=None

            def begin_episode():
                nonlocal goal
                env.step_lim=float("inf")
                if console.task=="stack_blocks":
                    goal=StackGoal(env)
                    return
                env.run_reward()
                if not env.reward_manager.check_list[0]:
                    raise RuntimeError("No task completion checks were registered")

            def completed():
                if goal is not None:
                    return goal()
                return bool(env.reward_manager.get_reward(final_check=False,env_idx_list=[0])[0]>.999)

            begin_episode()
            env.is_episode_end = lambda: False

            def reset():
                nonlocal origin_tick
                env.reset(seed=seed)
                begin_episode()
                origin_tick = env.sim._sim_step_counter
                grip_goals.clear()
                home.clear()
                contacts.clear()

            try:
                dt=max(1,int(env.obs_manager.collect_interval))*env.sim.step_dt
                console.attach(Simulation(advance,reset,capture,jog,completed,lambda:feedback(False),dt,lambda:route_io(env)))
            except KeyboardInterrupt:
                raise StopConsole from None
            finally:
                encoders.shutdown(wait=True)

        env.run_eval = interactive
        return env

    upstream.create_eval_env = create_console_env
    try:
        upstream.main()
        raise RuntimeError("没有进入交互会话，请检查任务和场景种子")
    except StopConsole:
        try:
            if environment is not None:
                environment.close()
        finally:
            if upstream.enable_monitor:
                upstream.get_monitor().shutdown()
            upstream.simulation_app.close()


if __name__ == "__main__":
    with console.serve():
        launch()
