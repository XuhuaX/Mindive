import json
import teleop
from contextlib import nullcontext
import math
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parent
JOG_STEPS = {"fine": (.001, 1), "normal": (.005, 3), "large": (.015, 8)}


def validate_sticks(sticks):
    if not isinstance(sticks, dict) or not sticks or sticks.keys() - {"left", "right"}:
        raise ValueError("请选择机械臂")
    for stick in sticks.values():
        if (not isinstance(stick, dict) or stick.get("kind") not in ("position", "rotation")
                or stick.get("preset") not in tuple(JOG_STEPS)):
            raise ValueError("摇杆模式或步长无效")
        vector = stick.get("vector")
        if (not isinstance(vector, list) or len(vector) != 3
                or not all(type(v) in (int, float) and -1 <= v <= 1 for v in vector)
                or not 1e-7 < math.hypot(*vector) <= 1.000001):
            raise ValueError("摇杆偏移超出范围")


class TaskTimer:
    """One monotonic stopwatch per scene, shared by every panel and viewer."""
    def __init__(self):
        self.start=None
        self.stop=None
        self.commands=0

    @property
    def running(self):
        return self.start is not None and self.stop is None

    def accept(self,now):
        if self.stop is not None:
            return
        if self.start is None:
            self.start=now
        self.commands+=1

    def finish(self,now):
        if self.running:
            self.stop=now

    def info(self,now):
        end=self.stop if self.stop is not None else now
        return dict(status='completed' if self.stop is not None else 'running' if self.running else 'idle',
                    elapsedMs=round(1000*(end-self.start)) if self.start is not None else 0,
                    commands=self.commands)


class RouteStats:
    """Accumulate only active steps, excluding user pauses and idle time."""
    def __init__(self):
        self.total=self.sim=self.render=self.work=0.
        self.steps=self.frames=0

    def add(self, dt, wall, work, render):
        self.total+=wall
        self.sim+=dt
        self.work+=work
        self.render+=render
        self.steps+=1
        self.frames+=int(render>0)
        return dict(rtf=round(self.sim/max(self.total,1e-6),3),
                    seconds=round(self.total,3),steps=self.steps,frames=self.frames,
                    stepMs=round(1000*self.work/self.steps,1),
                    captureMs=round(1000*self.render/max(1,self.frames),1))


def route_frame_due(now, last_frame, steps):
    # Count from completion of the previous capture, not its start. Don't
    # let a slow render make the next render immediately due.
    return (steps>=3 and now-last_frame>=.115) or now-last_frame>=.32


class Console:
    def __init__(self, mode, task):
        self.velocity=teleop.Velocity()
        self.mode, self.task = mode, task
        self.timer=TaskTimer()
        self.frames = {}
        self.depth = {}
        self.history = {}
        self.rgb_history = {}
        self.heartbeat = time.monotonic()
        self.commands = queue.Queue(maxsize=1)
        self.lock = threading.Lock()
        self.state = dict(status="booting", tick=0, revision=0, error="", ack=0)

    def update(self, **fields):
        with self.lock:
            self.state.update(fields)

    def publish(self, frames):
        with self.lock:
            self.frames = frames
            self.state["revision"] += 1
            self.history[self.state["revision"]] = self.depth if frames else {}
            self.rgb_history[self.state["revision"]] = frames
            if not frames:
                self.history.clear()
                self.rgb_history.clear()
            if len(self.history)>12:
                del self.rgb_history[min(self.history)]
                del self.history[min(self.history)]

    def run(self, advance, reset, capture, jog=None, completed=None, feedback=None, dt=.04, route_context=nullcontext):
        from studio import Studio
        studio=Studio()
        status="paused"
        tick=0
        last_frame=0.
        since_frame=0
        stats=RouteStats()
        moving=False
        continuous=False
        self.update(status=status,studio=studio.info())
        while True:
            started=time.monotonic()
            try:
                command=self.commands.get_nowait()
            except queue.Empty:
                command=None
            op=command["op"] if command else None
            changed=False
            was_busy=studio.busy
            routed=False
            previous=moving
            moving=False
            if command or studio.busy or status!="paused":
                self.velocity.stop()
            try:
                if op=="reset":
                    self.update(status="resetting")
                    self.publish({})
                    reset()
                    studio=Studio()
                    tick,status,continuous=0,"paused",False
                    self.timer=TaskTimer()
                    self.update(perf=None)
                elif op=="studio":
                    if status!="paused":
                        raise ValueError("Pause simulation first")
                    studio.command(command,self.state.get("arms",{}),jog)
                    if not was_busy and studio.busy:
                        stats=RouteStats()
                        self.update(perf=None)
                        since_frame=0
                        last_frame=time.monotonic()
                    if command["cmd"] in ("ready","home","run","patch"):
                        continuous=True
                elif op:
                    if studio.busy:
                        raise ValueError("Finish the route first")
                    if op in ("jog","stick"):
                        if status!="paused" or jog is None:
                            raise ValueError("请暂停仿真后微调机械臂")
                        jog(command)
                        changed=True
                    elif op=="pause":
                        status="paused"
                    else:
                        advance(command.get("action"))
                        changed=True
                        if op=="run":
                            status="running"
                    studio=Studio()
                    continuous=False

                if command and (op in ("jog","stick","step","action","run") or
                        (op=="studio" and command["cmd"] in ("ready","home","run","patch"))):
                    self.timer.accept(started)
                if not command:
                    if studio.busy and time.monotonic()-self.heartbeat>5:
                        studio.paused=True
                        studio.arms[studio.arm].message="Paused: viewer disconnected"
                    sample=self.velocity.read(dt) if status=="paused" and not studio.busy else None
                    if sample:
                        if not previous:
                            studio=Studio()
                            continuous=False
                            self.update(error="")
                        jog(sample)
                        if not previous:
                            self.timer.accept(started)
                        changed=moving=True
                    elif not studio.paused and studio.busy:
                        routed=True
                        with route_context():
                            if not studio.step(feedback(),jog,dt):
                                advance(None)
                        changed=True
                    elif status=="running" or (continuous and not studio.paused and
                            self.timer.running and time.monotonic()-self.heartbeat<=5):
                        advance(None)
                        changed=True
                if changed:
                    tick+=1
                    if self.timer.running and completed and completed():
                        self.timer.finish(time.monotonic())
                        status="paused"
                work_end=time.monotonic()
                since_frame+=int(changed)
                render=0.
                force=(op=="reset" or not self.frames or (previous and not moving)
                       or (was_busy and not studio.busy)
                       or (studio.paused and (op=="studio" or since_frame>0)))
                if routed:
                    due=route_frame_due(work_end,last_frame,since_frame)
                else:
                    due=changed and (command or started-last_frame>=(.12 if moving or status=="running" else .4)
                                     or not self.timer.running)
                if force or due:
                    self.publish(capture(tick))
                    last_frame=time.monotonic()
                    since_frame=0
                    render=last_frame-work_end
                if routed:
                    self.update(perf=stats.add(dt,max(dt,time.monotonic()-started),work_end-started,render))
                self.update(status=status,tick=tick,studio=studio.info(),
                            **({"error":"","ack":command["id"]} if command else {}))
            except Exception as exc:
                status="paused"
                self.velocity.stop()
                if not command:
                    continuous=False
                    if studio.busy:
                        studio.paused=True
                        studio.arms[studio.arm].error=str(exc)
                self.update(status=status,studio=studio.info(),error=str(exc),
                            **({"ack":command["id"]} if command else {}))
            time.sleep(max(.001,dt-(time.monotonic()-started)))

    def serve(self):
        console = self
        port = int(os.getenv("WEB_PORT", "8765"))
        browser_port = int(os.getenv("BROWSER_PORT",port))

        if os.getenv("STICK_PORT"):
            teleop.start(self,int(os.environ["STICK_PORT"]),browser_port)

        class Handler(BaseHTTPRequestHandler):
            protocol_version="HTTP/1.1"
            timeout=25
            def reply(self, code, kind, data):
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def as_json(self, code, data):
                self.reply(code, "application/json", json.dumps(data).encode())

            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/":
                    return self.reply(200, "text/html; charset=utf-8", (ROOT / "index.html").read_bytes())
                if path=="/vendor/nipplejs.js":
                    return self.reply(200,"application/javascript",(ROOT/"vendor/nipplejs.js").read_bytes())
                if path=="/prompt":
                    return self.reply(200,"text/plain; charset=utf-8",(ROOT/"SKYDIVE.md").read_bytes())
                if path.startswith("/depth/"):
                    from urllib.parse import parse_qs
                    from views import encode_depth
                    try:
                        v=int(parse_qs(urlsplit(self.path).query)["v"][0])
                        with console.lock:
                            frame=console.history[v][path[7:]]
                        return self.reply(200,"application/octet-stream",encode_depth(frame))
                    except (ValueError, KeyError):
                        return self.as_json(409,dict(error="Expired depth frame"))
                if path=="/api/pick":
                    from urllib.parse import parse_qs
                    from studio import unproject
                    try:
                        q=parse_qs(urlsplit(self.path).query)
                        with console.lock:
                            frame=console.history[int(q['v'][0])][q['cam'][0]]
                        x,y=float(q['x'][0]),float(q['y'][0])
                        h,w=frame[0].shape
                        return self.as_json(200,dict(xyz=unproject(frame,x,y),pixel=[int(x*w),int(y*h)]))
                    except (KeyError,ValueError,OverflowError):
                        return self.as_json(409,dict(error="Depth unavailable or frame expired. Pick again."))
                if path == "/api/status":
                    if self.headers.get('X-Studio')=='active':
                        console.heartbeat=time.monotonic()
                    with console.lock:
                        data = dict(console.state,timer=console.timer.info(time.monotonic()), cameras=list(console.frames), mode=console.mode, task=console.task)
                    return self.as_json(200, data)
                if path.startswith("/frame/"):
                    from urllib.parse import unquote
                    with console.lock:
                        from urllib.parse import parse_qs
                        v = parse_qs(urlsplit(self.path).query).get("v",[""])[0]
                        source = console.rgb_history.get(int(v),{}) if v.isdecimal() else console.frames
                        frame = source.get(unquote(path[7:]))
                    if frame:
                        return self.reply(200, *frame)
                self.as_json(404, {"error": "资源不存在"})

            def do_POST(self):
                if self.path != "/api/control":
                    return self.as_json(404, {"error": "资源不存在"})
                if self.headers.get("Host") not in (f"localhost:{browser_port}", f"127.0.0.1:{browser_port}", f"127.0.0.1:{port}") or self.headers.get("Origin") not in (
                    None, f"http://localhost:{browser_port}", f"http://127.0.0.1:{browser_port}"
                ):
                    return self.as_json(403, {"error": "来源无效"})
                try:
                    size = int(self.headers.get("Content-Length", "0"))
                    if not 0 < size <= 16384 or self.headers.get_content_type() != "application/json":
                        raise ValueError("请求格式无效")
                    data = json.loads(self.rfile.read(size))
                    if not isinstance(data, dict) or data.get("op") not in ("run", "pause", "step", "reset", "action", "jog", "stick", "studio"):
                        raise ValueError("未知操作")
                    if data["op"]=="studio":
                        if data.get("cmd") not in ("run","patch","home","ready","pause","resume","reset") or data.get("arm") not in ("left","right"):
                            raise ValueError("Invalid route command")
                        if data["cmd"] in ("run","patch") and not isinstance(data.get("text"),str):
                            raise ValueError("Missing route")
                        console.heartbeat=time.monotonic()
                    if data["op"] == "stick":
                        validate_sticks(data.get("sticks"))
                    if data["op"] == "jog":
                        kind = data.get("kind")
                        axis = data.get("axis")
                        direction = data.get("direction")
                        if ("vector" in data or data.get("arm") not in ("left", "right")
                            or data.get("preset") not in tuple(JOG_STEPS)
                            or kind not in ("joint", "position", "rotation", "gripper", "home")
                            or type(axis) is not int or not 0 <= axis < (6 if kind == "joint" else 3)
                            or type(direction) is not int or direction not in (-1, 1)):
                            raise ValueError("微调参数无效")
                    if data["op"] == "action":
                        action = data.get("action")
                        if not isinstance(action, dict) or not action or not all(
                            isinstance(values, list) and values and all(
                                type(v) in (int, float) and math.isfinite(v) for v in values
                            ) for values in action.values()
                        ):
                            raise ValueError("动作须为键名到有限数字数组的映射")
                    data["id"] = time.time_ns() // 1000
                    with console.lock:
                        if console.state["status"] in ("booting", "resetting", "offline") or (
                            data["op"] in ("jog", "stick") and console.state["status"] != "paused"
                        ):
                            return self.as_json(409, {"error": "仿真当前不可操作"})
                        console.commands.put_nowait(data)
                    self.as_json(202, {"id": data["id"]})
                except queue.Full:
                    self.as_json(409, {"error": "已有命令等待执行"})
                except (ValueError, OverflowError) as exc:
                    self.as_json(400, {"error": str(exc)})

            def log_message(self, *_):
                pass

        server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        print(f"Mindive | http://127.0.0.1:{port}", flush=True)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        return server


def demo_frames(tick, offset, arms):
    result = {}
    drawings = {}
    for side, state in arms.items():
        x, y, z = state["position"]
        rx, ry, rz = state["rotation"]
        left = side == 'left'
        color = '#8fddf3' if left else '#f5c285'
        base = 85 if left else 555
        px = (230 if left else 410) + x + offset + 50 * math.sin(math.radians(state['joints'][0]))
        py = 174 - .45 * y - (z - 900)
        elbow = (px + base) * .5
        gap = 5 + .19 * state['opening']
        drawings[side] = f'''<g stroke-linecap="round" stroke-linejoin="round">
          <path d="M{base} 237 L{elbow} 90 L{px} {py}" fill="none" stroke="#243035" stroke-width="42"/>
          <path d="M{base} 237 L{elbow} 90 L{px} {py}" fill="none" stroke="#dce4e4" stroke-width="28"/>
          <circle cx="{elbow}" cy="90" r="16" fill="#37434b" stroke="{color}" stroke-width="4"/>
          <g transform="translate({px} {py}) rotate({rz + ry - rx})">
          <path d="M{-gap} 51 V26 H{gap} V51" stroke="{color}" stroke-width="9" fill="none"/>
          <rect x="-17" y="0" width="34" height="30" rx="6" fill="#45545a"/>
          <circle r="15" fill="{color}" stroke="#20292e" stroke-width="5"/></g></g>'''
    for name, box in (("左臂近景", "0 54 352 198"), ("双臂全景", "0 0 640 360"), ("右臂近景", "288 54 352 198")):
        svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="{box}">
        <defs><pattern id="grid" width="32" height="32" patternUnits="userSpaceOnUse">
        <path d="M32 0H0V32" fill="none" stroke="#41535d"/></pattern></defs>
        <rect width="640" height="360" fill="#253138"/>
        <path d="M0 182H640V360H0Z" fill="#43555c"/>
        <rect width="640" height="360" fill="url(#grid)"/>
        <path d="M280 217H360L345 249H295Z" fill="#df7b54"/>
        <ellipse cx="320" cy="217" rx="40" ry="10" fill="#733f33" stroke="#ffae88" stroke-width="4"/>
        {drawings['left']}{drawings['right']}
        <text x="22" y="333" fill="#dde6e9" font-family="monospace" font-size="16">DEMO / {tick:05d}</text>
        </svg>'''
        result[name] = "image/svg+xml", svg.encode()
    return result


if __name__ == "__main__":
    console = Console("demo", "工作台演示")
    offset = 0
    arms = {}

    def advance(action):
        global offset
        if action:
            offset = 60 * math.sin(next(iter(action.values()))[0])

    def reset():
        global offset
        offset = 0
        for side in ("left", "right"):
            arms[side] = dict(joints=[0.] * 6, position=[0., 0., 900.],
                              rotation=[0.] * 3, opening=100)

    def jog(command):
        if command["op"]=="velocity":
            arm=arms[command["arm"]]
            for i,d in enumerate(command["delta"]):
                arm["position" if i<3 else "rotation"][i%3]+=d*1000 if i<3 else math.degrees(d)
            return
        if command["op"] == "stick":
            for side, stick in command["sticks"].items():
                distance, degrees = JOG_STEPS[stick["preset"]]
                scale = distance * 1000 if stick["kind"] == "position" else degrees
                values = arms[side][stick["kind"]]
                for axis, delta in enumerate(stick["vector"]):
                    values[axis] += scale * delta
            return
        side, kind = command["arm"], command["kind"]
        axis, direction = command["axis"], command["direction"]
        arm = arms[side]
        distance, degrees = JOG_STEPS[command["preset"]]
        if kind == "home":
            arm["joints"] = [0.] * 6
            arm["position"] = [0., 0., 900.]
            arm["rotation"] = [0.] * 3
        elif kind == "gripper":
            arm["opening"] = 100 if direction > 0 else 0
        else:
            field = "joints" if kind == "joint" else kind
            arm[field][axis] += direction * (distance * 1000 if kind == "position" else degrees)


    def capture(tick):
        from copy import deepcopy
        console.update(arms=deepcopy(arms))
        return demo_frames(tick, offset, arms)

    reset()
    with console.serve():
        try:
            console.run(advance, reset, capture, jog)
        except KeyboardInterrupt:
            pass
