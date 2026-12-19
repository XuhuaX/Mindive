"""Latest velocity only. Every sample must echo a recent server timestamp."""
import asyncio
import json
import math
import threading
import time

SPEED = {"fine": (.035, 12), "normal": (.105, 35), "large": (.20, 65)}
TTL = .24


class Velocity:
    def __init__(self):
        self.lock = threading.Lock()
        self.owner = self.sample = None
        self.deadline = self.barrier = 0.

    def stop(self, owner=None):
        with self.lock:
            if owner is None or self.owner is owner:
                self.owner = self.sample = None
                self.barrier = time.monotonic()

    def submit(self, owner, data):
        arm, speed, axes, stamp = (data[k] for k in ("arm", "speed", "axes", "stamp"))
        if (arm not in ("left", "right") or speed not in SPEED or
                type(stamp) not in (float, int) or not isinstance(axes,list) or len(axes)!=6
                or not all(type(v) in (float,int) and -1<=v<=1 for v in axes)):
            raise ValueError("摇杆数据无效")
        if not any(axes):
            self.stop(owner)
            return
        with self.lock:
            now = time.monotonic()
            if not self.barrier < stamp <= now or now-stamp >= TTL:
                raise ValueError("指令已过期，请松开后重试")
            if self.owner is not None and self.owner is not owner and self.deadline>now:
                raise ValueError("其他窗口正在遥控")
            if self.owner is owner and self.deadline<=now:
                raise ValueError("遥控超时，请松开后重试")
            self.owner, self.deadline = owner, stamp + TTL
            self.sample = (arm,speed,axes)

    def read(self, dt):
        with self.lock:
            if not self.sample or time.monotonic()>=self.deadline:
                return
            arm,speed,axes = self.sample
            linear,angular = SPEED[speed]
            delta = []
            for group,rate in ((axes[:3],linear),(axes[3:],math.radians(angular))):
                scale = min(.06,dt)*rate/max(1.,math.hypot(*group))
                delta.extend(v*scale for v in group)
            return dict(op="velocity",arm=arm,kind="velocity",preset=speed,delta=delta)


def start(console, port, browser):
    from websockets.legacy.server import serve
    from websockets.exceptions import ConnectionClosed

    async def stream(ws):
        owner = object()
        async def pulse():
            while True:
                await ws.send(str(time.monotonic()))
                await asyncio.sleep(.04)
        clock = asyncio.create_task(pulse())
        try:
            async for raw in ws:
                data = json.loads(raw)
                if data is None:
                    console.velocity.stop(owner)
                else:
                    console.velocity.submit(owner,data)
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            console.velocity.stop(owner)
            await ws.close(4001,str(exc)[:36])
        except ConnectionClosed:
            pass
        finally:
            console.velocity.stop(owner)
            clock.cancel()
            await asyncio.gather(clock,return_exceptions=True)

    async def main():
        async with serve(stream,"127.0.0.1",port,origins=[f"http://{host}:{browser}" for host in ("127.0.0.1","localhost")],
                         compression=None,max_size=512,max_queue=1,ping_interval=3,ping_timeout=3):
            await asyncio.Future()
    threading.Thread(target=asyncio.run,args=(main(),),daemon=True).start()
