"""Loopback adapter for the running Isaac joystick service. Never generate motion."""
import asyncio
from collections import deque
import json
import os
import time

from teleop import TTL

# Separate transport age from the simulator's dead-man timer. Cap the total
# lifetime from issuance of the browser challenge, even for slow links.
MAX_RTT = .320
MAX_LIFE = .420


class Challenges:
    def __init__(self):
        self.sent = deque(maxlen=16)
        self.last = 0.
        self.barrier = 0.

    def issue(self, stamp):
        self.sent.append(stamp)

    def stop(self, now):
        self.barrier = now

    def accept(self, packet, now):
        stamp = packet['stamp']
        if stamp not in self.sent or not 0 <= now-stamp < MAX_RTT:
            raise ValueError('网络延迟过高，请松开后重试')
        if stamp <= max(self.barrier,self.last):
            return None
        self.last = stamp
        # Both services run on the same monotonic clock. Use only a real
        # upstream pulse, never a future timestamp or a client supplied time.
        local = next(t for t in reversed(self.sent) if t <= stamp+MAX_LIFE-TTL)
        if now-local >= TTL:
            raise ValueError('遥控通道延迟过高，请松开后重试')
        return dict(packet,stamp=local)


async def bridge(client, upstream):
    challenges=Challenges()

    async def pulses():
        while True:
            raw=await upstream.recv()
            challenges.issue(float(raw))
            await client.send(raw)

    async def commands():
        async for raw in client:
            packet=json.loads(raw)
            if packet is None:
                challenges.stop(time.monotonic())
                await upstream.send('null')
                continue
            command=challenges.accept(packet,time.monotonic())
            if command is not None:
                await upstream.send(json.dumps(command))

    tasks=[asyncio.create_task(f()) for f in (pulses,commands)]
    try:
        done,_=await asyncio.wait(tasks,return_when=asyncio.FIRST_COMPLETED)
        for t in done:
            t.result()
    finally:
        for t in tasks:
            t.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
        if not upstream.closed:
            await upstream.send('null')


async def main():
    from websockets.legacy.client import connect
    from websockets.legacy.server import serve
    from websockets.exceptions import ConnectionClosed
    origin="http://127.0.0.1:"+os.getenv("BROWSER_PORT","8791")
    url="ws://127.0.0.1:"+os.getenv("STICK_PORT","8793")+"/stick"

    async def handle(ws):
        try:
            async with connect(url,origin=origin,compression=None,open_timeout=3,close_timeout=.5) as remote:
                await bridge(ws,remote)
        except (ValueError, TypeError, KeyError) as exc:
            await ws.close(4001,str(exc)[:36])
        except ConnectionClosed as exc:
            if not ws.closed:
                await ws.close(4001,exc.reason or '遥控通道断开，请松开后重试')
        except (OSError,asyncio.TimeoutError):
            await ws.close(1013,'遥控服务暂不可用')

    async with serve(handle,'127.0.0.1',int(os.getenv('BRIDGE_PORT','8794')),
                     origins=[origin],max_size=512,max_queue=1,compression=None,
                     ping_interval=3,ping_timeout=3):
        await asyncio.Future()


if __name__=='__main__':
    asyncio.run(main())
