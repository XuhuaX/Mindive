"""Read-only, latest-frame RGB previews over a separate SSH connection."""
import asyncio
import io
import os
import json
from urllib.parse import quote

from PIL import Image
from websockets.legacy.server import serve
from websockets.exceptions import ConnectionClosed
from relay import request


def preview(name,revision,full):
    code, _, data = request('/frame/' + quote(name, safe='')+'?v='+str(revision))
    if code != 200:
        raise OSError('missing frame')
    if full:
        return data
    with Image.open(io.BytesIO(data)) as image:
        image.thumbnail((448, 336))
        buffer = io.BytesIO()
        image.save(buffer, 'JPEG', quality=64)
        return buffer.getvalue()


async def stream(ws):
    revision = -1
    try:
        while not ws.closed:
            code, _, raw = await asyncio.to_thread(request, '/api/status')
            state = json.loads(raw)
            names = [n for n in ('cam_head','side','cam_left_wrist','cam_right_wrist') if n in state['cameras']]
            if code == 200 and names and revision != state['revision']:
                revision = state['revision']
                frames = await asyncio.gather(*(asyncio.to_thread(preview, name, revision, ws.path.startswith('/route')) for name in names))
                depths=[]
                if ws.path=='/route-depth':
                    results=await asyncio.gather(*(asyncio.to_thread(request,f'/depth/{name}?v={revision}') for name in names))
                    depths=[data if code==200 else b'' for code,_,data in results]
                header = json.dumps([revision,names,list(map(len,frames)),list(map(len,depths))]).encode()
                await ws.send(header + b'\n' + b''.join(frames+depths))
                # Only one batch in flight. Skip intervening frames on slow links.
                if await asyncio.wait_for(ws.recv(), 5) != 'next':
                    return
            else:
                await asyncio.sleep(.035)
    except (OSError, ValueError, KeyError, ConnectionClosed, asyncio.TimeoutError):
        return


async def main():
    async with serve(stream, '127.0.0.1', int(os.getenv('VIDEO_PORT',8772)), compression=None, max_size=32,
                     origins=[f"http://127.0.0.1:{os.getenv('BROWSER_PORT',8771)}"], ping_interval=5, ping_timeout=5):
        await asyncio.Future()


if __name__ == '__main__':
    asyncio.run(main())
