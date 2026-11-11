"""HTTP and WebSocket API, plus the static operator UI.

  GET  /                  operator page
  GET  /api/missions      list of mission names
  POST /api/command       {"client_id", "cmd", "args"} -> {"ok", "message"}
  GET  /api/camera.jpg    latest rear-camera frame (404 when there is none)
  WS   /ws?client_id=..   server sends the status 5 times/s; the client sends {"type":"hb"} heartbeats
"""

from __future__ import annotations

import asyncio
import json
import os

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel


def static_dir() -> str:
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'static')
    if os.path.isdir(here):
        return here
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('jo_operator'), 'static')
    except Exception:  # noqa: BLE001
        return here


class Command(BaseModel):
    client_id: str
    cmd: str
    args: dict = {}


def create_app(backend) -> FastAPI:
    app = FastAPI(title='JO Operator')
    ctrl = backend.controller
    sdir = static_dir()
    app.mount('/static', StaticFiles(directory=sdir), name='static')

    @app.get('/')
    def index():
        return FileResponse(os.path.join(sdir, 'index.html'), headers={'Cache-Control': 'no-cache'})

    @app.get('/manifest.json')
    def manifest():
        return FileResponse(os.path.join(sdir, 'manifest.json'))

    @app.get('/api/missions')
    def missions():
        return {'missions': backend.list_missions()}

    @app.post('/api/command')
    def command(c: Command):
        # A sync endpoint runs in a worker thread, so it may block (mission loading calls /fromLL).
        if c.cmd == 'load_mission':
            ok, msg = backend.load_mission(c.client_id, str(c.args.get('name', '')))
        elif c.cmd == 'sim_fault' and getattr(backend, 'is_sim', False):
            backend.set_fault(str(c.args.get('name')), bool(c.args.get('value')))
            ok, msg = True, ''
        else:
            ok, msg = ctrl.command(c.client_id, c.cmd, c.args)
        return JSONResponse({'ok': ok, 'message': msg}, status_code=200 if ok else 409)

    @app.get('/api/camera.jpg')
    def camera():
        data = backend.camera_jpeg()
        if not data:
            return Response(status_code=404)
        return Response(content=data, media_type='image/jpeg', headers={'Cache-Control': 'no-store'})

    @app.websocket('/ws')
    async def ws(websocket: WebSocket, client_id: str):
        await websocket.accept()
        ctrl.heartbeat(client_id)

        async def receiver():
            while True:
                raw = await websocket.receive_text()
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                if msg.get('type') == 'hb':
                    ctrl.heartbeat(client_id)

        recv_task = asyncio.create_task(receiver())
        try:
            while not recv_task.done():
                snap = ctrl.snapshot(client_id)
                snap['sim'] = getattr(backend, 'is_sim', False)
                snap['camera'] = backend.camera_jpeg() is not None
                await websocket.send_text(json.dumps(snap))
                await asyncio.sleep(0.2)
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            recv_task.cancel()
            # Fail-safe: a closed socket counts as lost communication immediately.
            ctrl.disconnect(client_id)

    return app
