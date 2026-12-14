"""HTTP and WebSocket API, plus the static operator UI.

  GET  /                  operator page
  GET  /api/missions      list of mission names
  POST /api/command       {"client_id", "cmd", "args"} -> {"ok", "message"}
  GET  /api/camera.jpg    latest rear-camera frame (404 when there is none)
  POST /api/client_log    {"client_id", "level", "message", ...} errors seen by the browser -> the app's log
  WS   /ws?client_id=..   server sends the status 5 times/s; the client sends {"type":"hb"} heartbeats
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import time
from typing import Optional

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from . import logs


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


class ClientLog(BaseModel):
    client_id: str = '?'
    level: str = 'error'          # error | warning | info
    message: str = ''
    kind: str = ''                # js_error, promise, http, ws, ...
    stack: str = ''
    url: str = ''
    t: str = ''                   # the browser's time (entries buffered while offline arrive late)
    state: str = ''               # the app state the browser was showing


CLIENT_LOG_LEVELS = {'error': logging.ERROR, 'warning': logging.WARNING, 'info': logging.INFO}
CLIENT_LOG_MAX_PER_MIN = 30


def create_app(backend) -> FastAPI:
    app = FastAPI(title='JO Operator')
    ctrl = backend.controller
    sdir = static_dir()
    app.mount('/static', StaticFiles(directory=sdir), name='static')
    client_log_budget: dict = {}  # client_id -> [window start, count]

    @app.middleware('http')
    async def log_errors(request: Request, call_next):
        try:
            response = await call_next(request)
        except Exception:
            logs.log.exception(f'{request.method} {request.url.path} failed',
                               extra={'data': {'source': 'server', 'client': request.client and request.client.host}})
            return JSONResponse({'ok': False, 'message': 'Errore interno del robot (registrato)'}, status_code=500)
        if response.status_code >= 500:
            logs.event(f'{request.method} {request.url.path} -> {response.status_code}', logging.ERROR,
                       source='server')
        return response

    @app.post('/api/client_log')
    def client_log(entry: ClientLog, request: Request):
        now = time.monotonic()
        win = client_log_budget.setdefault(entry.client_id[:64], [now, 0])
        if now - win[0] > 60.0:
            win[0], win[1] = now, 0
        win[1] += 1
        if win[1] > CLIENT_LOG_MAX_PER_MIN:
            if win[1] == CLIENT_LOG_MAX_PER_MIN + 1:
                logs.event('client log: rate limit reached, dropping entries for 1 min', logging.WARNING,
                           source='browser', client=entry.client_id[:64])
            return {'ok': False}
        logs.event(entry.message[:2000], CLIENT_LOG_LEVELS.get(entry.level, logging.ERROR), source='browser',
                   client=entry.client_id[:64], kind=entry.kind[:40], stack=entry.stack[:4000] or None,
                   url=entry.url[:300] or None, client_time=entry.t[:40] or None, ui_state=entry.state[:40] or None,
                   ip=request.client.host if request.client else None,
                   user_agent=request.headers.get('user-agent', '')[:200])
        return {'ok': True}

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
        logs.event('websocket connected', source='server', client=client_id,
                   ip=websocket.client.host if websocket.client else None)
        close_reason: Optional[str] = None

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
                snap['camera'] = backend.camera_available()
                await websocket.send_text(json.dumps(snap))
                await asyncio.sleep(0.2)
        except (WebSocketDisconnect, RuntimeError) as e:
            close_reason = type(e).__name__
        except Exception as e:  # noqa: BLE001 - logged, then the socket is closed like any other failure
            close_reason = type(e).__name__
            logs.log.exception('websocket loop failed', extra={'data': {'source': 'server', 'client': client_id}})
        finally:
            if close_reason is None and recv_task.done() and not recv_task.cancelled():
                exc = recv_task.exception()  # the receiver ends when the browser goes away
                close_reason = type(exc).__name__ if exc else 'closed'
            recv_task.cancel()
            logs.event('websocket closed', source='server', client=client_id, reason=close_reason or 'closed',
                       had_control=client_id == ctrl.controller_id)
            # Fail-safe: a closed socket counts as lost communication immediately.
            ctrl.disconnect(client_id)

    return app
