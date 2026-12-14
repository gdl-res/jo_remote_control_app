"""Error and event log of the app (server side and browser side), as JSON lines.

Everything goes to the Python logger 'jo_operator':
  - controller events (state changes, SAFE_STOP reasons, refused commands),
  - server errors (unhandled exceptions in HTTP handlers, uvicorn, ROS callbacks, any thread),
  - browser errors reported by the UI to POST /api/client_log (JS errors, failed requests, lost connection).

Handlers:
  - a rotating file <log_dir>/jo_operator.log (5 MB x 10), one JSON object per line: kept across restarts when
    log_dir is on a mounted folder (jo-zotac: /home/ros/bags/jo_operator_logs);
  - stderr, which ros2 launch prints and writes to its log;
  - optionally a forwarder to the ROS logger (WARNING and above), so errors reach /rosout and the bags.

Read it with:  tail -f jo_operator.log | jq -c   or   grep '"level": "ERROR"' jo_operator.log
"""

from __future__ import annotations

import json
import logging
import logging.handlers
import os
import sys
import threading
import time

log = logging.getLogger('jo_operator')


class JsonFormatter(logging.Formatter):
    def format(self, record: logging.LogRecord) -> str:
        d = {
            't': time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(record.created)) + f'.{int(record.msecs):03d}',
            'level': record.levelname,
            'source': getattr(record, 'source', 'server'),
            'msg': record.getMessage(),
        }
        extra = getattr(record, 'data', None)
        if extra:
            d.update({k: v for k, v in extra.items() if v is not None})
        if record.exc_info:
            d['traceback'] = self.formatException(record.exc_info)
        return json.dumps(d, ensure_ascii=False, default=str)


class RosForwarder(logging.Handler):
    """WARNING+ records to the ROS node's logger (/rosout)."""

    def __init__(self, ros_logger):
        super().__init__(logging.WARNING)
        self.ros = ros_logger

    def emit(self, record: logging.LogRecord) -> None:
        try:
            if getattr(record, 'from_ros', False):
                return
            data = {k: v for k, v in (getattr(record, 'data', None) or {}).items() if v is not None}
            src = data.pop('source', getattr(record, 'source', 'server'))
            msg = f'[{src}] {record.getMessage()}'
            if data:
                msg += ' ' + json.dumps(data, ensure_ascii=False, default=str)
            if record.exc_info and record.exc_info[1] is not None:
                msg += f': {record.exc_info[0].__name__}: {record.exc_info[1]}'
            (self.ros.error if record.levelno >= logging.ERROR else self.ros.warning)(msg)
        except Exception:  # noqa: BLE001 - logging must never raise
            pass


_configured = False


def setup(log_dir: str = '', ros_logger=None) -> str:
    """Configure the 'jo_operator' logger once. Returns the log file path ('' if none)."""
    global _configured
    if _configured:
        return ''
    _configured = True
    log.setLevel(logging.INFO)
    log.propagate = False
    fmt = JsonFormatter()
    err = logging.StreamHandler(sys.stderr)
    err.setLevel(logging.WARNING)
    err.setFormatter(fmt)
    if ros_logger is None:
        log.addHandler(err)
    else:
        log.addHandler(RosForwarder(ros_logger))
    path = ''
    if log_dir:
        try:
            os.makedirs(log_dir, exist_ok=True)
            path = os.path.join(log_dir, 'jo_operator.log')
            fh = logging.handlers.RotatingFileHandler(path, maxBytes=5_000_000, backupCount=10, encoding='utf-8')
            fh.setFormatter(fmt)
            log.addHandler(fh)
            # uvicorn's own errors (startup, protocol errors) into the same file
            logging.getLogger('uvicorn.error').addHandler(fh)
        except OSError as e:
            path = ''
            log.error(f'cannot open the log file in {log_dir}: {e}')

    def excepthook(exc_type, exc, tb):
        log.critical('uncaught exception', exc_info=(exc_type, exc, tb))
        sys.__excepthook__(exc_type, exc, tb)

    def thread_excepthook(args):
        if args.exc_type is SystemExit:
            return
        name = args.thread.name if args.thread else '?'
        log.critical(f'uncaught exception in thread {name}', exc_info=(args.exc_type, args.exc_value,
                                                                       args.exc_traceback))

    sys.excepthook = excepthook
    threading.excepthook = thread_excepthook
    log.info('log started', extra={'data': {'pid': os.getpid(), 'file': path}})
    return path


def event(msg: str, level: int = logging.INFO, **data) -> None:
    log.log(level, msg, extra={'data': data} if data else None)
