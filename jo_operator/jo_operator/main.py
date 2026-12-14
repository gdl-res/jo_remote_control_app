"""Entry point.

  Robot (ROS 2):  ros2 run jo_operator operator_server --ros-args -p port:=8080
  Simulator:      python3 -m jo_operator.main --sim --missions /path/to/missions [--port 8080]
"""

from __future__ import annotations

import argparse
import sys

import uvicorn

from . import logs
from .server import create_app


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if '--sim' in argv:
        ap = argparse.ArgumentParser()
        ap.add_argument('--sim', action='store_true')
        ap.add_argument('--missions', default='missions')
        ap.add_argument('--host', default='0.0.0.0')
        ap.add_argument('--port', type=int, default=8080)
        ap.add_argument('--log-dir', default='', help='folder for jo_operator.log (default: stderr only)')
        a = ap.parse_args(argv)
        logs.setup(a.log_dir)
        from .sim_backend import SimBackend
        backend = SimBackend(a.missions)
        host, port = a.host, a.port
    else:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        # uvicorn owns SIGINT/SIGTERM: it stops the web server, then backend.shutdown() below stops the robot and
        # shuts ROS down in order. With rclpy's own handler too, ROS was torn down under the running app (3.5 s to
        # exit, then "terminate called without an active exception" and a core dump).
        rclpy.init(args=[sys.argv[0]] + list(argv), signal_handler_options=SignalHandlerOptions.NO)
        from .ros_backend import RosBackend
        backend = RosBackend()
        backend.declare_parameter('host', '0.0.0.0')
        backend.declare_parameter('port', 8080)
        host = backend.get_parameter('host').value
        port = int(backend.get_parameter('port').value)

    backend.start()
    app = create_app(backend)

    # Runs inside uvicorn's graceful shutdown, for SIGINT and SIGTERM alike (uvicorn re-raises the signal after its
    # shutdown, so after a SIGTERM the `finally` below never runs): cancel the goal, zero velocity, ROS down.
    @app.on_event('shutdown')
    def _stop_backend():
        logs.event('shutting down')
        backend.shutdown()

    try:
        uvicorn.run(app, host=host, port=port, log_level='warning')
    except BaseException as e:
        if not isinstance(e, KeyboardInterrupt):
            logs.log.critical(f'web server stopped: {e!r}', exc_info=not isinstance(e, SystemExit))
        raise
    finally:
        backend.shutdown()  # no-op if the shutdown handler already ran


if __name__ == '__main__':
    main()
