"""Entry point.

  Robot (ROS 2):  ros2 run jo_operator operator_server --ros-args -p port:=8080
  Simulator:      python3 -m jo_operator.main --sim --missions /path/to/missions [--port 8080]
"""

from __future__ import annotations

import argparse
import sys

import uvicorn

from .server import create_app


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if '--sim' in argv:
        ap = argparse.ArgumentParser()
        ap.add_argument('--sim', action='store_true')
        ap.add_argument('--missions', default='missions')
        ap.add_argument('--host', default='0.0.0.0')
        ap.add_argument('--port', type=int, default=8080)
        a = ap.parse_args(argv)
        from .sim_backend import SimBackend
        backend = SimBackend(a.missions)
        host, port = a.host, a.port
    else:
        import rclpy
        rclpy.init(args=[sys.argv[0]] + list(argv))
        from .ros_backend import RosBackend
        backend = RosBackend()
        backend.declare_parameter('host', '0.0.0.0')
        backend.declare_parameter('port', 8080)
        host = backend.get_parameter('host').value
        port = int(backend.get_parameter('port').value)

    backend.start()
    try:
        uvicorn.run(create_app(backend), host=host, port=port, log_level='warning')
    finally:
        backend.shutdown()


if __name__ == '__main__':
    main()
