#!/usr/bin/env python3
"""Serve the physical robot UI and gateways without drone simulator dependencies."""
import argparse
import signal
import sys
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from prototype_server import Handler
from robot_control.camera_gateway import CameraManager, with_camera_routes
from robot_control.navigation_gateway import NavigationManager, with_navigation_routes
from robot_control.speech_gateway import SpeechManager, with_speech_routes
from robot_control.search_gateway import SearchManager, with_search_routes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8100)
    args = parser.parse_args()
    cameras = CameraManager()
    navigation = NavigationManager()
    speech = SpeechManager()
    search = SearchManager(navigation,speech)
    handler = with_search_routes(with_speech_routes(with_navigation_routes(
        with_camera_routes(Handler, cameras), navigation), speech), search)
    server = None
    try:
        try:
            server = ThreadingHTTPServer((args.host, args.port), handler)
        except OSError as error:
            raise SystemExit(f'Cannot bind {args.host}:{args.port}: {error}. '
                             'Stop the older gateway or select another port.') from None
        def stop(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        print(f'RosOrin UI: http://{args.host}:{args.port}/'
              'accountable_drone_agent_ros2_v3.html?robot=rosorin', flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.server_close()
        search.close()
        speech.close()
        navigation.close()
        cameras.close()


if __name__ == '__main__':
    main()
