#!/usr/bin/env python3
"""Serve the sequence-builder page and publish its score on /sequence.

    python3 web/server.py          # then open http://localhost:8000

Without a sourced ROS 2 environment the page still previews audio.
Listens on this computer only: anyone who can reach it can move the arm.
"""
import json
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PORT = 8000
BUTTONS = {1, 2, 4, 5, 6, 8}

try:
    import rclpy
    from std_msgs.msg import String
except ImportError:
    rclpy = None

publisher = None
lock = threading.Lock()


def check(score):
    """Raise ValueError unless this is a sensible score. `play` validates again."""
    def number(v, low, high):
        return type(v) in (int, float) and low <= v <= high

    if not isinstance(score, dict) or set(score) != {'bpm', 'notes'}:
        raise ValueError('expected {"bpm": ..., "notes": [...]}')
    if not number(score['bpm'], 20, 720):
        raise ValueError('bpm out of range')
    notes = score['notes']
    if not isinstance(notes, list) or not 1 <= len(notes) <= 64:
        raise ValueError('need 1-64 notes')
    for note in notes:
        if (not isinstance(note, list) or len(note) != 2 or type(note[0]) is not int
                or note[0] not in BUTTONS or not number(note[1], 1, 600)):
            raise ValueError(f'bad note {note!r}')


class Handler(SimpleHTTPRequestHandler):
    def reply(self, code, data):
        body = json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def local(self):
        """Reject requests addressed to any other host name (DNS rebinding)."""
        return self.headers.get('Host') in (f'localhost:{PORT}', f'127.0.0.1:{PORT}')

    def do_GET(self):
        if not self.local():
            return self.reply(403, {'error': 'open http://localhost:8000'})
        if self.path == '/status':
            with lock:
                listeners = publisher.get_subscription_count() if publisher else 0
            return self.reply(200, {'ros': publisher is not None, 'listeners': listeners})
        super().do_GET()

    def do_POST(self):
        # Requiring a JSON content type stops other websites from posting here.
        if (not self.local() or self.path != '/send'
                or self.headers.get('Content-Type') != 'application/json'):
            return self.reply(403, {'error': 'forbidden'})
        try:
            length = int(self.headers.get('Content-Length', 0))
            if not 0 < length <= 10000:
                raise ValueError('bad request size')
            score = json.loads(self.rfile.read(length))
            check(score)
        except ValueError as exc:
            return self.reply(400, {'error': str(exc)})
        with lock:
            if publisher is None or publisher.get_subscription_count() == 0:
                return self.reply(503, {'error': 'nothing is listening on /sequence'})
            publisher.publish(String(data=json.dumps(score)))
        self.reply(200, {'sent': True})

    def log_message(self, fmt, *args):
        if self.command == 'POST':  # keep status polling out of the terminal
            super().log_message(fmt, *args)


def main():
    global publisher
    if rclpy:
        rclpy.init()
        node = rclpy.create_node('sequence_web')
        publisher = node.create_publisher(String, '/sequence', 10)
    else:
        print('ROS 2 not found: preview only.')
    handler = partial(Handler, directory=str(Path(__file__).resolve().parent))
    with ThreadingHTTPServer(('127.0.0.1', PORT), handler) as server:
        print(f'Open http://localhost:{PORT}')
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
