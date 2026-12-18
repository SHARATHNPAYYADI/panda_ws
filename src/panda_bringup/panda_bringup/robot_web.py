"""
A web page for talking to the robot, with a live view from the overhead camera.

    ros2 run panda_bringup robot_web        # then open http://localhost:8080

It only listens on this computer: whoever can open the page can move the arm and use
your Claude plan.
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import tempfile
import threading
from urllib.parse import parse_qs, urlparse

import cv2
from cv_bridge import CvBridge
from panda_bringup.robot_agent import describe, send, start_claude
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PORT = int(os.environ.get('ROBOT_WEB_PORT', '8080'))
PAGE = os.path.join(os.path.dirname(__file__), 'web', 'index.html')


class Chat:
    """The conversation so far, and the Claude session that is holding it."""

    def __init__(self, folder):
        self.folder = folder
        self.lock = threading.Lock()
        self.messages = []
        self.claude = None
        self.busy = False

    def add(self, kind, text):
        with self.lock:
            self.messages.append({'kind': kind, 'text': text})

    def state(self, since):
        with self.lock:
            return {'messages': self.messages[since:], 'busy': self.busy}

    def submit(self, request):
        """Start on a request. False if the robot is still busy with the last one."""
        with self.lock:
            if self.busy:
                return False
            self.busy = True
        self.add('user', request)
        threading.Thread(target=self.run, args=(request,), daemon=True).start()
        return True

    def run(self, request):
        try:
            if self.claude is None or self.claude.poll() is not None:
                self.claude = start_claude(self.folder)
            claude = self.claude
            send(claude, request)
            for line in claude.stdout:
                event = json.loads(line)
                for kind, text in describe(event):
                    self.add(kind, text)
                if event.get('type') == 'result':
                    break
            else:
                self.add('error', 'The Claude session ended. The next request starts a new one.')
        except (OSError, ValueError) as error:
            self.add('error', str(error))
        finally:
            with self.lock:
                self.busy = False

    def stop(self):
        """End the session, so that no further moves are made."""
        if self.claude is not None and self.claude.poll() is None:
            self.claude.terminate()
            self.add('error', 'Stopped. A move already under way still finishes. If a cube '
                              'is left in the gripper, relaunch the simulation.')


class Camera(Node):
    """Keeps the latest annotated camera image as a JPEG."""

    def __init__(self):
        super().__init__('robot_web')
        self.bridge = CvBridge()
        self.jpeg = None
        self.stamp = None
        self.create_subscription(Image, 'cube_detections', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        ok, data = cv2.imencode('.jpg', self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'))
        if ok:
            self.jpeg = data.tobytes()
            self.stamp = self.get_clock().now()

    def latest(self):
        """Return the image, or None if the camera has gone quiet."""
        if self.stamp is None or (self.get_clock().now() - self.stamp).nanoseconds > 3e9:
            return None
        return self.jpeg


def make_handler(chat, camera):
    local_hosts = {f'localhost:{PORT}', f'127.0.0.1:{PORT}'}

    class Handler(BaseHTTPRequestHandler):

        def reply(self, status, body=b'', content_type='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.headers.get('Host') not in local_hosts:
                return self.reply(403)
            url = urlparse(self.path)
            if url.path == '/':
                with open(PAGE, 'rb') as page:
                    return self.reply(200, page.read(), 'text/html; charset=utf-8')
            if url.path == '/state':
                since = parse_qs(url.query).get('since', ['0'])[0]
                return self.reply(200, chat.state(int(since) if since.isdigit() else 0))
            if url.path == '/camera.jpg':
                image = camera.latest()
                return self.reply(200, image, 'image/jpeg') if image else self.reply(503)
            return self.reply(404)

        def do_POST(self):
            # Refuse requests that some other web page in the browser could send here
            origin = self.headers.get('Origin')
            if (self.headers.get('Host') not in local_hosts
                    or (origin and urlparse(origin).netloc not in local_hosts)
                    or self.headers.get('Content-Type') != 'application/json'):
                return self.reply(403)
            if self.path == '/stop':
                chat.stop()
                return self.reply(200, {})
            if self.path != '/command':
                return self.reply(404)
            try:
                length = int(self.headers.get('Content-Length', 0))
                text = str(json.loads(self.rfile.read(min(length, 10000)))['text']).strip()
            except (ValueError, KeyError, TypeError):
                return self.reply(400)
            if not text:
                return self.reply(400)
            return self.reply(200 if chat.submit(text) else 409, {})

        def log_message(self, *args):
            pass  # the page polls several times a second

    return Handler


def main(args=None):
    rclpy.init(args=args)
    camera = Camera()
    threading.Thread(target=rclpy.spin, args=(camera,), daemon=True).start()
    with tempfile.TemporaryDirectory() as folder:
        chat = Chat(folder)
        server = ThreadingHTTPServer(('127.0.0.1', PORT), make_handler(chat, camera))
        print(f'Open http://localhost:{PORT} (Ctrl+C to quit)', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            chat.stop()
            server.server_close()


if __name__ == '__main__':
    main()
