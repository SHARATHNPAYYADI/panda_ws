"""
A web page for talking to the robot, with live camera views and the arm's state.

    ros2 run panda_bringup robot_web        # then open http://localhost:8080

It only listens on this computer: whoever can open the page can move the arm and use
your Claude plan.
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import tempfile
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
from cv_bridge import CvBridge
from rosgraph_msgs.msg import Clock
from panda_bringup.robot_agent import describe, send, start_claude
import rclpy
import rclpy.time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from tf2_ros import Buffer, TransformException, TransformListener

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


# The views the page can show: name -> image topic
VIEWS = {
    'front': '/front/camera/image_raw',
    'overhead': 'cube_detections',  # the overhead camera with the detected cubes boxed
}


ARM_JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
FINGER_JOINTS = ['panda_finger_joint1', 'panda_finger_joint2']


class Camera(Node):
    """Keeps the latest image of each view and the state of the arm, for the page."""

    def __init__(self):
        super().__init__('robot_web')
        self.bridge = CvBridge()
        self.latest_image = {}
        for view, topic in VIEWS.items():
            self.create_subscription(
                Image, topic, lambda msg, view=view: self.on_image(view, msg),
                qos_profile_sensor_data)

        self.joints = {}
        self.joints_time = None
        self.moving_until = 0.0
        self.last_arm = None
        self.sim_time = 0.0
        self.last_clock = None
        self.rtf = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(
            JointState, 'joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Clock, 'clock', self.on_clock, qos_profile_sensor_data)
        self.create_timer(0.5, self.tick)

    def on_image(self, view, msg):
        self.latest_image[view] = (msg, self.get_clock().now())

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        self.joints_time = self.get_clock().now()

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def tick(self):
        """Every half second: how fast the simulation runs, and whether the arm is moving."""
        wall = time.monotonic()
        if self.last_clock is not None and wall > self.last_clock[0]:
            self.rtf = (self.sim_time - self.last_clock[1]) / (wall - self.last_clock[0])
        self.last_clock = (wall, self.sim_time)
        arm = [self.joints.get(name) for name in ARM_JOINTS]
        if None not in arm:
            if self.last_arm and max(abs(a - b) for a, b in zip(arm, self.last_arm)) > 0.002:
                self.moving_until = wall + 0.6
            self.last_arm = arm

    def jpeg(self, view):
        """Return the view as a JPEG, or None if its camera has gone quiet."""
        latest = self.latest_image.get(view)
        if latest is None or (self.get_clock().now() - latest[1]).nanoseconds > 3e9:
            return None
        ok, data = cv2.imencode(
            '.jpg', self.bridge.imgmsg_to_cv2(latest[0], desired_encoding='bgr8'))
        return data.tobytes() if ok else None

    def telemetry(self):
        """Joint angles (rad), hand position, gripper opening (mm) and so on."""
        now = self.get_clock().now()
        live = self.joints_time is not None and (now - self.joints_time).nanoseconds < 3e9
        hand = None
        if live:
            try:
                t = self.tf.lookup_transform('world', 'panda_link8', rclpy.time.Time()).transform
                hand = [t.translation.x, t.translation.y, t.translation.z]
            except TransformException:
                pass
        fingers = [self.joints.get(name) for name in FINGER_JOINTS]
        return {
            'connected': live,
            'joints': [self.joints.get(name) for name in ARM_JOINTS] if live else None,
            'hand': hand,
            'gripper_mm': sum(fingers) * 1000 if live and None not in fingers else None,
            'moving': time.monotonic() < self.moving_until,
            'rtf': self.rtf if live else None,
        }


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
            if url.path == '/telemetry':
                return self.reply(200, camera.telemetry())
            if url.path == '/camera.jpg':
                image = camera.jpeg(parse_qs(url.query).get('view', [''])[0])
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
