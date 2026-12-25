#!/usr/bin/env python3
"""Web page that drives the robot between AprilTags.

Run:   apriltag-env/bin/python3 app.py      then open http://<pi-ip>:5000

The Pi plans the route. The Mega (robot_drive.ino) only gets simple moves:
"T <deg>" to turn and "M <cm>" to drive.
"""
import glob
import os
import threading
import time
from collections import deque

import cv2
import serial
from flask import Flask, Response, jsonify, render_template, request

import dance
import floor_camera

app = Flask(__name__)

# Same map as generate_apriltags.py. Row 0 is the top of the map.
NODES = {
    0: {'col': 1, 'row': 4},
    1: {'col': 1, 'row': 3},
    2: {'col': 2, 'row': 3},
    3: {'col': 2, 'row': 2},
    4: {'col': 2, 'row': 1},
    5: {'col': 1, 'row': 1},
    6: {'col': 1, 'row': 0},
    7: {'col': 0, 'row': 0},
}
EDGES = [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6), (6, 7)]

# Direction on the map in degrees, clockwise, 0 = up
HEADINGS = {(0, -1): 0, (1, 0): 90, (0, 1): 180, (-1, 0): 270}

DEFAULT_SPACING_CM = 60     # tag centre to tag centre
BAUD = 115200
MAX_BEARING = 20            # ignore camera results further off than this (degrees)
MAX_DISTANCE_ERROR = 0.35   # ... or this far from the expected spacing (fraction)
MAX_MISSES = 2              # stop after this many tags in a row are not seen
PAGE_TIMEOUT = 5            # stop if no phone has talked to us for this long


def plan_route(start, goal):
    """Shortest list of tags from start to goal, both included."""
    previous = {start: None}
    queue = deque([start])
    while queue:
        tag = queue.popleft()
        if tag == goal:
            path = []
            while tag is not None:
                path.append(tag)
                tag = previous[tag]
            return path[::-1]
        for a, b in EDGES:
            for here, there in ((a, b), (b, a)):
                if here == tag and there not in previous:
                    previous[there] = tag
                    queue.append(there)
    return None


def edge_heading(a, b):
    return HEADINGS[(NODES[b]['col'] - NODES[a]['col'], NODES[b]['row'] - NODES[a]['row'])]


def shortest_turn(current, wanted):
    """-90, 0, 90 or 180. Positive = right."""
    turn = (wanted - current) % 360
    return turn - 360 if turn > 180 else turn


class Stopped(Exception):
    pass


class Mega:
    """Serial link to the Arduino. stop() works while a move is running."""

    def __init__(self):
        self.ser = None
        self.lock = threading.Lock()     # protects writes and the cancel flag
        self.cancel = False

    @staticmethod
    def find_port():
        ports = [os.environ.get('SWARMLY_PORT')] if os.environ.get('SWARMLY_PORT') else (
            glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        return ports[0] if ports else None

    def connect(self):
        if self.ser:
            return
        port = self.find_port()
        if not port:
            raise RuntimeError('Arduino not found. Check the USB cable.')
        ser = serial.Serial(port, BAUD, timeout=0.2, write_timeout=1)
        # Opening the port restarts the Mega; it says READY after the gyro check
        deadline = time.monotonic() + 9
        while time.monotonic() < deadline:
            if ser.readline().startswith(b'READY'):
                self.ser = ser
                return
        ser.close()
        raise RuntimeError('Arduino is not answering. Is robot_drive loaded?')

    def drop(self):
        ser, self.ser = self.ser, None
        if ser:
            ser.close()

    def command(self, text, timeout):
        """Send one move and wait for its answer."""
        with self.lock:
            if self.cancel:
                raise Stopped()
            self.ser.reset_input_buffer()
            self.ser.write(text.encode() + b'\n')
        deadline = time.monotonic() + timeout
        buf = b''
        while time.monotonic() < deadline:
            buf += self.ser.readline()
            if not buf.endswith(b'\n'):
                continue
            reply, buf = buf.decode(errors='replace').strip(), b''
            if self.cancel:
                raise Stopped()
            if reply == 'OK stopped':    # late answer to an earlier stop
                continue
            if reply.startswith('READY'):
                raise RuntimeError('Arduino restarted. Check power and cables.')
            if reply.startswith('OK'):
                return reply
            if reply.startswith('ERR'):
                raise RuntimeError(explain(reply))
        raise RuntimeError('Arduino did not answer.')

    def stop(self):
        with self.lock:
            self.cancel = True
            if self.ser:
                self.ser.write(b'S\n')


def explain(reply):
    reason = (reply.split() + ['', ''])[1]
    return {
        'obstacle': 'Something is in the way.',
        'stall': 'A wheel is not turning. Is the motor battery connected?',
        'gyro': 'Gyro problem, or the wheels are slipping.',
        'heading': 'The bot was knocked off course.',
        'timeout': 'The move took too long.',
    }.get(reason, f'Arduino said: {reply}')


class Eyes:
    """Looks for the next tag, and makes the live picture. Opens the camera on first use."""

    def __init__(self):
        self.camera = None
        self.mount = floor_camera.load_mount()
        self.aimed = False
        self.lock = threading.Lock()         # opening and closing the camera
        self.live_lock = threading.Lock()    # one live picture at a time
        self.live_detector = None            # the main detector must not be shared between threads
        self.jpeg, self.jpeg_time = None, 0

    def open(self):
        with self.lock:
            if not self.camera:
                self.camera = floor_camera.FloorCamera()
            return self.camera

    def drop(self, camera):
        with self.lock:
            if self.camera is camera:
                self.camera = None
                camera.close()

    def live(self):
        """Newest picture as JPEG, with the tags marked. Viewers share the same picture."""
        with self.live_lock:
            if time.monotonic() - self.jpeg_time < 0.08:
                return self.jpeg
            camera = self.open()
            try:
                frame, _ = camera.next_frame(self.jpeg_time)
            except RuntimeError:
                self.drop(camera)
                raise
            if not self.live_detector:
                self.live_detector = floor_camera.Detector(families='tag36h11', nthreads=2, quad_decimate=2.0)
            frame = frame.copy()
            for t in self.live_detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)):
                if t.tag_id not in NODES or t.hamming > 1 or t.decision_margin < 20:
                    continue
                label = f'TAG {t.tag_id}'
                if self.mount and self.aimed:
                    try:
                        label += f'  {floor_camera.locate(t.corners, self.mount)[0]:.0f} cm'
                    except ValueError:
                        pass
                cv2.polylines(frame, [t.corners.astype(int).reshape(-1, 1, 2)], True, (0, 255, 0), 3)
                x = max(5, min(430, int(t.corners[:, 0].min())))
                y = max(28, int(t.corners[:, 1].min()) - 12)
                for colour, width in ((0, 0, 0), 6), ((0, 255, 0), 2):
                    cv2.putText(frame, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.9, colour, width)
            self.jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            self.jpeg_time = time.monotonic()
            return self.jpeg

    def find(self, tag, spacing):
        """(distance cm, bearing deg) to the tag, or None if there is no usable view."""
        if not self.aimed:
            self.mount = floor_camera.load_mount()
            floor_camera.Servos().look(self.mount['pan_us'], self.mount['tilt_us'])
            self.aimed = True
        camera = self.open()
        try:
            corners = camera.corners(tag)
        except RuntimeError:
            self.drop(camera)
            raise
        if corners is None:
            return None
        distance, bearing = floor_camera.locate(corners, self.mount)
        print(f'camera: tag {tag} at {distance:.1f} cm, {bearing:+.1f} deg', flush=True)
        if abs(bearing) > MAX_BEARING or abs(distance - spacing) > MAX_DISTANCE_ERROR * spacing:
            return None
        return distance, bearing


eyes = Eyes()
mega = Mega()
state_lock = threading.Lock()
last_seen = time.monotonic()
state = {
    'running': False,
    'message': 'Tell me where the bot is, then pick a destination.',
    'error': False,
    'tag': None,            # None = position unknown
    'heading': 0,
    'route': [],
    'next': None,
    'log': [],              # what the camera saw on this trip
    'spacing': DEFAULT_SPACING_CM,
    'camera': floor_camera.load_mount() is not None,     # correct the path using the tags
}


def update(**changes):
    with state_lock:
        state.update(changes)


def note(text):
    print(time.strftime('%H:%M:%S'), text, flush=True)
    with state_lock:
        state['log'] = state['log'] + [text]


def drive_route(route, heading, spacing, use_camera):
    """Runs in its own thread."""
    try:
        mega.connect()
        misses = 0
        for here, there in zip(route, route[1:]):
            wanted = edge_heading(here, there)
            update(next=there, message=f'Driving to tag {there}...')
            turn = shortest_turn(heading, wanted)
            if turn:
                mega.command(f'T {turn}', 15)
                heading = wanted
                update(heading=heading)
            distance = spacing
            if use_camera:
                view = eyes.find(there, spacing)
                if view:
                    misses = 0
                    distance, bearing = view
                    update(message=f'Driving to tag {there} (seen, {distance:.0f} cm away)...')
                    side = 'right' if bearing > 0 else 'left'
                    note(f'Tag {there} SEEN: {distance:.1f} cm away, {abs(bearing):.1f} deg to the {side}'
                         + (', correcting' if abs(bearing) >= 1 else ', already lined up'))
                    if abs(bearing) >= 1:
                        mega.command(f'T {bearing:.1f}', 15)
                else:
                    misses += 1
                    note(f'Tag {there} NOT seen')
                    if misses >= MAX_MISSES:
                        raise RuntimeError(f'I cannot see tag {there}.')
                    update(message=f'Tag {there} not seen, driving by wheels only...')
            mega.command(f'M {round(distance, 1):g}', 5 + distance * 0.25)
            update(tag=there)
        update(message=f'Arrived at tag {route[-1]}!', error=False)
    except Stopped:
        update(tag=None, message='Stopped. Put the bot on a tag and set its position again.')
    except Exception as e:                # any failure: stop, and forget the position
        try:
            mega.stop()
        except Exception:
            pass
        if isinstance(e, (serial.SerialException, OSError)):
            mega.drop()
            e = 'Lost the connection to the Arduino.'
        update(tag=None, error=True, message=f'{e} Put the bot on a tag and set its position again.')
    finally:
        update(running=False, next=None, route=[])


def do_dance(bpm, start, style):
    """Runs in its own thread."""
    try:
        dance.perform(mega, bpm, start, style)
        update(message='Tack! Thank you for dancing with me!')
    except Stopped:
        update(message='Dance stopped.')
    except Exception as e:
        try:
            mega.stop()
        except Exception:
            pass
        if isinstance(e, (serial.SerialException, OSError)):
            mega.drop()
            e = 'Lost the connection to the Arduino or servos.'
        update(error=True, message=f'Dance ended: {e}')
    finally:
        eyes.aimed = False                # point the camera at the floor again before driving
        update(running=False, tag=None)


def watchdog():
    """The STOP button only works while the phone is connected, so stop without it."""
    while True:
        time.sleep(0.5)
        if state['running'] and time.monotonic() - last_seen > PAGE_TIMEOUT and not mega.cancel:
            try:
                mega.stop()
            except Exception:
                mega.cancel = True


def fail(message, code=400):
    return jsonify(error=message), code


def body_number(name, kind=int):
    data = request.get_json(silent=True)
    value = data.get(name) if isinstance(data, dict) else None
    return kind(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


@app.route('/')
def index():
    return render_template('map.html', nodes=NODES, edges=EDGES)


@app.route('/live.jpg')
def live():
    try:
        return Response(eyes.live(), mimetype='image/jpeg', headers={'Cache-Control': 'no-store'})
    except Exception as e:
        print('live picture:', e, flush=True)
        return fail('No picture from the camera', 503)


@app.route('/status')
def status():
    global last_seen
    last_seen = time.monotonic()
    with state_lock:
        return jsonify(state)


@app.post('/position')
def position():
    tag, heading = body_number('tag'), body_number('heading')
    if tag not in NODES or heading not in HEADINGS.values():
        return fail('Invalid position')
    with state_lock:
        if state['running']:
            return fail('The bot is driving', 409)
        state.update(tag=tag, heading=heading, error=False,
                     message=f'Bot is at tag {tag}. Pick a destination.')
    return jsonify(ok=True)


@app.post('/spacing')
def spacing():
    cm = body_number('cm', float)
    if cm is None or not 10 <= cm <= 200:
        return fail('Spacing must be 10 to 200 cm')
    with state_lock:
        if state['running']:
            return fail('The bot is driving', 409)
        state['spacing'] = cm
    return jsonify(ok=True)


@app.post('/camera')
def camera():
    data = request.get_json(silent=True)
    on = data.get('on') if isinstance(data, dict) else None
    if not isinstance(on, bool):
        return fail('Invalid setting')
    if on and floor_camera.load_mount() is None:
        return fail('Calibrate the camera first')
    with state_lock:
        if state['running']:
            return fail('The bot is driving', 409)
        state['camera'] = on
    return jsonify(ok=True)


@app.post('/navigate')
def navigate():
    global last_seen
    goal = body_number('tag')
    if goal not in NODES:
        return fail('Invalid tag')
    with state_lock:
        if state['running']:
            return fail('The bot is already driving', 409)
        if state['tag'] is None:
            return fail('First set where the bot is')
        if state['tag'] == goal:
            return fail(f'The bot is already at tag {goal}')
        route = plan_route(state['tag'], goal)
        last_seen = time.monotonic()
        mega.cancel = False
        state.update(running=True, route=route, error=False, log=[], message='Starting...')
        args = (route, state['heading'], state['spacing'], state['camera'])
    threading.Thread(target=drive_route, args=args, daemon=True).start()
    return jsonify(route=route)


@app.post('/dance')
def start_dance():
    global last_seen
    bpm, wait = body_number('bpm', float), body_number('start_in', float)
    if bpm is None or wait is None or not 50 <= bpm <= 220 or not 0 <= wait <= 15:
        return fail('Tap along with the beat again')
    style = request.get_json().get('style', 'anime')
    if not isinstance(style, str) or style not in dance.STYLES:
        return fail('Unknown dance style')
    while bpm < 95:                       # tapped at half speed
        bpm *= 2
    if bpm > 185:
        bpm /= 2
    with state_lock:
        if state['running']:
            return fail('The bot is already moving', 409)
        last_seen = time.monotonic()
        mega.cancel = False
        state.update(running=True, error=False, route=[], next=None, log=[], tag=None,
                     message=f'{style.capitalize()} dance at {bpm:.0f} beats per minute!')
    threading.Thread(target=do_dance, args=(bpm, time.monotonic() + wait, style), daemon=True).start()
    return jsonify(ok=True)


@app.post('/stop')
def stop():
    try:
        mega.stop()
    except Exception:
        return fail('Could not reach the Arduino! Unplug the motor battery.', 500)
    return jsonify(ok=True)


if __name__ == '__main__':
    threading.Thread(target=watchdog, daemon=True).start()
    app.run(host='0.0.0.0', port=int(os.environ.get('SWARMLY_WEB_PORT', 5000)), debug=False)
