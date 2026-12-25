"""Caramelldansen for a robot: fast hip sways, head bangs, spins and a final bow.

Uses the Mega's dance mode: "D <heading> <cm/s> <ms>", sent many times per beat. Headings are
absolute, so mistakes do not add up. If the Pi goes quiet the Mega stops by itself.
"""
import math
import threading
import time

import floor_camera

PAN_LIMIT_US, TILT_LIMITS_US = 500, (1800, 2440)     # checked slowly on the robot
STEP_S = 0.02                       # servo update time
SEND_S = 0.05                       # heading update time

# hips / big: (degrees to each side, beats per side, head pan). glide: share of that time
# spent turning; 0 = snap there at full speed. head: servo speed in us per update.
STYLES = {
    'anime': dict(head=60),                               # flowing, see anime_pose
    'chill': dict(hips=(14, 4, 110), big=(24, 4, 160), glide=1.0, spin=16, punch=8, nod=60, bang=110, head=16),
    'party': dict(hips=(14, 2, 150), big=(28, 4, 210), glide=0.6, spin=12, punch=14, nod=100, bang=180, head=34),
    'wild': dict(hips=(14, 1, 220), big=(35, 2, 280), glide=0, spin=8, punch=25, nod=210, bang=360, head=70),
}


def routine(style):
    """List of (beats, heading, glide beats, speed, pan, tilt). Pan + = left, tilt - = down."""
    k = STYLES[style]
    steps = []

    def sway(beats, move, base):
        size, hold, pan = move
        for i in range(beats // hold):
            side = 1 if i % 2 == 0 else -1
            for beat in range(hold):                      # the head nods on every beat
                tilt = 40 - (k['nod'] if (i * hold + beat) % 2 else 0)
                steps.append((1, base + side * size, hold * k['glide'], 0, side * pan, tilt))

    def spin(beats, target):
        for i in range(beats):
            side = 1 if i // 2 % 2 else -1
            steps.append((1, target, beats * 0.95 if k['glide'] else 0, 0, side * k['big'][2], 40 - k['nod'] * (i % 2)))

    def punch(beats, base):
        for i in range(beats):
            steps.append((1, base, 0, -k['punch'] if i % 2 else k['punch'], 0, 60 - (0 if i % 2 else k['bang'])))

    sway(16, k['hips'], 0)
    sway(16, k['big'], 0)
    spin(k['spin'], 360)
    spin(k['spin'], 0)                                    # and back
    punch(8, 0)                                           # head bang
    sway(16, k['hips'], 0)
    if style == 'wild':
        sway(8, k['big'], 0)
        spin(12, 720)
        end = 720
    else:
        spin(k['spin'], 360)
        end = 360
    steps.append((4, end, 1, 0, 0, -300))                 # bow
    return steps


def timeline(style):
    """Same routine as (beat, heading at the start, heading, glide beats, speed, pan, tilt)."""
    rows, beat, origin, goal, since = [], 0, 0, 0, 0
    for beats, heading, glide, speed, pan, tilt in routine(style):
        if heading != goal:
            origin, goal, since = goal, heading, beat
        rows.append((beat, since, origin, goal, glide, speed, pan, tilt))
        beat += beats
    return rows, beat


def heading_at(row, beat):
    _, since, origin, goal, glide = row[:5]
    x = min(1, (beat - since) / glide) if glide else 1
    if glide < 5:
        x = x * x * (3 - 2 * x)                           # soft start and stop
    return origin + (goal - origin) * x


ANIME_BEATS = 121
SPIN_BEATS = 12
SPINS = (18, 1), (48, -1), (78, 1), (96, -1)              # (beat, 1 = right or -1 = left)
BODY_LEAD_S, HEAD_LEAD_S = 0.13, 0.05                     # the motors and servos follow a bit late


def ease(beat, begin, length=2):
    """0 before begin, 1 after begin + length, smooth in between."""
    x = max(0, min(1, (beat - begin) / length))
    return x * x * (3 - 2 * x)


def anime_pose(beat):
    """(heading, pan, tilt) at any moment. Everything is a smooth wave with its peaks on the beat."""
    def during(begin, end):
        return ease(beat, begin - 1) - ease(beat, end - 1)

    sway = math.cos(math.pi * beat / 3)                   # one side per three beats
    dip = (1 - math.cos(math.pi * beat * 2 / 3)) / 2      # lowest while the head passes the middle
    hips = during(1, 18) + during(60, 78) + during(108, 111)
    big = -during(30, 48) - during(90, 96)                # minus: carries on from where the spin left the head
    heading = (20 * hips + 28 * big) * sway               # + = right
    pan = (360 * hips + 400 * big) * sway                 # + = left: the neck goes against the hips
    tilt = -(110 * hips + 140 * abs(big)) * dip
    for begin, way in SPINS:                              # the head sweeps once, with the same curve
        turned = ease(beat, begin, SPIN_BEATS)
        now = during(begin, begin + SPIN_BEATS)
        heading += way * 360 * turned
        pan += now * way * 400 * (1 - 2 * turned)
        tilt -= now * 200 * 4 * turned * (1 - turned)
    bow = ease(beat, 111, 4) - ease(beat, 116, 4)
    return heading, pan, tilt - 530 * bow


def move_head(servos, home, goal, step, done):
    pan, tilt = map(float, home)
    while not done.is_set():
        want = goal() if callable(goal) else goal
        want_pan = home[0] + max(-PAN_LIMIT_US, min(PAN_LIMIT_US, want[0]))
        want_tilt = max(TILT_LIMITS_US[0], min(TILT_LIMITS_US[1], home[1] + want[1]))
        pan += max(-step, min(step, want_pan - pan))
        tilt += max(-step, min(step, want_tilt - tilt))
        servos._write(0, pan)
        servos._write(1, tilt)
        done.wait(STEP_S)


def perform(mega, bpm, start, style='anime', make_servos=floor_camera.Servos):
    """start is a time.monotonic() moment that falls on a beat."""
    beat_s = 60 / bpm
    mega.connect()
    mount = floor_camera.load_mount()
    home = (mount['pan_us'], mount['tilt_us']) if mount else (floor_camera.PAN_US, floor_camera.TILT_HOME_US)
    servos = make_servos()
    servos.look(*home)
    while start < time.monotonic() + 0.05:               # not ready in time: join a bar later
        start += 4 * beat_s

    goal, done = [0, 0], threading.Event()
    if style == 'anime':
        def goal():
            beat = (time.monotonic() - start + HEAD_LEAD_S) / beat_s
            return anime_pose(max(0, beat))[1:] if beat < ANIME_BEATS else (0, 0)

    def head():
        try:
            move_head(servos, home, goal, STYLES[style]['head'], done)
        except OSError:                                  # servo board lost: the body dances on
            pass

    thread = threading.Thread(target=head, daemon=True)
    thread.start()
    hold_ms = min(1000, round(beat_s * 1000) + 250)
    try:
        if style == 'anime':
            while time.monotonic() < start and not mega.cancel:
                time.sleep(0.004)
            while (now := time.monotonic() - start) < ANIME_BEATS * beat_s:
                mega.command(f'D {anime_pose((now + BODY_LEAD_S) / beat_s)[0]:.1f} 0 {hold_ms}', 1)
                time.sleep(SEND_S / 2)
            return
        rows, total = timeline(style)
        for row, following in zip(rows, rows[1:] + [(total,)]):
            while time.monotonic() < start + row[0] * beat_s and not mega.cancel:
                time.sleep(0.004)
            goal[:] = row[6:]
            while True:                                  # at least once per step
                beat = (time.monotonic() - start) / beat_s
                mega.command(f'D {heading_at(row, beat):.1f} {row[5]} {hold_ms}', 1)
                if beat + SEND_S / beat_s >= following[0]:
                    break
                time.sleep(SEND_S)
        goal[:] = 0, 0
        time.sleep(0.4)
    finally:
        done.set()                                       # on STOP the head freezes too
        thread.join(1)
