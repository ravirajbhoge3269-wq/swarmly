#!/usr/bin/env python3
"""Sync timestamped .lrc lyrics from the Raspberry Pi to the ESP32 SH1106 OLED."""

import argparse
import bisect
import curses
import json
import re
import time
import serial

TIME_TAG_RE = re.compile(r"\[(\d+):(\d+(?:\.\d+)?)\]")
META_TAG_RE = re.compile(r"^\[([a-zA-Z]+):(.*)\]$")


def parse_lrc(path):
    """Parse an .lrc file into metadata and a sorted list of (seconds, text) cues."""
    meta = {}
    cues = []
    with open(path, "r", encoding="utf-8") as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line:
                continue
            tags = TIME_TAG_RE.findall(line)
            if tags:
                text = TIME_TAG_RE.sub("", line).strip()
                for mins, secs in tags:
                    ts = int(mins) * 60 + float(secs)
                    cues.append((ts, text))
            else:
                m = META_TAG_RE.match(line)
                if m:
                    meta[m.group(1).lower()] = m.group(2).strip()
    cues.sort(key=lambda item: item[0])
    if not cues or cues[0][0] > 0.0:
        cues.insert(0, (0.0, ""))
    return meta, cues


def fmt_time(seconds):
    s = max(0, int(seconds))
    return f"{s // 60:02d}:{s % 60:02d}"


def connect_esp32(port, baud=115200):
    """Open serial port, allow ESP32 boot if reset, and wait for READY."""
    ser = serial.Serial(port, baud, timeout=0.2)
    ser.dtr = False
    ser.rts = False
    deadline = time.time() + 3.5
    buf = b""
    while time.time() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            if b"READY" in buf:
                break
    ser.reset_input_buffer()
    return ser


def send_frame(ser, mode, text, next_text, tm, progress):
    payload = json.dumps(
        {
            "m": mode,
            "t": text,
            "n": next_text,
            "tm": tm,
            "p": int(progress),
        },
        separators=(",", ":"),
    )
    ser.write((payload + "\n").encode("utf-8"))


def find_cue_index(times, cues, elapsed):
    idx = bisect.bisect_right(times, elapsed) - 1
    if idx < 0:
        idx = 0
    cur_text = cues[idx][1]
    next_text = ""
    for j in range(idx + 1, len(cues)):
        if cues[j][1]:
            next_text = cues[j][1]
            break
    return idx, cur_text, next_text


def run_ui(stdscr, args, meta, cues, ser):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    times = [c[0] for c in cues]
    total_dur = max(1.0, times[-1] + 4.0)
    title = meta.get("ti", "Synced Lyrics")
    artist = meta.get("ar", "")

    layout = args.layout
    offset = args.offset
    playing = False
    paused_at = 0.0
    start_wall = 0.0
    last_sent_key = None

    def current_elapsed():
        if not playing:
            return paused_at
        return (time.monotonic() - start_wall) + offset

    try:
        while True:
            ch = stdscr.getch()
            if ch in (ord("q"), ord("Q")):
                break
            elif ch in (10, 13, curses.KEY_ENTER, ord(" ")):
                if not playing:
                    start_wall = time.monotonic() - (paused_at - offset)
                    playing = True
                else:
                    paused_at = current_elapsed()
                    playing = False
            elif ch in (ord("l"), ord("L")):
                layout = "tall" if layout == "wrap" else "wrap"
                last_sent_key = None
            elif ch in (ord("a"), ord("A"), curses.KEY_LEFT):
                offset -= 0.25
                last_sent_key = None
            elif ch in (ord("d"), ord("D"), curses.KEY_RIGHT):
                offset += 0.25
                last_sent_key = None
            elif ch in (ord("r"), ord("R")):
                playing = False
                paused_at = 0.0
                offset = args.offset
                last_sent_key = None

            elapsed = max(0.0, current_elapsed())
            idx, cur_text, next_text = find_cue_index(times, cues, elapsed)
            pct = min(100, int((elapsed / total_dur) * 100))
            tm = fmt_time(elapsed)

            if not playing and elapsed == 0.0:
                send_key = (layout, "IDLE", tm)
                if send_key != last_sent_key:
                    send_frame(ser, layout, "Press PLAY!", title, "00:00", 0)
                    last_sent_key = send_key
            else:
                send_key = (layout, idx, tm, pct)
                if send_key != last_sent_key:
                    send_frame(ser, layout, cur_text, next_text, tm, pct)
                    last_sent_key = send_key

            if playing and elapsed >= total_dur:
                playing = False
                paused_at = 0.0
                send_frame(ser, "standby", "edgerunners", "", "", 0)
                last_sent_key = None

            stdscr.erase()
            stdscr.addstr(0, 0, f"{title}" + (f" - {artist}" if artist else ""))
            status = "PLAYING" if playing else ("PAUSED" if elapsed > 0 else "READY")
            stdscr.addstr(2, 0, f"Status : {status}   Time: {tm} / {fmt_time(total_dur)} ({pct}%)")
            stdscr.addstr(3, 0, f"Layout : {layout.upper()}   Offset: {offset:+.2f}s")
            stdscr.addstr(5, 0, f"Now    : {cur_text or '[instrumental]'}")
            stdscr.addstr(6, 0, f"Next   : {next_text or '[end]'}")
            stdscr.addstr(8, 0, "Controls:")
            stdscr.addstr(9, 2, "ENTER / SPACE : Start / Pause-Resume (press when you hit Play on laptop)")
            stdscr.addstr(10, 2, "L             : Toggle OLED layout (wrap <-> tall)")
            stdscr.addstr(11, 2, "A / D (<-/->) : Nudge timing -0.25s / +0.25s")
            stdscr.addstr(12, 2, "R             : Reset to 00:00")
            stdscr.addstr(13, 2, "Q             : Quit")
            stdscr.refresh()
            time.sleep(0.05)
    finally:
        send_frame(ser, "standby", "edgerunners", "", "", 0)


def main():
    parser = argparse.ArgumentParser(description="Sync .lrc lyrics to ESP32 OLED")
    parser.add_argument(
        "--lrc",
        default="/home/swarmly/esp32_oled/stay_at_your_house.lrc",
        help="Path to .lrc file",
    )
    parser.add_argument("--port", default="/dev/ttyUSB1", help="ESP32 serial port")
    parser.add_argument(
        "--layout",
        choices=("wrap", "tall"),
        default="wrap",
        help="Initial OLED layout",
    )
    parser.add_argument(
        "--offset",
        type=float,
        default=0.0,
        help="Initial timing offset in seconds",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show both layouts briefly on the OLED and exit",
    )
    args = parser.parse_args()

    meta, cues = parse_lrc(args.lrc)
    ser = connect_esp32(args.port)
    try:
        if args.preview:
            sample = "'Cause I really wanna stay at your house"
            nxt = "And I hope this works out"
            send_frame(ser, "wrap", sample, nxt, "01:15", 45)
            print("Showing Layout 1 (wrap)...")
            time.sleep(3.5)
            send_frame(ser, "tall", sample, nxt, "01:15", 45)
            print("Showing Layout 2 (tall)...")
            time.sleep(3.5)
            send_frame(ser, "standby", "edgerunners", "", "", 0)
            print("Preview finished.")
        else:
            curses.wrapper(run_ui, args, meta, cues, ser)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
