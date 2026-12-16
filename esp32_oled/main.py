import framebuf
import json
import sys
import time
import uselect
from machine import Pin, SoftI2C
from sh1106 import SH1106_I2C

SDA_PIN = 21
SCL_PIN = 22
OLED_WIDTH = 128
OLED_HEIGHT = 64
OLED_ADDR = 0x3C
STANDBY_TEXT = "edgerunners"


def draw_tall_text(oled, text, x, y, scale_y=2):
    """Render 8px-wide text stretched vertically for higher legibility."""
    if not text:
        return
    w = len(text) * 8
    tmp_buf = bytearray(w)
    tmp = framebuf.FrameBuffer(tmp_buf, w, 8, framebuf.MONO_VLSB)
    tmp.fill(0)
    tmp.text(text, 0, 0, 1)

    for cx in range(w):
        for cy in range(8):
            if tmp.pixel(cx, cy):
                for sy in range(scale_y):
                    oled.pixel(x + cx, y + cy * scale_y + sy, 1)


def wrap_text(text, max_chars=15):
    """Word-wrap text into lines of at most max_chars characters."""
    text = text.strip()
    if not text:
        return []
    words = text.split(" ")
    lines = []
    cur = ""
    for w in words:
        while len(w) > max_chars:
            if cur:
                lines.append(cur)
                cur = ""
            lines.append(w[:max_chars])
            w = w[max_chars:]
        if not w:
            continue
        candidate = w if not cur else cur + " " + w
        if len(candidate) <= max_chars:
            cur = candidate
        else:
            lines.append(cur)
            cur = w
    if cur:
        lines.append(cur)
    return lines


def render_standby(oled, label=STANDBY_TEXT):
    oled.fill(0)
    oled.rect(2, 2, OLED_WIDTH - 4, OLED_HEIGHT - 4, 1)
    oled.hline(8, 12, OLED_WIDTH - 16, 1)
    oled.hline(8, OLED_HEIGHT - 13, OLED_WIDTH - 16, 1)
    tx = (OLED_WIDTH - len(label) * 8) // 2
    ty = (OLED_HEIGHT - 16) // 2
    draw_tall_text(oled, label, tx, ty, scale_y=2)
    oled.show()


def render_wrap_layout(oled, text, tm, progress):
    """Layout 1: Header + wrapped multi-line lyrics (up to 4 lines) + progress bar."""
    oled.fill(0)

    # Top bar
    oled.text("EDGERUNNERS", 2, 1, 1)
    if tm:
        oled.text(tm, OLED_WIDTH - len(tm) * 8 - 2, 1, 1)
    oled.hline(0, 11, OLED_WIDTH, 1)

    # Wrapped lyric body (max 4 lines of 15 chars)
    lines = wrap_text(text, 15)
    if not lines:
        lines = ["..."]
    lines = lines[:4]
    line_h = 10
    total_h = len(lines) * line_h
    start_y = 14 + max(0, (40 - total_h) // 2)
    for idx, line in enumerate(lines):
        lx = max(0, (OLED_WIDTH - len(line) * 8) // 2)
        oled.text(line, lx, start_y + idx * line_h, 1)

    # Bottom progress bar
    pct = max(0, min(100, int(progress)))
    oled.rect(4, 56, 120, 7, 1)
    fill_w = (116 * pct) // 100
    if fill_w > 0:
        oled.fill_rect(6, 58, fill_w, 3, 1)

    oled.show()


def render_tall_layout(oled, text, next_text, tm, progress, page_idx=0):
    """Layout 2: Big 2x-tall lyric text + bottom time & next-line preview."""
    oled.fill(0)

    lines = wrap_text(text, 15)
    if not lines:
        lines = ["..."]

    # Show 2 tall lines per page if a lyric wraps to >2 lines
    total_pages = (len(lines) + 1) // 2
    page = page_idx % total_pages
    visible = lines[page * 2 : page * 2 + 2]

    line_h = 18
    total_h = len(visible) * line_h
    start_y = max(2, (42 - total_h) // 2)
    for idx, line in enumerate(visible):
        lx = max(0, (OLED_WIDTH - len(line) * 8) // 2)
        draw_tall_text(oled, line, lx, start_y + idx * line_h, scale_y=2)

    # Bottom bar: time + mini progress bar + next line preview
    oled.hline(0, 44, OLED_WIDTH, 1)
    if tm:
        oled.text(tm, 2, 47, 1)
    pct = max(0, min(100, int(progress)))
    bar_x = 46
    bar_w = 78
    oled.rect(bar_x, 48, bar_w, 5, 1)
    fill_w = ((bar_w - 4) * pct) // 100
    if fill_w > 0:
        oled.fill_rect(bar_x + 2, 50, fill_w, 1, 1)

    preview = next_text.strip()
    if preview:
        if len(preview) > 14:
            preview = preview[:13] + "."
        oled.text(">" + preview, 2, 56, 1)

    oled.show()
    return total_pages


def main():
    i2c = SoftI2C(scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=400000)
    devices = i2c.scan()
    print("I2C devices:", [hex(d) for d in devices])

    if OLED_ADDR not in devices:
        raise RuntimeError(f"OLED not found at {hex(OLED_ADDR)}")

    oled = SH1106_I2C(OLED_WIDTH, OLED_HEIGHT, i2c, addr=OLED_ADDR)
    render_standby(oled)
    print("READY")

    poller = uselect.poll()
    poller.register(sys.stdin, uselect.POLLIN)

    buf = b""
    state = {"m": "standby", "t": "", "n": "", "tm": "", "p": 0}
    last_page_switch = time.ticks_ms()
    page_idx = 0
    total_pages = 1

    while True:
        events = poller.poll(200)
        if events:
            ch = sys.stdin.buffer.read(1)
            if not ch:
                continue
            if ch == b"\n":
                line = buf.decode("utf-8", "ignore").strip()
                buf = b""
                if line.startswith("{"):
                    try:
                        msg = json.loads(line)
                        mode = msg.get("m", "wrap")
                        state = {
                            "m": mode,
                            "t": msg.get("t", ""),
                            "n": msg.get("n", ""),
                            "tm": msg.get("tm", ""),
                            "p": msg.get("p", 0),
                        }
                        page_idx = 0
                        last_page_switch = time.ticks_ms()
                        if mode == "standby":
                            render_standby(oled, state["t"] or STANDBY_TEXT)
                        elif mode == "tall":
                            total_pages = render_tall_layout(
                                oled, state["t"], state["n"], state["tm"], state["p"], page_idx
                            )
                        else:
                            render_wrap_layout(oled, state["t"], state["tm"], state["p"])
                    except Exception as exc:
                        print("ERR:", exc)
            elif ch != b"\r":
                buf += ch
        elif state["m"] == "tall" and total_pages > 1:
            now = time.ticks_ms()
            if time.ticks_diff(now, last_page_switch) >= 2200:
                page_idx += 1
                last_page_switch = now
                total_pages = render_tall_layout(
                    oled, state["t"], state["n"], state["tm"], state["p"], page_idx
                )


main()
