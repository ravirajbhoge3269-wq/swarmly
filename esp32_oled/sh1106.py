# MicroPython SH1106 OLED driver (I2C) for 1.3" 128x64 displays
from micropython import const
import framebuf

SET_CONTRAST = const(0x81)
SET_NORM_INV = const(0xA6)
SET_DISP = const(0xAE)
SET_LOW_COL = const(0x00)
SET_HIGH_COL = const(0x10)
SET_PAGE_ADDR = const(0xB0)
SET_DISP_START_LINE = const(0x40)
SET_SEG_REMAP = const(0xA0)
SET_MUX_RATIO = const(0xA8)
SET_COM_OUT_DIR = const(0xC0)
SET_DISP_OFFSET = const(0xD3)
SET_COM_PIN_CFG = const(0xDA)
SET_DISP_CLK_DIV = const(0xD5)
SET_PRECHARGE = const(0xD9)
SET_VCOM_DESEL = const(0xDB)
SET_CHARGE_PUMP = const(0xAD)


class SH1106(framebuf.FrameBuffer):
    """Base framebuffer driver for SH1106 OLED displays."""

    def __init__(self, width, height, external_vcc=False, col_offset=2):
        self.width = width
        self.height = height
        self.external_vcc = external_vcc
        self.col_offset = col_offset
        self.pages = self.height // 8
        self.buffer = bytearray(self.pages * self.width)
        self._mv = memoryview(self.buffer)
        super().__init__(self.buffer, self.width, self.height, framebuf.MONO_VLSB)
        self.init_display()

    def init_display(self):
        for cmd in (
            SET_DISP,
            SET_DISP_CLK_DIV,
            0x80,
            SET_MUX_RATIO,
            self.height - 1,
            SET_DISP_OFFSET,
            0x00,
            SET_DISP_START_LINE | 0x00,
            SET_CHARGE_PUMP,
            0x8A if self.external_vcc else 0x8B,
            SET_SEG_REMAP | 0x01,
            SET_COM_OUT_DIR | 0x08,
            SET_COM_PIN_CFG,
            0x02 if self.width > 2 * self.height else 0x12,
            SET_CONTRAST,
            0xFF,
            SET_PRECHARGE,
            0x22 if self.external_vcc else 0x1F,
            SET_VCOM_DESEL,
            0x40,
            SET_NORM_INV,
            SET_DISP | 0x01,
        ):
            self.write_cmd(cmd)
        self.fill(0)
        self.show()

    def poweroff(self):
        self.write_cmd(SET_DISP)

    def poweron(self):
        self.write_cmd(SET_DISP | 0x01)

    def contrast(self, contrast):
        self.write_cmd(SET_CONTRAST)
        self.write_cmd(contrast)

    def invert(self, invert):
        self.write_cmd(SET_NORM_INV | (invert & 1))

    def show(self):
        low_col = SET_LOW_COL | (self.col_offset & 0x0F)
        high_col = SET_HIGH_COL | (self.col_offset >> 4)
        for page in range(self.pages):
            self.write_cmd(SET_PAGE_ADDR | page)
            self.write_cmd(low_col)
            self.write_cmd(high_col)
            start = page * self.width
            self.write_data(self._mv[start : start + self.width])


class SH1106_I2C(SH1106):
    """I2C implementation of the SH1106 OLED driver."""

    def __init__(self, width, height, i2c, addr=0x3C, external_vcc=False, col_offset=2):
        self.i2c = i2c
        self.addr = addr
        self.temp = bytearray(2)
        self.write_list = [b"\x40", None]
        super().__init__(width, height, external_vcc, col_offset)

    def write_cmd(self, cmd):
        self.temp[0] = 0x80
        self.temp[1] = cmd
        self.i2c.writeto(self.addr, self.temp)

    def write_data(self, buf):
        self.write_list[1] = buf
        self.i2c.writevto(self.addr, self.write_list)
