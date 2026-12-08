"""
Lightweight TM1637 4-digit 7-segment display driver (Wokwi simulation only).
Displays battery voltage as ' V:CC' (e.g. ' 4:20' for 4.20V).
"""

from machine import Pin
from utime import sleep_us

_SEGMENTS = {
    "0": 0x3F,
    "1": 0x06,
    "2": 0x5B,
    "3": 0x4F,
    "4": 0x66,
    "5": 0x6D,
    "6": 0x7D,
    "7": 0x07,
    "8": 0x7F,
    "9": 0x6F,
    " ": 0x00,
    "-": 0x40,
}


class TM1637:
    def __init__(self, clk_pin, dio_pin, brightness=7):
        self.clk = Pin(clk_pin, Pin.OUT)
        self.dio = Pin(dio_pin, Pin.OUT)
        self.clk.value(1)
        self.dio.value(1)
        self.brightness = max(0, min(7, int(brightness)))

    def _start(self):
        self.dio.value(1)
        self.clk.value(1)
        sleep_us(2)
        self.dio.value(0)

    def _stop(self):
        self.clk.value(0)
        sleep_us(2)
        self.dio.value(0)
        sleep_us(2)
        self.clk.value(1)
        sleep_us(2)
        self.dio.value(1)

    def _write_byte(self, b):
        for _ in range(8):
            self.clk.value(0)
            self.dio.value(b & 1)
            sleep_us(2)
            self.clk.value(1)
            sleep_us(2)
            b >>= 1
        # ACK clock pulse
        self.clk.value(0)
        sleep_us(2)
        self.clk.value(1)
        sleep_us(2)
        self.clk.value(0)

    def show_segments(self, segs):
        self._start()
        self._write_byte(0x40)  # auto-increment address
        self._stop()

        self._start()
        self._write_byte(0xC0)  # start at digit 0
        for s in segs[:4]:
            self._write_byte(s)
        self._stop()

        self._start()
        self._write_byte(0x88 | self.brightness)  # display ON + brightness
        self._stop()

    def show_voltage(self, volts):
        """Display voltage (e.g. 4.20 -> ' 4:20', where colon acts as decimal point)."""
        volts = max(0.0, min(9.99, float(volts)))
        hundredths = int(round(volts * 100))
        d1 = (hundredths // 100) % 10
        d2 = (hundredths // 10) % 10
        d3 = hundredths % 10
        segs = [
            _SEGMENTS[" "],
            _SEGMENTS[str(d1)] | 0x80,  # colon ON as decimal separator
            _SEGMENTS[str(d2)],
            _SEGMENTS[str(d3)],
        ]
        self.show_segments(segs)
