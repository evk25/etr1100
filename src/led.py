from utime import sleep
from machine import Pin


class LED:
    def __init__(self, pin):
        self.pin = Pin(pin, mode=Pin.OUT, pull=None)
        self.pin.value(0)

    def on(self):
        self.pin.value(1)

    def off(self):
        self.pin.value(0)

    def blink(self, time):
        self.on()
        sleep(time)
        self.off()


class RGBLED:
    """Common-cathode RGB LED driver (R, G, B digital channels)."""

    def __init__(self, r_pin, g_pin, b_pin):
        self.r = Pin(r_pin, mode=Pin.OUT, pull=None)
        self.g = Pin(g_pin, mode=Pin.OUT, pull=None)
        self.b = Pin(b_pin, mode=Pin.OUT, pull=None)
        self.off()

    def set_color(self, r, g, b):
        self.r.value(1 if r else 0)
        self.g.value(1 if g else 0)
        self.b.value(1 if b else 0)

    def off(self):
        self.set_color(0, 0, 0)

    def red(self):
        self.set_color(1, 0, 0)

    def green(self):
        self.set_color(0, 1, 0)

    def blue(self):
        self.set_color(0, 0, 1)

    def yellow(self):
        self.set_color(1, 1, 0)
