"""
Dual-pin PWM DC Motor driver for DRV8833 / H-bridge + N20 gear motors,
with optional A4988 STEP/DIR digital pulsing for Wokwi spinning-wheel visualization.
"""

from machine import PWM, Pin
from utime import sleep_us


class DCMotor:
    def __init__(self, in1_pin, in2_pin, freq=1000, step_pin=None, dir_pin=None):
        self.in1 = PWM(Pin(in1_pin, Pin.OUT))
        self.in2 = PWM(Pin(in2_pin, Pin.OUT))
        self.in1.freq(freq)
        self.in2.freq(freq)

        self.step_pin = None
        self.dir_pin = None
        self._moving = False
        if step_pin is not None and dir_pin is not None:
            self.step_pin = Pin(step_pin, Pin.OUT)
            self.step_pin.value(0)
            self.dir_pin = Pin(dir_pin, Pin.OUT)
            self.dir_pin.value(1)

        self.stop()

    def forward(self, duty=700):
        """Drive forward with 10-bit PWM duty (0-1023)."""
        duty = max(0, min(1023, int(duty)))
        self.in1.duty(duty)
        self.in2.duty(0)
        self._moving = duty > 0
        if self.dir_pin is not None:
            self.dir_pin.value(1)

    def reverse(self, duty=700):
        """Drive in reverse with 10-bit PWM duty (0-1023)."""
        duty = max(0, min(1023, int(duty)))
        self.in1.duty(0)
        self.in2.duty(duty)
        self._moving = duty > 0
        if self.dir_pin is not None:
            self.dir_pin.value(0)

    def pulse_step(self, steps=2):
        """Emit discrete rising-edge STEP pulses for Wokwi A4988 wheel visualizers."""
        if self.step_pin is not None and self._moving:
            for _ in range(steps):
                self.step_pin.value(1)
                sleep_us(50)
                self.step_pin.value(0)
                sleep_us(50)

    def stop(self):
        """Coast stop (both inputs LOW)."""
        self.in1.duty(0)
        self.in2.duty(0)
        self._moving = False
        if self.step_pin is not None:
            self.step_pin.value(0)

    def brake(self):
        """Active brake (both inputs HIGH)."""
        self.in1.duty(1023)
        self.in2.duty(1023)
        self._moving = False
        if self.step_pin is not None:
            self.step_pin.value(0)
