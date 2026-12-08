"""
Dual-pin PWM DC Motor driver for DRV8833 / H-bridge + N20 gear motors.
"""

from machine import PWM, Pin


class DCMotor:
    def __init__(self, in1_pin, in2_pin, freq=1000):
        self.in1 = PWM(Pin(in1_pin, Pin.OUT))
        self.in2 = PWM(Pin(in2_pin, Pin.OUT))
        self.in1.freq(freq)
        self.in2.freq(freq)
        self.stop()

    def forward(self, duty=700):
        """Drive forward with 10-bit PWM duty (0-1023)."""
        duty = max(0, min(1023, int(duty)))
        self.in1.duty(duty)
        self.in2.duty(0)

    def reverse(self, duty=700):
        """Drive in reverse with 10-bit PWM duty (0-1023)."""
        duty = max(0, min(1023, int(duty)))
        self.in1.duty(0)
        self.in2.duty(duty)

    def stop(self):
        """Coast stop (both inputs LOW)."""
        self.in1.duty(0)
        self.in2.duty(0)

    def brake(self):
        """Active brake (both inputs HIGH)."""
        self.in1.duty(1023)
        self.in2.duty(1023)
