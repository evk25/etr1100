"""
Servo heading indicator driver (50 Hz PWM, 0-180 degrees) for Wokwi visualization.
"""

from machine import PWM, Pin


class HeadingServo:
    def __init__(self, pin_num, initial_angle=90.0):
        self.pwm = PWM(Pin(pin_num, Pin.OUT))
        self.pwm.freq(50)
        self.angle = float(initial_angle)
        self.set_angle(self.angle)

    def set_angle(self, angle):
        """Move servo arm to angle in [0, 180] degrees."""
        angle = max(0.0, min(180.0, float(angle)))
        self.angle = angle
        # Wokwi servo pulse width range: 544 us (0 deg) to 2400 us (180 deg) at 50 Hz (20000 us)
        pulse_us = 544.0 + (angle / 180.0) * (2400.0 - 544.0)
        if hasattr(self.pwm, "duty_u16"):
            self.pwm.duty_u16(int((pulse_us / 20000.0) * 65535))
        else:
            self.pwm.duty(int((pulse_us / 20000.0) * 1023))
