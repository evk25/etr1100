"""
3-Channel IR Line Sensor Array driver (Pololu QTR-3A / 3-ch TCRT5000)
with optional virtual sensor override for closed-loop 3D simulation.
"""

from machine import Pin


class LineArray:
    """3-channel digital IR line array (Left, Center, Right).

    Returns 1 when a black line is detected and 0 on a white/safe surface.
    """

    def __init__(self, left_pin=35, center_pin=32, right_pin=39):
        self.left = Pin(left_pin, Pin.IN)
        self.center = Pin(center_pin, Pin.IN)
        self.right = Pin(right_pin, Pin.IN)
        self._override = None

    def set_override(self, l, c, r):
        """Sets virtual IR readings (0 or 1) from simulation bridge."""
        self._override = (
            1 if int(l) else 0,
            1 if int(c) else 0,
            1 if int(r) else 0,
        )

    def clear_override(self):
        """Clears virtual IR override and falls back to physical GPIOs."""
        self._override = None

    def read(self):
        """Returns (l, c, r) tuple of ints (0 or 1; 1 = black line)."""
        if self._override is not None:
            return self._override
        return (
            1 if self.left.value() else 0,
            1 if self.center.value() else 0,
            1 if self.right.value() else 0,
        )

    def center_value(self):
        """Returns the center IR channel reading (0 or 1)."""
        return self.read()[1]
