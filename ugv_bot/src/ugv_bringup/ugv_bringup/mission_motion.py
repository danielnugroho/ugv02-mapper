"""One set of nominal motion profiles for the text executor and managed missions."""
from .utils import constants as c
from .hardware_profile import mission_speed


def straight(remaining, reverse, speed):
    linear = mission_speed(c.HARDWARE, reverse, speed, slowing=remaining < c.DRIVE_SLOW_ZONE)
    return (-linear if reverse else linear), 0.


def turn(remaining_deg, direction):
    if remaining_deg < c.TURN_SLOW_ZONE_DEG:
        return c.TURN_SLOW_LINEAR, direction * c.TURN_SLOW_ANGULAR
    return c.ARC_LINEAR, direction * c.ARC_ANGULAR
