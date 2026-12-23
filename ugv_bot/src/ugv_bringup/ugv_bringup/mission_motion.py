"""One set of nominal motion profiles for the text executor and managed missions."""
from .utils import constants as c


def straight(remaining, reverse, speed):
    linear = c.DRIVE_SLOW_SPEED if remaining < c.DRIVE_SLOW_ZONE else speed
    return (-linear if reverse else linear), 0.


def turn(remaining_deg, direction):
    if remaining_deg < c.TURN_SLOW_ZONE_DEG:
        return c.TURN_SLOW_LINEAR, direction * c.TURN_SLOW_ANGULAR
    return c.ARC_LINEAR, direction * c.ARC_ANGULAR
