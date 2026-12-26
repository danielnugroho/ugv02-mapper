"""Local, read-only Pi firmware health. Never wait on firmware in the motor loop."""

from array import array
import fcntl
import os
import struct
import threading
import time

from .rover_config import PROTECTION


def read_throttled():
    # Raspberry Pi mailbox property GET_THROTTLED, four-byte response.
    # Pass zero as the request value so no sticky flags are cleared.
    request = array('I', [28, 0, 0x00030046, 4, 0, 0, 0])
    ioctl_property = 0xC0006400 | (struct.calcsize('P') << 16)
    fd = os.open('/dev/vcio', os.O_RDONLY)
    try:
        fcntl.ioctl(fd, ioctl_property, request, True)
    finally:
        os.close(fd)
    if request[1] != 0x80000000 or request[4] != 0x80000004:
        raise OSError('No Pi firmware health response')
    return request[5]


class PowerMonitor:
    def __init__(self):
        self.sample = (0., None)
        self.stop = threading.Event()
        threading.Thread(target=self._run, daemon=True, name='pi-health').start()

    def _run(self):
        while not self.stop.is_set():
            stamp = time.monotonic()
            try:
                flags = read_throttled()
            except OSError:
                flags = None
            self.sample = (stamp, flags)
            self.stop.wait(1. / PROTECTION.pi_health_rate_hz)
