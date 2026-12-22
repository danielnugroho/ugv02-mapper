"""Temporary, manual-only UGV02 bridge. All wheel writes use the project's bridge."""
import json
import socket
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32
from ugv_bringup.serial_bridge import UGVSerialBridge
from ugv_bringup.utils import constants
from drive_policy import Gate


class ManualBridge(UGVSerialBridge):
    def __init__(self):
        self.gate = Gate(constants)
        self.manual_twist = Twist()
        self.peer = None
        self.identified = False
        super().__init__()
        if self.ser is None:
            raise RuntimeError('No ESP32 serial connection')
        self.ser.write_timeout = .08
        self.front_clear = self.rear_clear = False
        self.pub_f = self.create_publisher(Bool, '/safety/front_clear', 1)
        self.pub_r = self.create_publisher(Bool, '/safety/rear_clear', 1)
        for key, name in [('laser_front','/console/laser/front'), ('laser_rear','/console/laser/rear'),
                          ('sonar_front','/console/sonar/front'), ('front','/safety/min_front_dist'),
                          ('rear','/safety/min_rear_dist'), ('left_sonar','/safety/dist_left'),
                          ('right_sonar','/safety/dist_right')]:
            cls = Bool if name.startswith('/console/') else Float32
            self.create_subscription(cls, name, self.record(key), 1)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.server.setblocking(False)
        self.server.bind(str(Path(__file__).with_name('drive.sock')))
        self.server.listen(1)
        self.get_logger().info('Manual bridge locked. Only a local console lease can request motion.')

    def record(self, key):
        def cb(m):
            self.gate.sample(key, m.data, time.monotonic())
        return cb

    # The normal cmd_vel source has no authority in this dedicated launch.
    # Competing traffic temporarily holds the wheels at zero.
    def cmd_callback(self, msg):
        self.gate.conflict_until = time.monotonic()+1.
        self.gate.pause('Other velocity source')

    def cb_safe_front(self, msg):
        pass  # The combined topics are outputs. Independent inputs are handled above.

    def cb_safe_rear(self, msg):
        pass

    def process_telemetry(self, data):
        t = json.loads(data)
        now = time.monotonic()
        if t.get('T') == 1001 and all(k in t for k in ('v','L','R','odl','odr')):
            v = float(t['v'])
            self.gate.sample('chassis', v/100. if v>100 else v, now)
            self.gate.sample('moving', not all(abs(float(t[k])) < .01 for k in ('L','R')), now)
        return super().process_telemetry(data)

    def drop(self, why):
        self.gate.pause(why)
        self.identified = False
        if self.peer:
            self.peer.close()
        self.peer = None

    def poll(self):
        try:
            client, _ = self.server.accept()
        except BlockingIOError:
            client = None
        if client:
            client.setblocking(False)
            if self.peer:
                try:
                    client.send(b'{"error":"Controller already connected"}')
                except OSError:
                    pass
                client.close()
            else:
                self.peer = client
                self.hello_deadline = time.monotonic() + 2.
        if not self.peer:
            return
        if not self.identified and time.monotonic() > self.hello_deadline:
            self.drop('Missing controller identity')
            return
        # Never replay an unbounded backlog of key events.
        for _ in range(10):
            try:
                packet = self.peer.recv(256)
            except BlockingIOError:
                return
            if not packet:
                self.drop('Link closed')
                return
            msg = json.loads(packet)
            if not self.identified:
                if (not isinstance(msg, list) or len(msg)!=3 or msg[0]!='HELLO' or
                        not isinstance(msg[1], str) or len(msg[1])!=32 or type(msg[2]) is not bool):
                    self.drop('Invalid controller identity')
                    return
                self.gate.attach(msg[1], msg[2])
                self.identified = True
            else:
                self.gate.receive(msg, time.monotonic())
        self.drop('Command backlog')

    def stop_wheels(self):
        self.target_linear = self.target_angular = 0.
        self.ramped_linear = self.ramped_angular = 0.

    def send_motor_command(self):
        try:
            self.poll()
            if self.peer and self.identified:
                status = self.gate.status(time.monotonic())
                self.peer.send(json.dumps(status).encode())
        except (OSError, ValueError, TypeError, OverflowError):
            self.drop('Control connection lost')
        # The timeout check is in the same 20 Hz path as the actual motor write.
        # No laptop, relay or DDS timer is responsible for clearing a stale target.
        v, w = self.gate.check(time.monotonic())
        self.front_clear = self.gate.front_ok
        self.rear_clear = self.gate.rear_ok
        if not self.gate.armed or self.gate.paused:
            self.stop_wheels()
        else:
            # Pass ordinary inputs, including neutral, through the original
            # callback. The installed bridge alone owns both ramp states.
            self.manual_twist.linear.x = float(v)
            self.manual_twist.angular.z = float(w)
            super().cmd_callback(self.manual_twist)
        super().send_motor_command()
        self.gate.track_ramp(self.ramped_linear, self.ramped_angular)
        self.pub_f.publish(Bool(data=self.front_clear))
        self.pub_r.publish(Bool(data=self.rear_clear))

    def shutdown(self):
        self.drop('Bridge shutdown')
        self.server.close()
        self.stop_wheels()
        if self.ser:
            for _ in range(3):
                super().send_motor_command()
                time.sleep(.02)
            self.ser.close()


def main():
    rclpy.init()
    bridge = ManualBridge()
    try:
        rclpy.spin(bridge)
    finally:
        bridge.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
