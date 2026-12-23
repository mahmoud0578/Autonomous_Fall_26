"""Demo link: same interface as RosLink, but drives the simulated robot. Needs no ROS."""
import time

from .sim import SimRobot


class DemoLink:
    label = 'Demo, no robot'

    def __init__(self, cfg, telemetry):
        self.sim, self.tel = SimRobot(cfg), telemetry
        self.last = time.monotonic()
        self.n = 0

    def poll(self):
        """Called by the GUI timer."""
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.2), now
        steps = max(1, round(dt / 0.01))
        for _ in range(steps):
            self.sim.step(dt / steps)
        s, put = self.sim, self.tel.put
        put('odom', (s.x, s.y, s.yaw, s.v))
        put('imu', (s.yaw, s.w))
        put('lane_offset', s.offset)
        put('heading_error', s.yaw)
        put('range', s.range())
        put('state', s.state)
        self.n += 1
        if self.n % 2 == 0:
            put('camera', s.picture())
            put('lane_view', s.picture(lanes=True))

    def command(self, text):
        self.sim.command(text)

    def set_track_length(self, meters):
        pass

    def set_estop(self, on):
        self.sim.set_estop(on)

    def close(self):
        pass
