"""Telemetry store, run bookkeeping and logging. No Qt and no ROS in here."""
import csv
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime

import yaml

INPUTS = ('camera', 'lane_view', 'lane_offset', 'heading_error', 'imu', 'odom', 'range', 'state')


def load_config(path):
    with open(os.path.expanduser(path)) as f:
        return yaml.safe_load(f)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Telemetry:
    """Latest value of every input. Written by the ROS thread, read by the GUI thread."""

    def __init__(self, stale_seconds=1.0):
        self.stale = stale_seconds
        self._lock = threading.Lock()
        self._val = {}
        self._times = {k: deque(maxlen=40) for k in INPUTS}

    def put(self, key, value):
        with self._lock:
            self._val[key] = value
            self._times[key].append(time.monotonic())

    def latest(self, key):
        """Last value even if old."""
        with self._lock:
            return self._val.get(key)

    def get(self, key):
        """Last value, or None if the topic has gone silent."""
        with self._lock:
            t = self._times[key]
            # State is often published only when it changes, so it does not go stale.
            if not t or (key != 'state' and time.monotonic() - t[-1] > self.stale):
                return None
            return self._val[key]

    def rate(self, key):
        """(status, Hz): status is 'never', 'lost' or 'ok'."""
        with self._lock:
            t = self._times[key]
            if not t:
                return 'never', 0.0
            if time.monotonic() - t[-1] > self.stale:
                return 'lost', 0.0
            span = t[-1] - t[0]
            return 'ok', (len(t) - 1) / span if span > 0 else 0.0


class PoseZero:
    """Turns raw odometry into track coordinates that start at (0, 0, 0) when a run starts."""

    def __init__(self):
        self.origin = (0.0, 0.0, 0.0)

    def reset(self, pose):
        self.origin = pose

    def apply(self, pose):
        ox, oy, oa = self.origin
        dx, dy = pose[0] - ox, pose[1] - oy
        c, s = math.cos(oa), math.sin(oa)
        return c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - oa)


class TouchCounter:
    """Estimates tape touches from the lane offset. One touch per excursion."""

    def __init__(self, lane_width, robot_width, release=0.01):
        self.limit = (lane_width - robot_width) / 2
        self.release = release
        self.on_tape = False

    def update(self, offset, changing_lane):
        if offset is None:
            return False
        if changing_lane:
            self.on_tape = True   # re-arm only once the robot is back inside a lane
            return False
        if abs(offset) >= self.limit:
            new = not self.on_tape
            self.on_tape = True
            return new
        if abs(offset) < self.limit - self.release:
            self.on_tape = False
        return False


@dataclass
class Run:
    task: int
    number: int
    seconds: float
    completed: bool
    touches: int
    rms_offset: float  # m, nan if there was no lane offset


class RunManager:
    """Three runs per task, five-minute breaks, best time, touches."""

    def __init__(self, rules, clock=time.monotonic):
        self.rules, self.clock = rules, clock
        self.runs = []
        self.active = None      # task number while running
        self.touches = 0
        self._t0 = 0.0
        self._ended = {}
        self._sq = self._n = 0

    def for_task(self, task):
        return [r for r in self.runs if r.task == task]

    def runs_left(self, task):
        return self.rules['runs_per_task'] - len(self.for_task(task))

    def start(self, task):
        if self.active is not None or self.runs_left(task) <= 0:
            return False
        self.active, self._t0 = task, self.clock()
        self.touches = self._n = 0
        self._sq = 0.0
        return True

    def elapsed(self):
        return self.clock() - self._t0 if self.active is not None else 0.0

    def sample(self, offset):
        if offset is not None:
            self._sq += offset * offset
            self._n += 1

    def finish(self, completed):
        rms = math.sqrt(self._sq / self._n) if self._n else math.nan
        run = Run(self.active, len(self.for_task(self.active)) + 1,
                  self.elapsed(), completed, self.touches, rms)
        self.runs.append(run)
        self._ended[self.active] = self.clock()
        self.active = None
        return run

    def break_left(self, task):
        """Seconds of break left (negative = overrun), or None if no break is running."""
        if self.active is not None or task not in self._ended or self.runs_left(task) <= 0:
            return None
        return self.rules['break_seconds'] - (self.clock() - self._ended[task])

    def best(self, task):
        times = [r.seconds for r in self.for_task(task) if r.completed]
        return min(times) if times else None

    def combined(self):
        a, b = self.best(1), self.best(2)
        return a + b if a is not None and b is not None else None

    def clear(self, task):
        self.runs = [r for r in self.runs if r.task != task]
        self._ended.pop(task, None)


class RunLogger:
    """One CSV of samples per run, plus a line per run in runs.csv."""

    FIELDS = ['t', 'x', 'y', 'yaw', 'speed', 'lane_offset', 'heading_error', 'range', 'state']

    def __init__(self, folder):
        self.folder = os.path.expanduser(folder)
        self._file = self._csv = None
        self.name = ''

    def open(self, task, number):
        os.makedirs(self.folder, exist_ok=True)
        self.name = f'{datetime.now():%Y%m%d_%H%M%S}_task{task}_run{number}.csv'
        self._file = open(os.path.join(self.folder, self.name), 'w', newline='')
        self._csv = csv.writer(self._file)
        self._csv.writerow(self.FIELDS)

    def row(self, values):
        if self._csv:
            self._csv.writerow(['' if v is None else f'{v:.4f}' if isinstance(v, float) else v
                                for v in values])

    def close(self, run):
        if self._file is None:
            return
        self._file.close()
        self._file = self._csv = None
        self.summarise(run)

    def summarise(self, run, replace_last=False):
        """Add the run to runs.csv, or correct the line just written."""
        path = os.path.join(self.folder, 'runs.csv')
        rows = [['file', 'task', 'run', 'seconds', 'completed', 'tape_touches', 'rms_offset_m']]
        if os.path.exists(path):
            with open(path, newline='') as f:
                rows = list(csv.reader(f)) or rows
        if replace_last and len(rows) > 1:
            rows.pop()
        rows.append([self.name, run.task, run.number, f'{run.seconds:.2f}',
                     'yes' if run.completed else 'no', run.touches,
                     '' if math.isnan(run.rms_offset) else f'{run.rms_offset:.4f}'])
        with open(path, 'w', newline='') as f:
            csv.writer(f).writerows(rows)
