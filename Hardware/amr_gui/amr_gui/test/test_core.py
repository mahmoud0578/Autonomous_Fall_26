import math

from amr_gui.core import PoseZero, RunManager, TouchCounter

RULES = {'runs_per_task': 3, 'break_seconds': 300, 'touches_per_mark': 3}


def test_runs_best_and_combined():
    now = [0.0]
    m = RunManager(RULES, clock=lambda: now[0])
    for task, times in ((1, (20, 18, 19)), (2, (30, 25))):
        for i, t in enumerate(times):
            assert m.start(task)
            assert not m.start(task)
            now[0] += t
            m.finish(completed=not (task == 2 and i == 1))   # the 25 s run failed
    assert m.best(1) == 18 and m.best(2) == 30 and m.combined() == 48
    assert not m.start(1)            # three used
    assert m.break_left(1) is None   # no runs left, so no break
    now[0] += 310
    assert m.break_left(2) == -10
    m.clear(1)
    assert m.runs_left(1) == 3 and m.combined() is None


def test_touch_counter():
    t = TouchCounter(0.40, 0.22)     # limit 0.09
    seq = [0, 0.085, 0.091, 0.095, 0.085, 0.092, 0.05, -0.10, 0]
    assert sum(t.update(o, False) for o in seq) == 2
    # crossing the middle tape while changing lanes is not a touch
    assert not any(t.update(o, True) for o in (0.05, 0.15, 0.2, -0.2, -0.1))
    assert not t.update(-0.095, False)
    assert not t.update(0.0, False)
    assert t.update(0.1, False)
    assert not t.update(None, False)


def test_pose_zero():
    z = PoseZero()
    z.reset((1.0, 2.0, math.pi / 2))
    x, y, a = z.apply((1.0, 5.0, math.pi / 2))
    assert abs(x - 3) < 1e-9 and abs(y) < 1e-9 and abs(a) < 1e-9
