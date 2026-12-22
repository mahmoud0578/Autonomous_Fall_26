# amr_gui

Operator GUI for the MCT443s autonomous mobile robot (PyQt5, ROS 2).

It shows the lane detection picture, a live map of the 10 m track, lane offset, speed, heading,
obstacle distance and the health of every topic. It also starts and times the three runs per task,
counts tape touches, and saves every run to CSV for the report.

## Install

```bash
sudo apt install python3-pyqt5 python3-yaml
# put this folder in your workspace, e.g. ~/ros2_ws/src/amr_gui
cd ~/ros2_ws
colcon build --packages-select amr_gui
source install/setup.bash
```

On WSL, start XLaunch first.

## Run

| What | Command |
|---|---|
| Demo, nothing else needed | `ros2 run amr_gui gui --demo` |
| Test the ROS topics without the robot | `ros2 launch amr_gui gui.launch.py fake:=true` |
| With the robot | `ros2 launch amr_gui gui.launch.py` |

Close the fake robot before you connect the real one. They use the same topics.

## Connect your robot

1. Run `ros2 topic list -t` with the robot on.
2. Copy your topic names into `config/gui.yaml`. The file lists the message type for each one.
   Set your robot's real width there too, because the tape-touch count depends on it.
3. Rebuild, or pass your file directly: `ros2 launch amr_gui gui.launch.py config:=/full/path/gui.yaml`

The robot must handle two topics from the GUI:

| Topic | Type | What the robot does |
|---|---|---|
| `/amr/command` | `std_msgs/String` | `start_task1`, `start_task2`: begin. `stop`: end the run and stop. |
| `/amr/estop` | `std_msgs/Bool` | `true`: motors off and stay off. `false`: allow driving, but wait for a new start. |

Add this to the **robot driver node**, the one that writes to the motors:

```python
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool

# in __init__
self.estop = False
self.last_cmd = self.get_clock().now()
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
self.create_subscription(Bool, '/amr/estop', self.on_estop, latched)
self.create_timer(0.05, self.watchdog)

def on_estop(self, msg):
    self.estop = msg.data
    if self.estop:
        self.set_motors(0.0, 0.0)          # your own motor function

def on_cmd_vel(self, msg):                 # your existing callback
    self.last_cmd = self.get_clock().now()
    if self.estop:
        return
    ...                                    # drive as before

def watchdog(self):
    age = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
    if self.estop or age > 0.5:            # also stops if the controller dies
        self.set_motors(0.0, 0.0)
```

While the emergency stop is on, the GUI also sends zeros on `/cmd_vel`. That alone is not enough,
because your controller may still be publishing there.

**The emergency stop travels over Wi-Fi.** If the link drops it cannot reach the robot, so keep a
physical power switch within reach. Space triggers it only while the GUI window has the keyboard focus.

## How it counts

- **Time** starts when you press Start. It ends when the state is `FINISHED`, when odometry reaches
  10 m, or when you press "Mark finished". Set `finish_from_odom: false` if your odometry drifts.
- **Tape touches** are estimated from `/lane/offset` and the robot width. Crossings during
  `SWITCH_LEFT` and `SWITCH_RIGHT` are not counted. Correct the number with − and +,
  during the run or after it.
- **RMS** is the lane offset over the run, without the lane changes.
- **Map** positions come from wheel odometry. Dashed boxes are where the rules place the obstacles;
  solid boxes are what the distance sensor saw. The GUI never sends obstacle positions to the robot.

Files go to `~/amr_runs`: one CSV per run, and `runs.csv` with one line per run.

## If the robot's topics do not appear (WSL)

By default WSL 2 sits behind its own network, and ROS 2 discovery does not get through.
On Windows 11 (22H2 or later), put this in `C:\Users\<you>\.wslconfig`, then run `wsl --shutdown`:

```ini
[wsl2]
networkingMode=mirrored
```

Allow the traffic through the Windows firewall, and use the same `ROS_DOMAIN_ID` on both machines.
Check with `ros2 topic list` before opening the GUI.

If the picture is slow over Wi-Fi, use a `/compressed` topic for the camera.

## Files

`window.py` layout and update loop · `widgets.py` track map, camera, plots · `core.py` run rules and
logging · `ros_link.py` ROS 2 topics · `sim.py`, `demo.py`, `fake_robot.py` simulated robot ·
`test/` unit tests (`python3 -m pytest test`)
