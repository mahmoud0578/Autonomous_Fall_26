"""Entry point: ros2 run amr_gui gui [--demo] [--config gui.yaml]"""
import argparse
import os
import signal
import sys


def default_config():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('amr_gui'), 'config', 'gui.yaml')
    except Exception:  # not installed as a ROS package: use the source folder
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'gui.yaml')


def main():
    ap = argparse.ArgumentParser(description='MCT443s AMR operator GUI')
    ap.add_argument('--demo', action='store_true', help='simulated robot, no ROS needed')
    ap.add_argument('--config', default=default_config())
    args, _ = ap.parse_known_args()

    from PyQt5.QtWidgets import QApplication
    from .core import Telemetry, load_config
    from .window import MainWindow

    cfg = load_config(args.config)
    tel = Telemetry(cfg['gui']['stale_seconds'])
    if args.demo:
        from .demo import DemoLink as Link
    else:
        try:
            from .ros_link import RosLink as Link
        except ImportError as e:
            sys.exit(f'Could not load ROS 2 ({e}).\n'
                     'Source your ROS 2 setup.bash first, or run with --demo.')
    app = QApplication(sys.argv[:1])
    link = Link(cfg, tel)
    win = MainWindow(cfg, tel, link)
    win.show()
    signal.signal(signal.SIGINT, lambda *_: win.close())
    code = app.exec_()
    link.close()
    sys.exit(code)


if __name__ == '__main__':
    main()
