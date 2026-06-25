#!/usr/bin/env python3
"""Record GELLO/Panda datasets with LeRobot after registering local plugins.

Use this wrapper instead of calling ``lerobot-record`` directly. In LeRobot
0.4.4, the command-line choices are created when ``lerobot_record`` is imported,
so local third-party plugins must be imported first.
"""

from lerobot_robot_gello_panda import GelloPanda, GelloPandaConfig  # noqa: F401
from lerobot_teleoperator_gello_ros2 import GelloRos2, GelloRos2Config  # noqa: F401
from lerobot.scripts.lerobot_record import main


if __name__ == "__main__":
    main()

