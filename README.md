# lerobot_MJ

GELLO + Panda ROS2 teleop을 그대로 두고 LeRobot dataset만 기록하는 plugin 모음.

## 설치

Docker 안에서:

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

python3 -m pip install "lerobot==0.4.4"
python3 -m pip install setuptools==79.0.1

cd /workspace/lerobot_MJ/lerobot_robot_gello_panda
python3 -m pip install -e . --no-deps

cd /workspace/lerobot_MJ/lerobot_teleoperator_gello_ros2
python3 -m pip install -e . --no-deps
```

## 실행

먼저 기존 dashboard 실행:

```bash
ROBOT_IP=172.29.0.2 USE_RVIZ=true GELLO_COM_PORT=/dev/ttyUSB0 \
/workspace/panda_ros2_ws/rwh_gello_realtime_dashboard.sh
```

다른 터미널에서 기록:

```bash
python3 /workspace/lerobot_MJ/scripts/record_gello_panda.py \
  --robot.type=gello_panda \
  --robot.id=rwh_panda \
  --teleop.type=gello_ros2 \
  --teleop.id=gello \
  --dataset.repo_id=minje/gello_panda_state_test \
  --dataset.root=/workspace/lerobot_MJ/datasets/gello_panda_state_test \
  --dataset.num_episodes=1 \
  --dataset.episode_time_s=5 \
  --dataset.reset_time_s=2 \
  --dataset.single_task="teleoperate panda with gello" \
  --dataset.fps=10 \
  --dataset.push_to_hub=false \
  --dataset.video=false \
  --play_sounds=false
```

Topic 확인:

```bash
python3 /workspace/lerobot_MJ/scripts/probe_gello_panda_topics.py --samples 3
```

