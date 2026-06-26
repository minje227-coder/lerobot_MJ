# GELLO Panda LeRobot Runtime Notes

## 구현 위치

```text
/workspace/lerobot_MJ/
  lerobot_robot_gello_panda/
  lerobot_teleoperator_gello_ros2/
  scripts/
    record_gello_panda.py
    probe_gello_panda_topics.py
```

`lerobot-record`를 직접 부르지 말고 `scripts/record_gello_panda.py`를 쓴다.
LeRobot 0.4.4는 CLI choices를 `lerobot_record` import 시점에 고정하므로, local plugin을 먼저 import하는 wrapper가 필요하다.

## 설치 상태

컨테이너 `gello_panda_saved` 안에 설치됨:

```bash
python3 -m pip install "lerobot==0.4.4"
cd /workspace/lerobot_MJ/lerobot_robot_gello_panda
python3 -m pip install -e . --no-deps
cd /workspace/lerobot_MJ/lerobot_teleoperator_gello_ros2
python3 -m pip install -e . --no-deps
```

`setuptools`는 ROS `colcon-core`와 LeRobot 조건을 같이 만족하도록 `79.0.1`로 맞췄다.

## 먼저 topic probe

dashboard를 먼저 실행한다.

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

ROBOT_IP=172.29.0.2 \
USE_RVIZ=true \
GELLO_COM_PORT=/dev/ttyUSB0 \
/workspace/panda_ros2_ws/rwh_gello_realtime_dashboard.sh
```

다른 터미널에서:

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

python3 /workspace/lerobot_MJ/scripts/probe_gello_panda_topics.py \
  --samples 10 \
  --period-s 0.1
```

기본 joint 이름:

- robot arm: `panda_joint1` .. `panda_joint7`
- GELLO arm: `fr3_joint1` .. `fr3_joint7`
- measured gripper: `panda_finger_joint1`, `panda_finger_joint2`

현재 realtime7 Panda runtime에서는 measured gripper도 별도 `/panda_gripper/joint_states`가 아니라 global `/joint_states` 안에 들어온다.

만약 다른 launch에서 robot joint가 `fr3_joint1` .. `fr3_joint7`로 나온다면 probe에서 명시한다.

```bash
python3 /workspace/lerobot_MJ/scripts/probe_gello_panda_topics.py \
  --robot-joint-names fr3_joint1 fr3_joint2 fr3_joint3 fr3_joint4 fr3_joint5 fr3_joint6 fr3_joint7
```

## record 실행

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

python3 /workspace/lerobot_MJ/scripts/record_gello_panda.py \
  --robot.type=gello_panda \
  --robot.id=rwh_panda \
  --teleop.type=gello_ros2 \
  --teleop.id=gello \
  --dataset.repo_id=minje/gello_panda_state_test \
  --dataset.root=/workspace/lerobot_MJ/datasets/gello_panda_state_test \
  --dataset.num_episodes=3 \
  --dataset.single_task="teleoperate panda with gello" \
  --dataset.fps=10 \
  --dataset.push_to_hub=false \
  --dataset.video=false \
  --play_sounds=false
```

`--play_sounds=false`는 필요하다. 현재 컨테이너에는 LeRobot의 음성 알림용 `spd-say`가 없다.

## 카메라 포함 record

카메라를 수동으로 지정할 때:

```bash
python3 /workspace/lerobot_MJ/scripts/record_gello_panda.py \
  --dataset.repo_id=minje/gello_panda_cam_test \
  --dataset.root=/workspace/lerobot_MJ/datasets/gello_panda_cam_test \
  --dataset.num_episodes=1 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=2 \
  --dataset.single_task="teleoperate panda with gello" \
  --dataset.fps=15 \
  --dataset.push_to_hub=false \
  --dataset.video=true \
  --dataset.streaming_encoding=true \
  --dataset.vcodec=h264 \
  --robot.cameras="{front: {type: opencv, index_or_path: /dev/video0, width: 640, height: 480, fps: 15}, wrist: {type: opencv, index_or_path: /dev/video2, width: 640, height: 480, fps: 15}}" \
  --display_data=true \
  --play_sounds=false
```

실행 전에 preview UI를 띄워서 현재 화면을 보고 `front`, `wrist` 같은 역할에 연결할 때:

```bash
python3 /workspace/lerobot_MJ/scripts/record_gello_panda.py \
  --camera-select \
  --camera-roles=front,wrist \
  --camera-width=640 \
  --camera-height=480 \
  --camera-fps=15 \
  --dataset.repo_id=minje/gello_panda_cam_test \
  --dataset.root=/workspace/lerobot_MJ/datasets/gello_panda_cam_test \
  --dataset.num_episodes=1 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=2 \
  --dataset.single_task="teleoperate panda with gello" \
  --dataset.fps=15 \
  --dataset.push_to_hub=false \
  --dataset.video=true \
  --dataset.streaming_encoding=true \
  --dataset.vcodec=h264 \
  --display_data=true \
  --play_sounds=false
```

선택 UI 키:

- `1`..`9`: 현재 preview를 `--camera-roles` 순서의 역할에 할당한다.
- `s`: 현재 `/dev/video*` 장치를 건너뛴다.
- `q` 또는 `Esc`: 선택을 끝내고 record를 시작한다.

`DISPLAY`가 없는 터미널에서는 preview 대신 번호 선택 fallback이 열린다. 특정 장치만 볼 때는
`--camera-devices=/dev/video0,/dev/video2`를 추가한다.

일부 카메라만 고정하고 나머지는 preview로 고를 수도 있다. 아래처럼 빈 role이 하나라도 있으면
선택 UI가 열리고, 빈 role만 채운 뒤 record를 시작한다.

```bash
python3 /workspace/lerobot_MJ/scripts/record_gello_panda.py \
  --robot.cameras='{right: {"type": "opencv", "index_or_path": 0, "width": 640, "height": 480, "fps": 30}, left: {}, top: {}}' \
  --dataset.repo_id=minje/gello_panda_cam_test \
  --dataset.root=/workspace/lerobot_MJ/datasets/gello_panda_cam_test \
  --dataset.num_episodes=1 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=2 \
  --dataset.single_task="teleoperate panda with gello" \
  --dataset.fps=15 \
  --dataset.push_to_hub=false \
  --dataset.video=true \
  --dataset.streaming_encoding=true \
  --dataset.vcodec=h264 \
  --display_data=true \
  --play_sounds=false
```

저장 feature는 LeRobot에서 `observation.images.front`, `observation.images.wrist`처럼 정리된다.
처음에는 `640x480`, `15 fps`, 카메라 1개로 확인한 뒤 늘린다.
현재 설치된 LeRobot CLI는 `--dataset.camera_encoder.vcodec`가 아니라 `--dataset.vcodec`를 받는다.
wrapper는 호환용으로 `--dataset.camera_encoder.vcodec=h264`도 `--dataset.vcodec=h264`로 바꿔준다.

## 데이터 schema

`observation.state`:

```text
panda_q0
panda_q1
panda_q2
panda_q3
panda_q4
panda_q5
panda_q6
gripper_width_m
```

`action`:

```text
gello_q0
gello_q1
gello_q2
gello_q3
gello_q4
gello_q5
gello_q6
gello_gripper_width_m
```

GELLO gripper topic은 percent/fraction으로 들어오므로 `teleop.max_gripper_width_m`를 곱해서 meter 단위 action으로 저장한다. 기본값은 `0.08` m이다.

## sync / stale sample 정책

기본 threshold:

- arm joint topics: `0.05` s
- gripper topics: `0.10` s
- camera frame max age: `100` ms
- FrankaState topic은 기본 사용한다. `/franka_robot_state_broadcaster/robot_state`가 없으면
  `--robot.use_franka_state_topic=false`를 붙여 joint FK로 TCP pose를 저장한다.

오래된 sample은 재사용하지 않는다. 해당 frame은 저장되지 않고 exception이 나도록 둔다. silent reuse보다 실패가 낫다.

설정 예:

```bash
--robot.joint_max_age_s=0.05 \
--robot.gripper_max_age_s=0.10 \
--robot.camera_max_age_ms=100 \
--teleop.joint_max_age_s=0.05 \
--teleop.gripper_max_age_s=0.10
```

## 안전 규칙

현재 plugin은 ROS2 subscription만 만든다.

아래 검색 결과가 비어 있어야 한다.

```bash
grep -R -nE "create_publisher|create_client|ActionClient|send_goal|call_async|publish\\(" \
  /workspace/lerobot_MJ/lerobot_robot_gello_panda \
  /workspace/lerobot_MJ/lerobot_teleoperator_gello_ros2
```

`send_action()`은 받은 action을 그대로 반환하는 no-op이다. 기존 realtime dashboard가 유일한 control owner다.
