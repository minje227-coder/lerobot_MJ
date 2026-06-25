# GELLO Panda LeRobot 데이터셋 구현 방향

이 디렉터리의 repo들은 참고용이다. 새 런타임 코드는 `Related repo` 안의 각 repo에 직접 넣지 않는다.

## 목표

이미 세팅된 GELLO + ROS2 Panda 텔레옵을 그대로 제어 소스로 쓰고, 옆에 LeRobot 데이터셋 저장용 passive logger를 하나 붙인다.

logger는 로봇을 움직이면 안 된다. 이미 텔레옵 중에 흐르는 ROS2 topic을 구독해서 동기화된 frame을 LeRobot dataset으로 저장하는 역할만 한다.

## 현재 런타임

현재 텔레옵 실행 entrypoint:

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

ROBOT_IP=172.29.0.2 \
USE_RVIZ=true \
GELLO_COM_PORT=/dev/ttyUSB0 \
/workspace/panda_ros2_ws/rwh_gello_realtime_dashboard.sh
```

이 스크립트가 띄우는 것:

- GELLO publisher
- Panda arm/controller
- Gripper manager

현재 stack에서 중요한 topic:

- `/gello/joint_states`: GELLO arm target. 이미 Panda joint impedance controller가 구독한다.
- `/gripper/gripper_client/target_gripper_width_percent`: GELLO gripper target. 이미 gripper manager가 구독한다.
- `/joint_states`: 실제 로봇 joint state. observation source로 쓴다.
- `/panda_gripper/joint_states`: 실제 gripper state. observation source로 쓴다.

## 추천 구조

새 패키지는 reference repo 밖에 만든다.

```text
/workspace/lerobot_MJ/
  Related repo/
    franka-control/
    lerobot/
    lerobot_franka_branch/
    lerobot_franka_teleop/

  lerobot_gello_franka/
    pyproject.toml
    lerobot_gello_franka/
      __init__.py
      config.py
      features.py
      ros_stream.py
      collector.py
      record_passive.py
```

기존 dashboard가 실행 중일 때, 이 패키지의 logger를 두 번째 프로세스로 실행한다.

## Reference Repo별 참고 방식

### `franka-control`

가장 중요한 설계 참고 repo다.

주요 참고 파일:

- `franka_control/data/collector.py`
- `franka_control/data/features.py`
- `franka_control/scripts/collect_episodes.py`
- `franka_control/cameras/camera_manager.py`

가져올 아이디어:

- 데이터 수집과 로봇 제어를 분리한다.
- `DataCollector`는 frame 저장만 담당한다.
- `observation.state`, `action`, camera image feature schema를 명시적으로 정의한다.
- episode 제어는 키보드로 한다: start, end/save, discard, quit.
- episode마다 success/failure annotation을 붙일 수 있게 한다.
- camera는 state/action 저장이 검증된 뒤 threaded reader 방식으로 추가한다.

직접 가져오면 안 되는 부분:

- `franka_control/envs/franka_env.py`의 제어 구조. 이 코드는 ZMQ/aiofranka 스타일 control server를 가정한다. 현재 ROS2 controller와 맞지 않는다.

### `lerobot`

실제로 설치해서 사용할 LeRobot 후보 repo다.

설치 후보:

```bash
cd "/workspace/lerobot_MJ/Related repo/lerobot"
pip3 install -e .
```

사용 목적:

- `LeRobotDataset`
- dataset visualization
- training script
- 현재 API 확인

logger를 만들기 전에 API를 확인한다.

```bash
python3 - <<'PY'
import inspect
from lerobot.datasets import LeRobotDataset
print(inspect.signature(LeRobotDataset.create))
print(hasattr(LeRobotDataset, "resume"))
PY
```

### `lerobot_franka_branch`

구버전 LeRobot API 참고용으로만 쓴다.

origin은 `wuphilipp/gello_software`지만, 현재 내용은 대부분 `lerobot/common/...` 구조의 LeRobot fork다.

주요 참고 파일:

- `lerobot/record.py`

여기서 볼 점:

- 전형적인 LeRobot record loop:
  - `robot.get_observation()`
  - `teleop.get_action()`
  - `robot.send_action()`
  - `dataset.add_frame()`

복사하지 말아야 할 점:

- 이 active control loop를 현재 setup에 그대로 쓰면 안 된다. 현재 로봇은 이미 ROS2/GELLO가 제어 중이다.
- passive data collection 중 LeRobot `Robot.send_action()` 경로가 로봇을 명령하게 만들면 안 된다.

### `lerobot_franka_teleop`

UI/config/workflow 참고용이다. backend는 가져오지 않는다.

주요 참고 파일:

- `scripts/core/run_record.py`
- `scripts/config/record_cfg.yaml`
- `scripts/utils/teleop_joint_offsets.py`
- `lerobot_robot_franka/lerobot_robot_franka/franka.py`
- `lerobot_teleoperator_franka/lerobot_teleoperator_franka/*`

가져올 아이디어:

- config 기반 record 실행
- dataset naming / resume workflow
- joint offset / sign 검증 아이디어
- wrist/exterior 같은 camera naming convention

직접 가져오면 안 되는 부분:

- `FrankaInterfaceClient`
- Polymetis
- Zerorpc
- 직접 Franka command path
- Dynamixel master arm을 직접 읽는 path

지금은 GELLO publisher가 이미 ROS2 topic을 내고 있으므로 그 topic을 읽는 쪽이 맞다.

## 1단계 구현

처음에는 camera 없이 시작한다.

저장할 것:

- `/joint_states`에서 실제 Panda joint state
- `/panda_gripper/joint_states`에서 실제 gripper state
- `/gello/joint_states`에서 GELLO arm target
- `/gripper/gripper_client/target_gripper_width_percent`에서 GELLO gripper target

추천 feature schema:

```text
observation.state:
  shape: (8,)
  names: panda_q0..panda_q6, gripper_width_or_percent

action:
  shape: (8,)
  names: gello_q0..gello_q6, gello_gripper_percent
```

중요한 의미 구분:

- `action`은 GELLO target topic에서 온 값을 저장한다.
- `observation.state`는 실제 Panda state topic에서 온 값을 저장한다.

실제 Panda joint를 `action`으로 쓰면 안 된다. 그러면 policy가 사용자 명령이 아니라 로봇이 따라간 결과를 배우게 된다.

## 2단계 구현

state/action 저장이 검증된 뒤 camera를 추가한다.

초기 추천 방식:

- `franka-control/franka_control/cameras/camera_manager.py`를 참고한다.
- logger process에서 RealSense/OpenCV camera를 직접 읽는다.
- image feature 예시:
  - `observation.images.front`
  - `observation.images.wrist`

ROS image topic 방식은 직접 camera read가 불안정할 때 나중에 추가한다.

## 실행 흐름

터미널 1:

```bash
rwh_gello_realtime_dashboard.sh
```

또는 기존 전체 명령으로 dashboard를 실행한다.

터미널 2:

```bash
cd /workspace/lerobot_MJ/lerobot_gello_franka
python3 -m lerobot_gello_franka.record_passive \
  --repo-id minje/gello_panda_test \
  --root /workspace/lerobot_MJ/datasets/gello_panda_test \
  --fps 10 \
  --task "teleoperate panda with gello"
```

episode control:

```text
s: recording 시작
e: episode 종료 및 저장
f: 현재 episode 버림
q: 종료
```

## 안전 규칙

- logger는 data collection 중 passive해야 한다.
- logger는 `/gello/joint_states`에 publish하면 안 된다.
- logger는 gripper command topic에 publish하면 안 된다.
- logger는 robot reset, homing, trajectory, impedance, MoveIt service/action을 호출하면 안 된다.
- 기존 dashboard가 유일한 control owner다.

## 검증 체크리스트

1. 기존 dashboard를 실행하고 텔레옵이 되는지 확인한다.
2. `ros2 topic list -t`로 필요한 topic이 있는지 확인한다.
3. logger dry-run mode로 synchronized frame을 출력만 해본다.
4. camera 없이 5초짜리 state/action episode를 저장한다.
5. 저장된 `LeRobotDataset`을 다시 열어 frame 하나를 확인한다.
6. camera capture를 추가한다.
7. 짧은 camera episode 하나를 저장한다.
8. dataset visualization을 실행한다.

## 최종 추천

- `franka-control`: collector 설계의 주 참고 자료
- `lerobot`: 실제 dataset 구현과 학습/시각화에 사용할 LeRobot repo
- `lerobot_franka_branch`: 구버전 LeRobot API 참고용
- `lerobot_franka_teleop`: config와 workflow 아이디어 참고용

실제 구현은 `/workspace/lerobot_MJ/lerobot_gello_franka`에 둔다. `Related repo` 안에는 새 런타임 코드를 넣지 않는다.
