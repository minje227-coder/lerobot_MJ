# GELLO + Panda + LeRobot Dataset Implementation Plan

Last updated: 2026-06-25

## 목표

현재 동작 중인 GELLO + ROS2 Panda 텔레옵 stack은 그대로 유지하고, 그 옆에 LeRobot dataset recorder를 붙인다.

핵심 원칙은 recorder가 로봇을 움직이지 않는 것이다. 기존 `/workspace/panda_ros2_ws/rwh_gello_realtime_dashboard.sh`가 유일한 control owner이고, LeRobot 쪽은 ROS2 topic을 읽어서 `observation`, `action`, camera frame을 저장하는 역할만 맡는다.

## 현재 기준 런타임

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

이 dashboard가 띄우는 구성:

- GELLO publisher
- Panda arm/controller
- Gripper manager

현재 recorder가 읽어야 할 ROS2 topic:

| Topic | 의미 | LeRobot에서 쓰는 위치 |
| --- | --- | --- |
| `/gello/joint_states` | GELLO arm target | `action` |
| `/gripper/gripper_client/target_gripper_width_percent` | GELLO gripper target | `action` |
| `/joint_states` | 실제 Panda joint state | `observation.state` |
| `/panda_gripper/joint_states` | 실제 Panda gripper state | `observation.state` |

중요한 구분:

- `action`은 사용자가 GELLO로 준 target이다.
- `observation.state`는 실제 Panda가 도달한 상태다.
- 실제 Panda joint state를 `action`으로 저장하면 policy가 사용자 명령이 아니라 로봇이 따라간 결과를 배우게 된다.

## 결론

공식 LeRobot 문서 기준으로는 `Related repo/lerobot/src/lerobot/robots` 안에 직접 새 robot을 넣기보다, `/workspace/lerobot_MJ` 아래 별도 installable plugin package를 만드는 방식이 맞다.

추천 구조:

```text
/workspace/lerobot_MJ/
  Related repo/
    franka-control/
    lerobot/
    lerobot_franka_branch/
    lerobot_franka_teleop/

  lerobot_robot_gello_panda/
    pyproject.toml
    lerobot_robot_gello_panda/
      __init__.py
      config_gello_panda.py
      gello_panda.py
      ros_cache.py

  lerobot_teleoperator_gello_ros2/
    pyproject.toml
    lerobot_teleoperator_gello_ros2/
      __init__.py
      config_gello_ros2.py
      gello_ros2.py

  datasets/
```

이유:

- LeRobot 공식 `Bring Your Own Hardware` 문서가 `lerobot_robot_*`, `lerobot_teleoperator_*`, `lerobot_camera_*` prefix의 별도 Python package 방식을 권장한다.
- plugin package로 만들면 `lerobot-record`가 자동 discovery할 수 있다.
- `Related repo` 안의 reference repo를 직접 수정하지 않으므로 비교/업데이트가 쉽다.
- 현재 Docker image와 host mount 구조에서도 `/workspace/lerobot_MJ` 아래 코드가 유지된다.

## 공식 문서 반영 사항

### Bring Your Own Hardware

참고: https://huggingface.co/docs/lerobot/integrate_hardware

반영할 점:

- robot package 이름은 `lerobot_robot_gello_panda`.
- teleoperator package 이름은 `lerobot_teleoperator_gello_ros2`.
- config class는 `GelloPandaConfig`, 구현 class는 `GelloPanda`처럼 `Config` suffix 규칙을 맞춘다.
- `__init__.py`에서 config와 class를 import/export한다.
- editable install 후 `lerobot-record --robot.type=gello_panda --teleop.type=gello_ros2 ...` 형태로 쓴다.

### Processors

참고:

- https://huggingface.co/docs/lerobot/introduction_processors
- https://huggingface.co/docs/lerobot/processors_robots_teleop
- https://huggingface.co/docs/lerobot/implement_your_own_processor

LeRobot 문서의 3-pipeline 개념:

1. teleop action space -> dataset action space
2. dataset action space -> robot command space
3. robot observation space -> dataset observation space

우리 setup에서의 적용:

```text
GELLO ROS2 teleop raw dict
  -> teleop action processor
  -> dataset action

dataset action
  -> robot action processor
  -> no-op / identity

Panda ROS2 raw observation dict
  -> robot observation processor
  -> dataset observation
```

1차 구현에서는 processor를 복잡하게 만들지 않는다. robot/teleop class가 바로 dataset key 형태를 반환하게 만들고, processor는 identity 또는 얇은 rename/pack step으로 둔다.

나중에 EE pose, relative delta, IK, safety bounds가 필요해지면 processor layer에 추가한다. 처음부터 EE/IK processor를 넣으면 현재 잘 되는 joint-space teleop 검증이 어려워진다.

### LeRobotDataset v3

참고: https://huggingface.co/docs/lerobot/lerobot-dataset-v3

목표 schema:

```text
observation.state:
  shape: (8,)
  values: panda_q0..panda_q6, panda_gripper

action:
  shape: (8,)
  values: gello_q0..gello_q6, gello_gripper

observation.images.front:
  shape: (H, W, 3)  # 2단계

observation.images.wrist:
  shape: (H, W, 3)  # 2단계
```

1차는 camera 없이 state/action only로 검증한다. camera는 저장 loop와 episode control이 안정화된 뒤 붙인다.

## GitHub 조사 결과

완전히 같은 조합의 repo는 찾지 못했다.

우리 조건:

- Franka/Panda
- ROS2 Humble
- GELLO
- 기존 realtime dashboard 유지
- LeRobot dataset 기록
- recorder는 passive

가까운 후보는 아래와 같다.

### Shenzhaolong1330/lerobot_franka_teleop

URL: https://github.com/Shenzhaolong1330/lerobot_franka_teleop

참고할 점:

- `lerobot_robot_franka`, `lerobot_teleoperator_franka` 구조.
- LeRobot record workflow.
- config 기반 실행 방식.
- dataset naming / resume / camera workflow.

그대로 쓰면 안 되는 점:

- backend가 Polymetis/Zerorpc/FrankaInterfaceClient 중심이다.
- 우리 ROS2 Humble dashboard와 직접 맞지 않는다.
- robot command path가 살아 있으므로 passive recording 원칙과 충돌할 수 있다.

### F-Fer/lerobot_ur5e_gello

URL: https://github.com/F-Fer/lerobot_ur5e_gello

참고할 점:

- `lerobot_teleoperator_gello` plugin 구조.
- LeRobot plugin package layout.
- GELLO teleoperator를 LeRobot action source로 쓰는 방식.

그대로 쓰면 안 되는 점:

- robot이 UR5e이고 RTDE/Robotiq 기반이다.
- 우리 GELLO는 이미 ROS2 publisher가 topic을 내고 있으므로 Dynamixel을 직접 읽는 구조는 우선순위가 낮다.

### ROBOTIS-GIT/lerobot_robot_ros2_zenoh

URL: https://github.com/ROBOTIS-GIT/lerobot_robot_ros2_zenoh

참고할 점:

- ROS2 topic 기반 robot plugin 아이디어.
- `/joint_states` 구독, camera topic 구독, joint trajectory publish 구조.
- generic ROS2 robot interface 설계.

그대로 쓰면 안 되는 점:

- Zenoh dependency를 추가해야 한다.
- 기본 방향은 command publish까지 하는 active robot interface다.
- 우리는 `send_action()`을 no-op으로 둬야 한다.

### learnsyslab/crisp_gym + crisp_controllers

URLs:

- https://github.com/learnsyslab/crisp_gym
- https://github.com/learnsyslab/crisp_controllers

참고할 점:

- ROS2-compatible manipulator에서 LeRobot dataset 수집/정책 deploy.
- FR3 hardware 검증 사례.
- learning policy와 compliant controller 사이의 구조 참고.

지금 쓰지 않는 이유:

- controller stack까지 CRISP로 바꾸는 큰 migration이다.
- 현재 이미 작동하는 `rwh_gello_realtime_dashboard.sh`를 유지하려는 목표와 맞지 않는다.

### frankarobotics/labs

URL: https://github.com/frankarobotics/labs

참고할 점:

- Franka 쪽 data acquisition suite.
- ROS2 node를 recording/export pipeline으로 묶는 큰 구조.
- MCAP -> LeRobot export 방향.

지금 쓰지 않는 이유:

- 서비스/오케스트레이션 구조가 크다.
- LeRobot v2.1 export 중심이라 현재 LeRobot main/v3 흐름과 다를 수 있다.
- 우리에게 필요한 건 작은 passive recorder다.

### ethanCSL/franka_lerobot

URL: https://github.com/ethanCSL/franka_lerobot

참고할 점:

- Franka + LeRobot record/replay 예제.
- dataset visualization / push workflow.

지금 쓰지 않는 이유:

- ROS1/Noetic + Vision Pro 계열이다.
- 우리 ROS2/GELLO setup과 직접 맞지 않는다.

### konu-droid/ros2bag_lerobot

URL: https://github.com/konu-droid/ros2bag_lerobot

참고할 점:

- ROS2 bag을 LeRobot dataset으로 변환하는 fallback.

지금 쓰지 않는 이유:

- 실시간 `lerobot-record` integration이 아니다.
- 먼저 rosbag을 뜨고 나중에 변환하는 workflow라 episode control과 task annotation이 번거롭다.

## Related repo별 사용 방침

### `Related repo/franka-control`

가장 중요한 reference다.

볼 파일:

- `franka_control/data/collector.py`
- `franka_control/data/features.py`
- `franka_control/scripts/collect_episodes.py`
- `franka_control/cameras/camera_manager.py`

가져올 아이디어:

- data collector와 robot controller 분리.
- episode save/discard/quit keyboard workflow.
- `observation.state`, `action`, camera feature schema를 명시적으로 정의.
- camera는 threaded reader 방식으로 뒤에 추가.

가져오지 않을 것:

- `franka_control/envs/franka_env.py`의 ZMQ/aiofranka control server 방식.

### `Related repo/lerobot`

실제 설치해서 사용할 LeRobot 후보 repo다.

예상 설치:

```bash
cd "/workspace/lerobot_MJ/Related repo/lerobot"
pip3 install -e .
```

설치 후 확인:

```bash
python3 - <<'PY'
import lerobot
from lerobot.datasets.lerobot_dataset import LeRobotDataset
print("lerobot:", lerobot.__file__)
print("create:", LeRobotDataset.create)
PY
```

### `Related repo/lerobot_franka_branch`

구버전 LeRobot API 참고용이다.

볼 파일:

- `lerobot/record.py`

참고할 점:

- `robot.get_observation()`
- `teleop.get_action()`
- `robot.send_action()`
- `dataset.add_frame()`

주의:

- 이 active control loop를 그대로 쓰지 않는다.
- 우리 `send_action()`은 no-op이어야 한다.

### `Related repo/lerobot_franka_teleop`

workflow/config 참고용이다.

볼 파일:

- `scripts/core/run_record.py`
- `scripts/config/record_cfg.yaml`
- `scripts/utils/teleop_joint_offsets.py`
- `lerobot_robot_franka/lerobot_robot_franka/franka.py`
- `lerobot_teleoperator_franka/lerobot_teleoperator_franka/*`

참고할 점:

- LeRobot plugin package layout.
- config 기반 record 실행.
- joint offset / sign 검증.
- camera naming convention.

가져오지 않을 것:

- Polymetis
- Zerorpc
- FrankaInterfaceClient
- 직접 Franka command path

## 구현 단계

### Phase 0: 환경 확인

container 안에서:

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

python3 --version
python3 -c "import rclpy; print('rclpy ok')"
```

LeRobot 설치:

```bash
cd "/workspace/lerobot_MJ/Related repo/lerobot"
pip3 install -e .
python3 -c "import lerobot; print(lerobot.__file__)"
```

### Phase 1: ROS2 topic cache

공통 helper `ros_cache.py`를 만든다.

역할:

- `rclpy` node 생성.
- background thread로 executor spin.
- `/joint_states`, `/panda_gripper/joint_states`, `/gello/joint_states`, `/gripper/gripper_client/target_gripper_width_percent` 최신 값을 cache.
- timeout 안에 message가 없으면 명확한 error를 낸다.

주의:

- publish/service/action client를 만들지 않는다.
- recorder는 command topic에 쓰면 안 된다.

### Phase 2: `lerobot_teleoperator_gello_ros2`

구현 class:

- `GelloRos2Config`
- `GelloRos2`

`GelloRos2.get_action()`:

- `/gello/joint_states`에서 7개 joint target 읽기.
- `/gripper/gripper_client/target_gripper_width_percent`에서 gripper target 읽기.
- dataset action 형태로 반환.

초기 반환 형태:

```python
{
    "action": np.array([q0, q1, q2, q3, q4, q5, q6, gripper], dtype=np.float32)
}
```

또는 LeRobot 현재 API가 scalar feature를 요구하면:

```python
{
    "gello_q0": q0,
    "gello_q1": q1,
    ...
    "gello_gripper": gripper,
}
```

정확한 shape/key는 `Related repo/lerobot/src/lerobot/utils/feature_utils.py`와 `lerobot_record.py`의 `create_initial_features`, `build_dataset_frame` 기준으로 맞춘다.

### Phase 3: `lerobot_robot_gello_panda`

구현 class:

- `GelloPandaConfig`
- `GelloPanda`

`GelloPanda.get_observation()`:

- `/joint_states`에서 Panda 7개 joint 읽기.
- `/panda_gripper/joint_states`에서 gripper state 읽기.
- dataset observation 형태로 반환.

초기 반환 형태:

```python
{
    "state": np.array([q0, q1, q2, q3, q4, q5, q6, gripper], dtype=np.float32)
}
```

`GelloPanda.send_action(action)`:

```python
return action
```

절대 하면 안 되는 것:

- `/gello/joint_states` publish
- gripper command publish
- trajectory action/service call
- homing/reset call
- impedance controller 변경

### Phase 4: plugin discovery 확인

설치:

```bash
cd /workspace/lerobot_MJ/lerobot_robot_gello_panda
pip3 install -e .

cd /workspace/lerobot_MJ/lerobot_teleoperator_gello_ros2
pip3 install -e .
```

확인:

```bash
python3 - <<'PY'
from lerobot.utils.import_utils import register_third_party_plugins
register_third_party_plugins()
import lerobot_robot_gello_panda
import lerobot_teleoperator_gello_ros2
print("plugins ok")
PY
```

### Phase 5: state/action only recording

터미널 1:

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

ROBOT_IP=172.29.0.2 \
USE_RVIZ=true \
GELLO_COM_PORT=/dev/ttyUSB0 \
/workspace/panda_ros2_ws/rwh_gello_realtime_dashboard.sh
```

터미널 2:

```bash
source /opt/ros/humble/setup.bash
source /workspace/panda_ros2_ws/install/setup.bash
source /gello/ros2/install/setup.bash

lerobot-record \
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
  --dataset.video=false
```

처음에는 `fps=10`으로 낮게 시작한다. topic sync와 storage가 안정적이면 20 Hz 이상을 검토한다.

### Phase 6: camera 추가

state/action dataset이 열리고 frame 값이 맞는 것을 확인한 뒤 camera를 붙인다.

우선순위:

1. LeRobot 공식 camera config 사용.
2. `franka-control`의 camera manager 패턴 참고.
3. 필요하면 ROS image topic subscriber 구현.

예상 key:

```text
observation.images.front
observation.images.wrist
```

카메라를 붙일 때 주의:

- `--dataset.streaming_encoding=true`는 episode 저장 대기 시간을 줄일 수 있지만 CPU를 쓴다.
- 처음에는 640x480, 10 또는 15 fps로 시작한다.
- frame drop warning과 robot control loop 지연을 같이 확인한다.

## 최소 구현 파일 상세

### `lerobot_robot_gello_panda/pyproject.toml`

필수:

- project name: `lerobot_robot_gello_panda`
- dependency: `lerobot`
- package discovery 설정

### `config_gello_panda.py`

예상 field:

- `id: str`
- `joint_states_topic: str = "/joint_states"`
- `gripper_states_topic: str = "/panda_gripper/joint_states"`
- `joint_names: list[str]`
- `connect_timeout_s: float = 5.0`
- `read_timeout_s: float = 0.5`

### `gello_panda.py`

필수 property/method:

- `observation_features`
- `action_features`
- `is_connected`
- `connect`
- `disconnect`
- `is_calibrated`
- `calibrate`
- `configure`
- `get_observation`
- `send_action`

### `lerobot_teleoperator_gello_ros2/pyproject.toml`

필수:

- project name: `lerobot_teleoperator_gello_ros2`
- dependency: `lerobot`

### `config_gello_ros2.py`

예상 field:

- `id: str`
- `gello_joint_topic: str = "/gello/joint_states"`
- `gello_gripper_topic: str = "/gripper/gripper_client/target_gripper_width_percent"`
- `joint_names: list[str]`
- `connect_timeout_s: float = 5.0`
- `read_timeout_s: float = 0.5`

### `gello_ros2.py`

필수 property/method:

- `action_features`
- `feedback_features`
- `is_connected`
- `connect`
- `disconnect`
- `is_calibrated`
- `calibrate`
- `configure`
- `get_action`
- `send_feedback`

## 안전 체크리스트

구현 중 아래를 grep으로 확인한다.

```bash
rg "create_publisher|create_client|ActionClient|send_goal|call_async|publish\\(" \
  /workspace/lerobot_MJ/lerobot_robot_gello_panda \
  /workspace/lerobot_MJ/lerobot_teleoperator_gello_ros2
```

초기 버전에서는 이 검색 결과가 없어야 한다. 예외가 필요하면 명확한 이유를 코드 주석과 문서에 남긴다.

## 검증 체크리스트

1. dashboard 없이 plugin import만 확인.
2. dashboard 실행 후 `ros2 topic list -t`에서 4개 topic 확인.
3. `ros_cache.py` dry-run으로 최신 message timestamp와 값 출력.
4. `get_action()`과 `get_observation()`을 10회 호출해서 shape, dtype, NaN 여부 확인.
5. 5초짜리 state/action only episode 1개 저장.
6. 저장된 dataset을 `LeRobotDataset`으로 다시 열어 첫 frame 확인.
7. `action`이 GELLO target이고 `observation.state`가 Panda actual인지 값 비교.
8. episode discard/resume 동작 확인.
9. camera 추가.
10. 3 episode 이상 record 후 `lerobot-visualize-dataset` 또는 dataset viewer로 확인.

## 예상 리스크와 대응

### LeRobot API drift

`Related repo/lerobot`가 현재 main 계열이라 문서와 내부 API가 조금 다를 수 있다.

대응:

- 구현 전에 `lerobot_record.py`, `robots/robot.py`, `teleoperators/teleoperator.py`, `utils/feature_utils.py`를 기준으로 실제 interface를 확인한다.
- plugin class 이름과 config 이름은 공식 naming 규칙을 따른다.

### ROS2 message sync

GELLO target과 Panda state timestamp가 완전히 같지는 않을 수 있다.

대응:

- 초기에는 latest sample 방식으로 저장한다.
- 각 source의 message age를 debug 출력한다.
- age가 threshold를 넘으면 frame 저장을 skip하거나 warning을 낸다.

### Gripper 단위

gripper target percent와 actual width/radian 값이 서로 다를 수 있다.

대응:

- 1차 schema에서는 이름에 의미를 명확히 둔다.
- `action[-1] = gello_gripper_percent`
- `observation.state[-1] = panda_gripper_measured`
- 나중에 policy 학습용으로 단위를 맞추는 processor를 추가한다.

### CPU 부하

camera + streaming encoding을 켜면 CPU 부하가 control loop에 영향을 줄 수 있다.

대응:

- state/action only를 먼저 끝낸다.
- camera는 낮은 fps/resolution부터 시작한다.
- encoding thread 수를 낮게 잡고 frame drop warning을 확인한다.

## 최종 권장 구현 순서

1. `/workspace/lerobot_MJ/IMPLEMENTATION_PLAN.md` 저장.
2. `Related repo/lerobot` 설치 및 LeRobot API 확인.
3. `ros_cache.py`만 먼저 만들어 topic 읽기 검증.
4. `lerobot_teleoperator_gello_ros2` 구현.
5. `lerobot_robot_gello_panda` 구현, `send_action()` no-op 확인.
6. plugin editable install.
7. `lerobot-record`로 state/action only dataset 저장.
8. 저장 dataset readback.
9. camera 추가.
10. 실제 task 3~5 episode pilot collection.

