# 2관절 로봇팔의 정역학 시뮬레이션: 1 kg 상자와 힘의 평형

ROS 2와 Gazebo Classic에서 2관절 평면 로봇팔이 홈 자세에서 상자까지 이동하고, 상자에 닿은 뒤 상자와 힘의 평형을 유지하는 시뮬레이션입니다. 로봇역학 수업 과제로 만들었습니다.

![시뮬레이션과 관절 토크](media/manipulator.webp)

위는 시뮬레이션, 아래는 같은 실행에서 기록한 관절 토크(제어 노드가 보낸 명령값)입니다. 점선은 목표 자세에서 계산한 토크이고, 3단계에서 두 관절의 토크가 이 값 근처에서 일정하게 유지됩니다. [mp4 내려받기](https://github.com/doyoonmin/rrbot-static-equilibrium/raw/main/media/manipulator.mp4)

## 과제 조건

- ROS 2와 Gazebo를 이용한 정역학 시뮬레이션
- 로봇이 홈 위치에서 1 kg 상자로 이동하고, 닿은 뒤 상자와 힘의 평형을 유지

## 모델

| 항목 | 값 |
|---|---|
| 기둥 (고정) | 높이 1.9 m |
| 링크 2 / 링크 3 | 0.9 m, 2.0 kg / 0.5 m, 1.0 kg |
| 관절 | 회전 관절 2개, 회전축 y (평면 운동) |
| 상자 | 0.4 m 정육면체, 1.0 kg, 마찰계수 0.35 |
| 책상 | 윗면 높이 1.2 m |
| 제어 | `ros2_control` effort controller, `update_rate` 100 Hz |

말단 위치(joint1 기준)는 `x = l1 cos q1 + l2 cos(q1+q2)`, `z = −(l1 sin q1 + l2 sin(q1+q2))`입니다.

## 제어

관절 토크를 노드에서 직접 계산해 effort controller로 보냅니다.

| 단계 | 시간 | 목표 | 토크 |
|---|---|---|---|
| 1. 접근 | 0–3초 | (0, 0) → (−0.3, 2.0) rad, 상자 윗면을 피해 왼쪽 위로 | `τ = Kp(q_ref − q) − Kd q̇ + g(q)` |
| 2. 밀착 | 3–6초 | (−0.3, 2.0) → (0, π/2) rad, 상자 왼쪽 옆면에 접촉 | 같음 |
| 3. 평형 | 6초 이후 | 수평 방향으로 2 N을 가함 | `τ = J_xᵀ F + g(q)` |

- 기준 궤적은 시작과 끝 속도가 0인 코사인 보간입니다.
- `g(q)`는 각 링크의 질량중심을 가운데로 둔 중력 토크입니다.
- `J_x = [∂x/∂q1, ∂x/∂q2]`는 자코비안의 x 행입니다. 수평 힘만 가하므로 이 행만 씁니다.

## 정역학 확인

| 항목 | 계산 |
|---|---|
| 목표 자세 (0, π/2)의 말단 위치 | x = 0.9 m, 높이 1.4 m: 상자 왼쪽 옆면의 가운데 |
| 상자의 최대 정지 마찰력 | μmg = 0.35 × 1 × 9.81 = 3.43 N |
| 미는 힘 | 2 N < 3.43 N이므로 이론상 상자는 움직이지 않음 |
| 목표 자세의 관절 토크 | τ = (−0.5, −0.5) × 2 + (−17.66, 0) = (−18.66, −1.00) N·m |

### 시뮬레이션 결과

같은 설정으로 5번 실행하고, 3단계에 들어간 뒤 약 27초 동안 측정했습니다. 로그 예시는 [media/run_log.txt](media/run_log.txt)에 있습니다.

| 항목 | 측정값 |
|---|---|
| 3단계 관절 토크 | 약 (−18.3, −0.7) N·m |
| 말단 위치 (joint1 기준) | x ≈ 0.84 m, z ≈ −0.48 m |
| 상자가 움직인 거리 | 4번은 0.01 mm 이하, 1번은 약 1 mm |

말단 x가 목표 0.9 m보다 작은 것은 계산에서 링크를 선으로 보았기 때문입니다. 실제 링크는 두께가 8 cm라 옆면이 먼저 상자에 닿고, 팔이 목표 자세에서 조금 기운 채로 멈춥니다. 토크가 위 계산값과 조금 다른 것도 이 자세 차이 때문입니다.

## 상자가 책상으로 가라앉던 문제

처음에는 토크가 계산값과 비슷했지만, 3단계에서 상자가 책상 속으로 천천히 가라앉았습니다.

| 시험 | 결과 |
|---|---|
| 처음 설정 (책상 `kp=1e7`, `kd=1`) | 약 20초 동안 10 cm 가라앉고 4 cm 밀림 |
| 말단 높이를 유지하는 제어 추가 | 팔 높이는 유지되지만 상자는 계속 가라앉음 |
| 계산 스텝을 1 ms에서 0.5 ms로 줄임 | 가라앉는 속도가 약 절반 |
| 책상과 상자의 접촉값을 `kp=1e5`, `kd=1000`으로 변경 | 높이가 유지됨 |

제어를 바꿔도 그대로인데 계산 스텝에 따라 속도가 달라졌으므로, 제어가 아니라 접촉 계산의 수치 오차로 판단했습니다. 그래서 제어식은 그대로 두고 접촉값만 바꿨습니다.

**과제 제출본과 다른 점:** 원래 제출본의 책상 접촉값은 `kp=1e7`, `kd=1`이었고, 상자에는 접촉값을 따로 지정하지 않았습니다. 이 저장소에서는 상자가 가라앉는 문제 때문에 책상과 상자 모두 `kp=1e5`, `kd=1000`으로 바꿨습니다.

## 실행 방법

Ubuntu 22.04와 ROS 2 Humble 기준입니다.

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-robot-state-publisher \
  python3-colcon-common-extensions

source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/doyoonmin/rrbot-static-equilibrium.git
cd ~/ros2_ws && colcon build --packages-select rrbot_sim
source install/setup.bash
ros2 launch rrbot_sim rrbot_simulation.launch.py
```

미는 힘이나 게인은 노드 파라미터로 바꿀 수 있습니다. 예: `push_force`, `kp1`, `kd1`

## 파일

```
rrbot_sim/
├── config/rrbot_controllers.yaml       컨트롤러 설정
├── launch/rrbot_simulation.launch.py   Gazebo, 컨트롤러, 제어 노드 순서대로 실행
├── models/                             로봇팔, 책상, 상자 (SDF)
├── rrbot_sim/static_equilibrium_controller.py   토크 제어 노드
├── urdf/rrbot.urdf                     ros2_control 인터페이스
└── worlds/rrbot_world.world
```

## 한계

- 3단계는 힘만 제어하고 위치는 붙잡지 않습니다. 접촉이 떨어지면 팔이 멈추지 않습니다.
- 접촉값은 미는 힘 2 N에서 맞춘 것입니다. 5 N에서는 예상대로 미끄러지지만, 최대 정지 마찰력보다 작은 3 N에서도 상자가 초당 약 1.3 mm씩 밀립니다.
- 제어가 시작되기 전 약 1초 사이에 팔이 처져 상자 윗면에 닿습니다. 단계 시간도 시뮬레이션 시작부터 계산되어, 1단계는 실제로 약 2초 동안 실행됩니다.
- 가끔 시작 직후 제어 노드가 관절 상태를 늦게 받습니다. 한 번은 끝까지 받지 못해 팔이 떨어졌고, 원인은 확인하지 못했습니다.
- 시뮬레이션만 했고, 실제 로봇에서는 검증하지 않았습니다.
- Gazebo Classic은 지원이 끝난 버전입니다.

## 도구 사용

코드 정리와 문서 작성에 AI 도구(Claude)를 사용했습니다.
