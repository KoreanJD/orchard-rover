# 소프트웨어 구조와 상태 머신

작업 번호: [WBS](productization-wbs.md) G1, G2, G4, G5, G6, G13 · 목표: [설계 목표와 QA 기준](design-targets-qa.md)

1차 운용은 원격 조작(S20)이다. 자율 주행과 인지(G7~G9)는 2차이며 아래 그림에서 점선으로 표시했다. 지금 있는 것은 상태 머신, 개발 환경, CI, `ros2_control` 하드웨어 인터페이스와 기동 패키지(6절), 팔 경로 계획 시험(7절), 하드웨어 없는 시뮬레이션(8절)이다. `teleop_bridge`, `safety_supervisor` 등 나머지 노드는 아직 없다. 노드 이름, 토픽, 주기는 G3, G11을 진행하며 바뀔 수 있는 제안이다.

## 1. 안전 계층

정지 기능은 세 층으로 나눈다. 아래 층은 위 층이 멈춰도 동작해야 한다.

| 층 | 구현 | 담당 | 기준 | 반응 |
|---|---|---|---|---|
| 배선 회로 | 안전 릴레이, 접촉기, 전원 차단 시 체결되는 브레이크 | E5 | S19 0.5초 | 동력 차단, 브레이크 체결 |
| MCU 워치독 | 펌웨어 | G3 | 통신 끊김 100 ms | 구동 정지 |
| SW 감독 | `orchard_rover/state_machine.py` | G1 | G11 200 ms | 지령 허가 해제, 감속 정지 |

상태 머신은 SBC의 일반 프로세스로 돌기 때문에 단독으로 안전 기능이 되지 않는다. 비상정지 입력을 소프트웨어로 처리해 동력을 끊는 경로를 만들지 않는다. 상태 머신은 하드웨어가 이미 끊은 뒤의 상태를 맞추고, 재시작 순서를 통제한다.

## 2. 노드 구성

```mermaid
flowchart LR
    subgraph OP[조작자]
        PENDANT[휴대용 조작기 G11]
        WESTOP[무선 비상정지 장치]
    end

    subgraph SBC[SBC, ROS 2 Jazzy]
        TELEOP[teleop_bridge<br/>신호 수신, 주기 감시]
        SUP[safety_supervisor<br/>state_machine.py 호출]
        TILT[tilt_limiter G10]
        MUX[command_gate<br/>허가 없으면 지령 0]
        SERVO[moveit_servo<br/>팔 원격 지령]
        TIPLIM[tip_speed_limiter<br/>팔 끝 속도 S4]
        DRIVE[6륜 주행 컨트롤러]
        TOOL[tool_node<br/>전동 가위 H2]
        CM[ros2_control<br/>controller_manager G4]
        LOG[rosbag2, foxglove_bridge G12]
        NAV[orchard_autonomy 열 따라가기·덮기 계획 G7<br/>robot_localization]
        PERCEPT[인지 G8, G9]
    end

    subgraph MCU[MCU G3]
        FW[CAN 게이트웨이, 워치독, 입출력]
    end

    subgraph HW[구동부와 안전 회로]
        HUB[허브 컨트롤러 6개 F5]
        JOINT[관절 드라이버 6개 F4]
        ESTOP[안전 릴레이, 접촉기, 브레이크 E5]
        SENS[IMU, 충전기 감지, 툴 잠김, 전원 피드백]
        BMS[배터리, BMS E2]
    end

    PENDANT -->|조작, 신호| TELEOP
    TELEOP -->|heartbeat, 요청| SUP
    TELEOP -->|속도 지령| MUX
    TILT -->|tilt_ok| SUP
    SUP -->|Outputs| MUX
    SUP -->|tool_power| TOOL
    SUP -->|상태, 이유| PENDANT
    MUX --> DRIVE
    MUX --> SERVO
    DRIVE --> CM
    SERVO --> TIPLIM
    TIPLIM --> CM
    CM <-->|CAN| FW
    TOOL --> FW
    FW <-->|CAN| HUB
    FW <-->|CAN| JOINT
    SENS --> FW
    BMS --> FW
    FW -->|Inputs 재료| SUP
    FW -->|IMU| TILT
    WESTOP -.->|무선 안전 채널, SW 경유 없음| ESTOP
    ESTOP -->|동력 차단| HUB
    ESTOP -->|동력 차단| JOINT
    ESTOP -->|회로 상태 읽기| FW
    SUP --> LOG
    CM --> LOG

    NAV -.->|2차| MUX
    PERCEPT -.->|2차, 정지 요청| SUP
```

| 노드 | 역할 | 입력 | 출력 | 주기 |
|---|---|---|---|---|
| `teleop_bridge` | 조작기 신호를 ROS로 변환, 수신 여부 판단 | 무선 수신기 | 속도 지령, 요청, 수신 여부 | 50 Hz |
| `safety_supervisor` | `Inputs`를 모아 `StateMachine.step()` 호출. 판단은 하지 않음 | 수신 여부, CAN 상태, `tilt_ok` | `Outputs`, 상태, 거부 이유 | 50 Hz |
| `command_gate` | `Outputs`에 허가가 없으면 지령을 0으로 바꿈 | 지령, `Outputs` | 주행·팔 지령 | 지령 주기 |
| `tilt_limiter` | 경사에 따른 제한 판단 (G10) | IMU | `tilt_ok` | 50 Hz |
| `moveit_servo` | 팔 원격 조작 지령을 관절 지령으로 변환. G5에서 확정 | 팔 지령 | 관절 지령 | 100 Hz |
| `tip_speed_limiter` | 팔에서 가장 빠른 점이 S4 이내가 되도록 관절 지령 전체를 같은 비율로 줄임. `tip_speed.py` 호출 | 관절 지령, 관절 각도 | 관절 지령, 줄인 비율 | 100 Hz |
| `controller_manager` | 관절·주행 하드웨어 인터페이스 (G4). CAN 상대는 MCU 게이트웨이 하나 (6절) | 관절·휠 지령, 조작자 입력 | SBC 링크 CAN 프레임 | 100 Hz |
| `tool_node` | 전동 가위 작동 | `tool_power`, 작동 지령 | 툴 출력 | 50 Hz |
| `rosbag2`, `foxglove_bridge` | 기록과 원격 진단 (G12) | 모든 상태 토픽 | 파일, 화면 | - |

**ROS 의존 분리**: `state_machine.py`는 표준 라이브러리만 쓴다. `safety_supervisor`는 값을 옮기기만 하는 얇은 래퍼로 만들어, 안전 판단을 ROS 없이 시험한다.

**팔 끝 속도 (S4)**: 제어기가 자세별로 제한한다(2026-11-06 결정). 1차 원격 조작 지령은 계획기를 거치지 않으므로 `moveit_servo`와 하드웨어 사이의 `tip_speed_limiter`가 모든 관절 지령에 적용한다. 계획 경로를 쓰게 되면 MoveIt의 `LimitMaxCartesianLinkSpeed` 어댑터를 함께 쓸 수 있고, 이때는 URDF에 툴 끝 링크를 추가해야 한다(현재 `tool0`은 플랜지 위치, G5). 이 제한은 SBC 프로세스에서 도는 동작 목표용이고 안전 기능이 아니다. 관절별 최고 속도는 드라이버 설정에도 넣어 SBC 고장 시 상한으로 삼는다(G3, G4).

## 3. 상태 머신

코드: `orchard_rover/state_machine.py`, 시험: `tests/test_state_machine.py`. 아래 표와 그림이 코드와 같은지 시험이 확인한다. 코드를 고치면 `mermaid_state_diagram()` 출력과 `STATE_SPECS`로 이 절을 갱신한다.

그림에서 `ESTOP`은 모든 상태에서, `FAULT`는 `ESTOP`을 뺀 모든 상태에서 들어온다.

```mermaid
stateDiagram-v2
    [*] --> BOOT
    ARM_STOW --> ESTOP
    ARM_STOW --> FAULT
    ARM_STOW --> IDLE
    ARM_STOW --> SAFE_STOP
    ARM_WORK --> ARM_STOW
    ARM_WORK --> ESTOP
    ARM_WORK --> FAULT
    ARM_WORK --> IDLE
    ARM_WORK --> SAFE_STOP
    BOOT --> CHARGING
    BOOT --> ESTOP
    BOOT --> FAULT
    BOOT --> IDLE
    CHARGING --> BOOT
    CHARGING --> ESTOP
    CHARGING --> FAULT
    DRIVE --> ESTOP
    DRIVE --> FAULT
    DRIVE --> IDLE
    DRIVE --> SAFE_STOP
    ESTOP --> BOOT
    FAULT --> BOOT
    FAULT --> ESTOP
    IDLE --> ARM_STOW
    IDLE --> ARM_WORK
    IDLE --> CHARGING
    IDLE --> DRIVE
    IDLE --> ESTOP
    IDLE --> FAULT
    IDLE --> TOOL_CHANGE_PREP
    SAFE_STOP --> ESTOP
    SAFE_STOP --> FAULT
    SAFE_STOP --> IDLE
    TOOL_CHANGE --> BOOT
    TOOL_CHANGE --> ESTOP
    TOOL_CHANGE --> FAULT
    TOOL_CHANGE_PREP --> ESTOP
    TOOL_CHANGE_PREP --> FAULT
    TOOL_CHANGE_PREP --> TOOL_CHANGE
```

| 상태 | 목적 | 진입 조건 | 이탈 조건 | 안전 상태 |
|---|---|---|---|---|
| `BOOT` | 시동 점검 | 전원 투입, 또는 RESET, TOOL_CHANGE_DONE, CHARGE_DONE | 점검 통과 시 IDLE, 충전기가 연결되어 있으면 CHARGING. 시간 초과나 고장은 FAULT | `FAULT` |
| `IDLE` | 대기. 동력은 있으나 지령 불가, 브레이크 체결 | BOOT 통과, 정지 후 REQUEST_IDLE, 복귀 완료, RESUME | 요청별 조건을 만족한 DRIVE, ARM_WORK, ARM_STOW, TOOL_CHANGE_PREP. 충전기 연결 시 CHARGING | `FAULT` |
| `DRIVE` | 원격 주행 (S20). 팔 운반 자세 필수 (S9) | IDLE 에서 REQUEST_DRIVE. 팔 운반 자세, 휠과 팔 정지, 통신 정상, 경사 정상, 충전기 없음, 툴 전원 없음 | 휠 정지 후 REQUEST_IDLE. 통신 끊김, 팔 이탈, 충전기 연결, 경사 초과는 SAFE_STOP | `SAFE_STOP` |
| `ARM_WORK` | 차체 정지 상태의 원격 팔 작업과 전동 가위 사용 | IDLE 에서 REQUEST_ARM. 휠 정지, 통신 정상, 경사 정상, 충전기 없음, 툴 잠김 | REQUEST_STOW, 팔 정지 후 REQUEST_IDLE. 통신 끊김, 휠 움직임, 충전기 연결, 경사 초과는 SAFE_STOP | `SAFE_STOP` |
| `ARM_STOW` | 팔을 운반 자세로 복귀. 툴 전원 차단 | ARM_WORK 또는 IDLE 에서 REQUEST_STOW. 휠 정지, 통신 정상, 경사 정상, 충전기 없음 | 운반 자세 도달과 팔 정지 시 IDLE. 통신 끊김, 휠 움직임, 충전기 연결, 경사 초과, 시간 초과는 SAFE_STOP | `SAFE_STOP` |
| `TOOL_CHANGE_PREP` | 툴 교체 전 동력과 툴 전원 차단 확인 (H4) | IDLE 에서 REQUEST_TOOL_CHANGE. 팔 운반 자세, 휠과 팔 정지, 충전기 없음 | 동력과 툴 전원 피드백이 모두 꺼지면 TOOL_CHANGE. 시간 초과는 FAULT | `FAULT` |
| `TOOL_CHANGE` | 사람이 툴을 교체. 전원 없음 (H4) | TOOL_CHANGE_PREP 에서 전원 차단 확인 | 툴 잠김과 충전기 없음을 확인한 TOOL_CHANGE_DONE 은 BOOT. 전원이 다시 잡히면 FAULT | `FAULT` |
| `CHARGING` | 충전. 모든 동작 금지 (E6) | IDLE 또는 BOOT 에서 충전기 연결 감지, 휠과 팔 정지 | 충전기 분리 후 CHARGE_DONE 은 BOOT. 분리만으로는 나가지 않음. 차단 시간 뒤에도 전원이 있으면 FAULT | `FAULT` |
| `SAFE_STOP` | 감속 정지 후 정지 유지. 복구 가능 | 동작 상태에서 통신 끊김, S9·E6 위반, 경사 초과, 복귀 시간 초과 | 모두 정상이고 정지한 뒤 RESUME 은 IDLE. 정지 시간 초과는 FAULT | `FAULT` |
| `ESTOP` | 비상정지 래치. 동력 차단, 브레이크 체결 | 모든 상태에서 비상정지 작동 | 비상정지 해제와 휠·팔 정지를 확인한 RESET 만 BOOT. 해제만으로는 나가지 않음 | `ESTOP` |
| `FAULT` | 고장 래치. 동력 차단, 브레이크 체결 | ESTOP 을 뺀 모든 상태에서 고장 보고, 또는 안전 상태 진입 실패 | 고장 해소, 비상정지 해제, 휠·팔 정지를 확인한 RESET 은 BOOT. 비상정지는 ESTOP | `FAULT` |

`FAULT`와 `ESTOP`의 안전 상태가 자기 자신인 것은 더 안전한 상태가 없다는 뜻이다. `FAULT`에서 비상정지를 누르면 `ESTOP`으로 간다.

**상태별 출력** (`O`는 허가, `-`는 차단 또는 체결)

| 상태 | 동력 | 주행 | 팔 | 툴 전원 | 브레이크 해제 | 감속 정지 |
|---|---|---|---|---|---|---|
| `BOOT` | - | - | - | - | - | - |
| `IDLE` | O | - | - | - | - | - |
| `DRIVE` | O | O | - | - | O | - |
| `ARM_WORK` | O | - | O | O | O | - |
| `ARM_STOW` | O | - | O | - | O | - |
| `TOOL_CHANGE_PREP` | - | - | - | - | - | - |
| `TOOL_CHANGE` | - | - | - | - | - | - |
| `CHARGING` | - | - | - | - | - | - |
| `SAFE_STOP` | O | - | - | - | - | O |
| `ESTOP` | - | - | - | - | - | - |
| `FAULT` | - | - | - | - | - | - |

**판단 순서**: 한 주기에 비상정지, 고장, 상태별 감시, 조작자 요청 순으로 본다. 전이는 주기당 한 번이다. 감시가 전이를 일으킨 주기의 요청은 거부한다.

**입력 규칙**: `Inputs`에는 기본값이 없다. 값을 빠뜨리면 안전한 값으로 채워지는 대신 예외가 난다. 센서 값의 신뢰성(고착, 단선)은 B6, G3에서 다룬다.

### 금지 전이

| 금지 | 근거 | 동작 | 시험 이름 접두사 |
|---|---|---|---|
| 팔 전개 중 주행 | S9 | `REQUEST_DRIVE` 거부. 주행 중 팔이 운반 자세를 벗어나면 `SAFE_STOP`. `ARM_WORK`에서 `DRIVE`로 가는 전이 없음. 팔 작업 중 휠이 움직여도 `SAFE_STOP` | `test_s9_` |
| 비상정지 후 자동 재시작 | S19 | 해제만으로 나가지 않음. `RESET`은 비상정지 해제와 정지를 확인하고 `BOOT`로만 감 | `test_estop_`, `test_only_reset_`, `test_reset_` |
| 통신 끊김 후 계속 동작 | G11 | `SAFE_STOP` 진입. 통신이 돌아와도 `RESUME` 전까지 유지 | `test_comms_` |
| 충전 중 동작 | E6 | 동력 차단. 모든 동작 요청 거부. 분리만으로 나가지 않음. 동작 중 충전기 연결은 `SAFE_STOP` | `test_e6_` |
| 전원이 켜진 채 툴 교체 | H4 | 전원 피드백이 모두 꺼져야 `TOOL_CHANGE` 진입. 차단 실패나 교체 중 전원 감지는 `FAULT` | `test_h4_` |

표에 없는 상태·요청 조합은 모두 거부한다. 시험은 전체 조합을 돌리고, 임의 입력 10만 주기(씨앗 20개)에서 불변 조건을 확인한다. 코드 결함으로 표에 없는 전이를 시도하면 `FAULT`로 간다.

### 통신 끊김 시간 예산

| 구간 | 값 | 비고 |
|---|---|---|
| 마지막 신호가 다음 주기에 읽힐 때까지 | 최대 20 ms | 주기 1회 |
| 끊김 판정 (150 ms 이상 신호 없음) | 150 ms + 주기 올림 10 ms | 150 ms 뒤 첫 주기 |
| 합계: `SAFE_STOP` 진입까지 | 최대 180 ms | 시험으로 확인 |
| 남은 여유 | 20 ms | CAN 전달. J7에서 측정 |

`Timing`은 판정 시간과 주기 2회의 합이 200 ms를 넘으면 예외를 낸다. 주기가 150 ms 이상 멈췄다 돌아오면 그 주기의 신호를 믿지 않고 끊김으로 본다. 프로세스가 아예 멈추면 이 코드는 동작할 수 없으므로 MCU 워치독(G3)이 막는다.

**G11 해석 (사용자 확인 필요)**: 시험은 200 ms 안에 `SAFE_STOP`에 들어가 지령 허가가 끊기는 것을 확인한다. 차체가 200 ms 안에 멈춘다는 뜻은 아니다. 1 m/s에서 200 ms 안에 멈추려면 5.1 m/s²가 필요해 μ 0.4의 최대 감속 3.9 m/s²를 넘는다. S12의 정지 거리 0.5 m는 1.0 m/s² 감속이면 되므로 약 1초가 걸린다. G11의 "정지"를 "정지 동작 시작"으로 보고 정지 거리는 S12로 판정한다. [안전 기능 명세](safety-functions.md)의 SF-02와 같은 해석이다.

### 아직 정하지 않은 것

| 항목 | 현재 처리 | 정할 곳 |
|---|---|---|
| S5 "작업 중 0.5 m/s"와 S9의 관계 | 팔을 접고 이동하는 저속 구간으로 해석. 속도 한계는 상태 머신에 없음 | G4, G11 |
| 툴 교체 자세 | 운반 자세에서만 허용 | H4, L1 |
| `RESET`, `RESUME`을 원격으로 허용할지 | 입력원을 구분하지 않음. 비상정지 `RESET`은 로봇 옆에서만 하는 것이 안전함 | B5, G11 |
| 동력 차단 시 팔 유지 | 브레이크 체결을 전제. J1, J4~J6 정전 유지는 D9 미달 | D9, E5 |
| 정지 후 브레이크 체결 순서 | `stop_ramp`와 브레이크 출력만 정의. 순서는 하위 층 | C9, G3 |
| 시간 값 (복귀 30초, 차단 1초, 정지 3초, 시동 30초) | 잠정 | J7 |
| 기울기 기준 (SF-05는 상태별로 15°, 18°로 다름) | `tilt_ok` 하나로 받음. 상태에 맞는 기준은 `tilt_limiter`가 적용 | G10 |

## 4. 개발 환경 (G2)

```bash
bash docker/build.sh
```

Ubuntu 24.04, ROS 2 Jazzy, WBS 3절의 로봇 패키지(Nav2, `robot_localization`, `ros_gz_sim`, rosbag2, MoveIt 2, `ros2_control`, `ros2_controllers`, `gz_ros2_control`, `canopen_ros2_control`, `foxglove_bridge`)와 `moveit_servo`, `can-utils`, ngspice, CadQuery 가상환경을 담는다. 이미지를 빌드한 뒤 `docker/verify.sh`로 패키지 존재, `rclpy`, Gazebo, CadQuery, 상태 머신 시험을 확인한다.

저장소를 연결해 쓰는 방법은 다음과 같다.

```bash
docker run --rm -it -v "$PWD:/workspace" orchard-rover-dev
```

- `python3`, `ros2`, `colcon`은 시스템 Python을 쓴다. `python`, `pytest`는 `/opt/orchard-venv`를 쓴다. numpy 충돌을 막으려고 나누었다.
- Zephyr, KiCad, Fusion, FreeCAD는 넣지 않았다. 이들은 WBS 3절대로 WSL이나 Windows에서 쓴다.
- GUI(Gazebo 화면, RViz)와 CAN 장치 연결은 설정하지 않았다. G4, G6에서 필요할 때 추가한다.

**고정한 것**: 베이스 이미지 다이제스트, `ros2-apt-source` 버전과 체크섬, `docker/constraints.txt`의 pip 버전. **고정하지 않은 것**: ROS와 Ubuntu apt 패키지는 저장소의 최신판을 받는다. 시간이 지나면 같은 Dockerfile에서 다른 버전이 나올 수 있다. 완전히 고정하려면 ROS 스냅샷 저장소를 쓴다.

pip 버전을 갱신하려면 `docker/constraints.txt`의 고정 줄을 비우고 빌드한 뒤 다음 출력을 넣고 시험을 다시 돌린다.

```bash
docker run --rm orchard-rover-dev /opt/orchard-venv/bin/pip freeze --exclude-editable
```

## 5. 시험 분리와 CI (G13)

```bash
.venv/Scripts/python.exe -m pytest -m "not slow"
```

```bash
.venv/Scripts/python.exe -m pytest -m slow
```

`tests/conftest.py`가 실측 시간으로 고른 시험에 `slow` 마커를 자동으로 붙인다. 시험 파일은 고치지 않는다. 준비와 실행을 합쳐 3초 이상인 시험이 느린 쪽이다. 모듈 고정구를 공유하는 `test_motion.py`, `test_urdf.py`는 파일 전체를 느린 쪽으로 둔다. 일부만 고르면 빠른 쪽도 고정구 비용을 내기 때문이다.

| 측정 (2026-11-06, 다른 작업이 함께 돌던 PC) | 시험 수 | 시간 |
|---|---|---|
| 분리 전 전체, Windows `.venv` | 73 | 626초 |
| 빠른 시험, Windows `.venv` | 532 | 20초 |
| 빠른 시험, 개발 컨테이너 | 532 (3개 생략) | 18초 |
| 느린 시험, Windows `.venv` (25개 시점) | 25 | 612초 |
| 느린 시험, 깨끗한 Ubuntu 24.04 컨테이너 (26개 시점) | 26 | 503초 |

느린 시험은 지금 33개다. 나중에 옮긴 7개는 합쳐 약 50초이며, 33개를 한 번에 돌려 재지는 않았다. 생략 3개는 `test_power_budget.py`의 WSL ngspice 시험이다. GitHub 러너에서는 아직 돌리지 않았다.

빠른 쪽에는 판재 DXF처럼 CadQuery를 쓰지만 3초 미만인 시험도 들어 있다. "계산만"이 아니라 "빠른 시험"이라는 뜻이다. 빠른 쪽 시험 수의 대부분은 임의 조합을 도는 `test_state_machine.py`의 230개다.

**느린 시험 시간의 대부분**: `test_every_part_supported_from_frame` 274초, `test_fk_matches_cad_pose` 3개 합 143초, `test_frame_members_are_profiles_without_overlap` 58초. 전체 시간을 줄이려면 이 셋을 먼저 본다.

**CI**: `.github/workflows/ci.yml`이 PR, `main` 푸시, 수동 실행에서 빠른 시험과 느린 시험을 별도 작업으로 돌린다. Q9가 PR마다 전체 pytest를 요구하므로 느린 시험도 PR에서 돌린다. 빠른 시험 단계는 5분이 넘으면 실패해 G13 기준을 지킨다. 가상환경을 `pyproject.toml`과 `docker/constraints.txt`의 해시로 캐시해 cadquery를 매번 설치하지 않는다. Python은 개발 컨테이너와 같은 3.12를 쓴다.

**새 시험**: 기본은 빠른 쪽이다. CI 로그의 느린 순서 목록에서 3초가 넘는 시험이 보이면 `tests/conftest.py`에 추가한다.

## 6. ROS 2 패키지와 하드웨어 인터페이스 (G4)

`ros/` 아래 두 패키지가 있다. 팔 URDF 패키지(`output/urdf/orchard_rover_description`, `urdf_export.py` 생성물)와 함께 WSL에서 빌드한다. 빌드 산출물은 저장소 밖(`~/orchard_ws`)에 둔다.

```bash
source /opt/ros/jazzy/setup.bash && cd ~/orchard_ws
colcon --log-base log build --base-paths /mnt/d/orchard-rover/ros /mnt/d/orchard-rover/output/urdf \
  --build-base build --install-base install
colcon --log-base log test --base-paths /mnt/d/orchard-rover/ros --packages-select orchard_hw \
  --build-base build --install-base install
```

| 패키지 | 내용 |
|---|---|
| `orchard_hw` (C++) | `ros2_control` 플러그인 `orchard_hw/OrchardSystem`. 팔 6 관절 위치 지령, 휠 6개 속도 지령, 100 Hz. **CAN 상대는 MCU 하나다** (`hardware/can/orchard_sbc.dbc`). ROS 없는 핵심 (`codec`, `keep_out`, `can_bus`, `link`), 모의 MCU 게이트웨이 (`MockMcu`), gtest 3개 (19개 시험), 시험 실행 파일 `orchard_hw_bench` |
| `orchard_bringup` (Python) | `description.py` (팔 URDF + 휠 6개 + `<ros2_control>`), `config/hardware.toml` (관절 번호, VESC 번호, 휠 반경·트랙, MCU 쪽 감속비·부호 참고값), `config/controllers.yaml`, `control.launch.py`, `smoke_test` |

### SBC ↔ MCU 구조 (2026-11-08 결정, `잠정`)

SBC는 관절·휠 드라이버와 직접 통신하지 않는다. MCU(STM32G474, MCB 보드)가 FDCAN1(차체, 절연), FDCAN2(팔, 절연), FDCAN3(SBC 링크)를 갖고, SBC는 CAN 1개(SocketCAN)로 FDCAN3에만 붙는다. MCU는 SBC 지령을 안전 코어(`orc_safety.c`)로 받아 허가·제한·대체한 뒤 게이트웨이(`firmware/core/src/orc_gateway.c`)가 MKS·VESC 프레임으로 바꿔 보낸다. 드라이버 피드백도 게이트웨이가 모아 SBC로 돌려준다.

| 이유 | 내용 |
|---|---|
| 안전 기능이 MCU에 있다 | 정지 범주 C(주행 즉시, 팔 190 ms 감속), 워치독(KW 펄스, IWDG), 관절 한계 거부(SF-07), 조작 링크 판정(G11 SW 경로)이 MCU 코어에 있다. SBC가 드라이버를 직접 몰면 정지 중에도 SBC 지령이 드라이버에 닿는다 |
| SBC CAN 인터페이스가 하나다 | MCB 보드는 SBC 쪽 CAN 1개만 내준다 ([MCU 보드](mcu-board.md), [보드 설계](board-design.md)) |
| 부하 | 차체 21.09 %, 팔 18.34 %, SBC 링크 14.11 %. 모두 F6 40 % 안. 한 버스에 다 올리면 53.07 %로 넘는다 |

**SBC가 쓰는 프레임** (`orchard_sbc.dbc`, 1 Mbit/s, 표준 ID)

| 방향 | 프레임 | 주기 | 내용 |
|---|---|---|---|
| SBC → MCU | `SBC_OP_ARM_A`, `SBC_OP_ARM_B` | 100 Hz | 관절 목표각 J1~J3, J4~J6 (0.01°, ROS 부호). A 다음 B가 와야 한 지령 |
| SBC → MCU | `SBC_OP_DRIVE` | 50 Hz | 조작자 요청(0 → n 변화), 데드맨, 툴 누름, `op_age`, 차체 `v` (m/s), `w` (rad/s) |
| SBC → MCU | `SBC_HEARTBEAT` | 50 Hz | `ros2_control` 프로세스 생존. MCU 60 ms 판정 (G3) |
| SBC → MCU | `SBC_LOG_REQ` | 사건 | 기록 다시 받기 (구성 때 최근 32개) |
| MCU → SBC | `MCU_JOINT_A`, `MCU_JOINT_B` | 100 Hz | 관절 위치 (0.01°, ROS 부호). **새 메시지** |
| MCU → SBC | `MCU_WHEEL_A`, `MCU_WHEEL_B` | 100 Hz | 휠 속도 (0.001 rad/s, ROS 부호). **새 메시지** |
| MCU → SBC | `MCU_DRIVER` | 100 Hz | 드라이버별 피드백 끊김(`*_stale`), 고장 비트, 가장 뜨거운 FET 온도와 번호, 팔 지령 거부 수. **새 메시지** |
| MCU → SBC | `MCU_STATUS` | 50 Hz | MCU 상태, 원인, 상태 비트, 표시등 |
| MCU → SBC | `MCU_SNAPSHOT`, `MCU_LOG_A/B` | 10 Hz, 사건 | 전압·전류·온도, 사건 기록 (G12) |

새 메시지 5개는 하드웨어 인터페이스가 관절 위치와 휠 속도, 드라이버별 오류를 받으려면 필요해서 DBC와 펌웨어 메시지 표(`orc_msg_table`)에 함께 넣었다. 모두 E2E(롤링 카운터 + CRC-8)를 쓴다. 기존 SBC 송신 메시지는 바꾸지 않았다.

### 노드, 토픽, 주기

| 노드 | 주기 | 입력 | 출력 | 상태 |
|---|---|---|---|---|
| `controller_manager` (`ros2_control_node`) + `OrchardSystem` | 100 Hz | 컨트롤러 지령, GPIO `orchard_link` 조작자 입력 | CAN 프레임 (SBC 링크) | 빌드됨. 수명 주기는 `orchard_hw_bench`로 확인 |
| `joint_state_broadcaster` | 100 Hz | 상태 인터페이스 | `/joint_states`, `/dynamic_joint_states` (관절별 `fault`, GPIO `orchard_link`) | 설정 |
| `arm_controller` (`JointTrajectoryController`) | 100 Hz | `/arm_controller/follow_joint_trajectory`, `~/joint_trajectory` | 관절 위치 지령 | 설정 |
| `base_controller` (`DiffDriveController`, 6륜 스키드) | 100 Hz, 오도메트리 50 Hz | `/base_controller/cmd_vel` (`TwistStamped`) | 휠 속도 지령, `/base_controller/odom`, tf | 설정. `cmd_vel_timeout` 0.2 s (G11) |
| `robot_state_publisher` | 상태 변화 시 | `/joint_states` | `/tf` | 설정 |

`command_gate`, `tip_speed_limiter`, `moveit_servo`는 컨트롤러 앞에 붙는다 (2절 그림). 아직 없다.

**조작자 입력 경로**: `SBC_OP_DRIVE`는 조작자 요청·데드맨과 주행 지령을 한 프레임에 싣고, 송신자는 하드웨어 인터페이스 하나다. `teleop_bridge`는 GPIO 명령 인터페이스 `orchard_link/{request, deadman, tool_hold, op_seq, op_age_ms, sbc_state}`에 쓴다(GPIO 컨트롤러 경유, 아직 없음). `op_seq`는 조작 패킷마다 바꾸고 `op_age_ms`는 그 패킷이 SBC에 도착한 뒤 지난 시간이다. 하드웨어 인터페이스는 `op_seq`가 바뀐 뒤 지난 시간을 더해 `op_age`로 보낸다. 아무도 쓰지 않으면 데드맨 놓음, `op_age` 255라 MCU가 움직이지 않는다. 모의 MCU에서만 `mock_operator = true`가 데드맨을 대신 누른다(실제 버스에서는 무시하고 오류 로그).

**GPIO 상태 `orchard_link`**: `ok`, `fault_bits`, `keep_out`, `keep_out_count`, `mcu_state`, `mcu_cause`, `mcu_cause_detail`, `mcu_flags`, `mcu_arm_rejects`, `mcu_log_count`, `v_bus`. MCU 기록(`MCU_LOG_A/B`)은 `read()`에서 로그로 찍는다(고장·거부·워치독은 경고).

### CAN과 부호 규약

프레임은 `hardware/can/orchard_sbc.dbc`를 따른다. `orchard_hw/test/data/golden_frames.csv`를 Python(cantools + DBC, E2E CRC는 `orchard_rover.can_bus.e2e_crc`)이 만들고, C++ gtest와 `tests/test_ros_golden.py`가 같은 바이트인지 본다. 기준 벡터는 SBC 링크의 14개 메시지 ID를 모두 덮는다. DBC가 바뀌면 이 pytest가 실패하므로 `make_golden.py`로 다시 만들고 gtest를 돌린다. MKS·VESC 프레임은 MCU 쪽이라 `tests/test_firmware_core.py`가 펌웨어 인코더와 `orchard.dbc`를 대조한다.

| 구간 | 관절 | 휠 |
|---|---|---|
| ROS ↔ SBC 링크 | ROS 각도 + = URDF 축 둘레 오른손 회전 (J2·J3·J5 + = 들어 올림). 링크는 0.01° 정수 | ROS 휠 속도 + = 전진 (좌우 같음, 휠 축 +Y). 지령은 왼쪽·오른쪽 평균에서 `v = r(ωl + ωr)/2`, `w = r(ωr − ωl)/트랙` (r 0.125 m, 트랙 1.058 m). 피드백은 휠별 0.001 rad/s |
| MCU ↔ 드라이버 | MKS F5 절대 위치: 카운트 = sign × (각도 − offset) × 감속비 × 16384 / 360°. 0x31 엔코더는 거꾸로 바꿔 보고 | VESC SET_RPM: 모터 ERPM = sign × 휠 ERPM. 오른쪽 sign −1 (거울 배치). STATUS ERPM은 거꾸로 바꿔 보고 |

모든 sign, offset, 극쌍은 `잠정`이고 **MCU에만 있다** (`firmware/core/include/orc_config.h`의 `ORC_JOINT_SIGN`, `ORC_JOINT_OFFSET_CDEG`, `ORC_JOINT_RATIO`, `ORC_WHEEL_SIGN`). `hardware.toml`의 같은 값은 참고용이며 `tests/test_firmware_core.py`가 둘이 같은지 확인한다. 조립 후 관절별로 작은 각도를 지령해 방향을 보고 둘을 함께 고친다 (J 시험). 펌웨어 호스트 시험 `test_gateway_*`가 관절 + → 모터 −(sign −1), 오른쪽 휠 거울 부호, 피드백 역변환을 확인한다.

**SBC 쪽 처리**: 금지 구역(KF·KR) 거부는 SBC에 남겼다(안전 기능이 아니라 지령 선별이다. MCU는 관절 한계 SF-07만 본다). 판정은 0.01°로 자른 값, 즉 MCU로 실제 나가는 값으로 한다. MCU는 F5를 관절별 사양 속도로 보내므로 큰 지령 변화를 그대로 넘기면 관절마다 도착 시각이 달라 실제 경로가 구역을 가로지를 수 있다(벤치에서 확인). 그래서 SBC가 한 주기 변화를 가장 느린 관절의 최고 속도에 맞춰 모든 관절을 같은 비율로 줄인다. 정상 궤적에는 영향이 없다. 관절 속도는 MCU 위치(0.01°)를 5주기 차분해 만든다(분해능 0.2 °/s, `stopped_velocity_tolerance` 0.01 rad/s = 0.57 °/s 안). 6 관절 위치를 모두 받기 전에는 팔 지령을 보내지 않는다.

### 오류 전달

| 고장 | 판정 | 전달 |
|---|---|---|
| 드라이버 피드백 끊김 | MCU가 관절 0x31 또는 휠 STATUS 50 ms 없음을 판정해 `MCU_DRIVER.*_stale` 비트로 알림 | 관절·휠 `fault` TIMEOUT (래치) → `read()`가 ERROR → `controller_manager`가 하드웨어를 비활성화하고 컨트롤러를 멈춤. MCU 자신은 같은 50 ms에 안전 정지(팔 끊김은 CAT0)로 들어가므로 SBC 전달을 기다리지 않는다 |
| MCU 링크 끊김 | `MCU_JOINT`·`MCU_WHEEL` 5주기 (50 ms), `MCU_STATUS` 6주기 (60 ms) 없음 | 관절·휠 TIMEOUT, 링크 TIMEOUT. 같음 |
| E2E 오류 | 같은 ID의 MCU 프레임 CRC 오류 3번 연속. 카운터가 그대로인 프레임은 버림 | 링크 CHECKSUM |
| 드라이버 보고 | `MCU_DRIVER.joint_fault`, `wheel_fault` | 관절·휠 DRIVER |
| 과열 | `MCU_DRIVER.temp_fet_max` > 80 °C (`잠정`, MCU 고장 판정 85 °C보다 먼저) | 해당 휠 OVER_TEMP |
| MCU 고장 상태 | `MCU_STATUS.state` = FAULT | 링크 MCU_FAULT |
| 전송 실패 | SocketCAN 쓰기 실패 (버스 오프) | 링크 BUS_WRITE, `write()`가 ERROR |
| MCU 안전 정지 (복구 가능) | `MCU_STATUS.state` = SAFE_STOP_CAT0/1 | 고장이 아님. GPIO `mcu_state`, `mcu_cause`로 알림 |
| MCU 지령 거부 (SF-07) | `MCU_DRIVER.arm_rejects` 증가 | 고장이 아님. GPIO `mcu_arm_rejects` |
| 금지 구역 지령 | 지령 자세가 KF·KR | 고장이 아님. 마지막 허용 지령을 유지하고 GPIO `keep_out`, `keep_out_count`로 알림 |

이 경로는 소프트웨어 감독이다. 동력 차단은 배선 회로(1절)가 한다.

### 지연 (SBC → MCU → 드라이버)

게이트웨이 구조는 지령과 피드백에 MCU 한 단계를 더한다. 펌웨어 송신 일정은 10 ms를 10칸으로 나눠 관절 j·휠 j를 j번 칸에 보낸다([펌웨어 설계](firmware-design.md) 6절).

| 구간 | 값 | 근거 |
|---|---|---|
| SBC 프레임 송신 (`SBC_OP_ARM_A+B` 2개) | 약 0.3 ms | 1 Mbit/s, 프레임당 최악 135 bit |
| MCU 수신 → 코어 반영 | 1 ms 이하 | 1 ms 주기 |
| 코어 → 드라이버 프레임 | 최악 10 ms (해당 관절·휠 칸까지) | 펌웨어 호스트 시험 `GW_sbc_arm_cmd_to_mks_frame` 10 ms (6 관절 모두), `GW_sbc_drive_cmd_to_vesc_frame` 첫 휠 5 ms (6휠 모두는 칸 구조상 최악 11 ms) |
| **지령 추가 지연 합계** | **최악 약 11.4 ms, 평균 약 6 ms** (100 Hz 한 주기) | |
| 피드백 (드라이버 → `MCU_JOINT` → SBC 다음 `read()`) | MCU 단계 최악 10 ms 추가 | `GW_driver_feedback_to_sbc_frame` 10 ms |
| 드라이버 침묵 → `read()` ERROR | 최악 약 70 ms (MCU 판정 50 + `MCU_DRIVER` 10 + SBC 주기 10) | 이전 직접 구동 50 ms. 모의 MCU 벤치 30 ms (모의는 칸 맞춤이 단순함) |

요구값 대조 ([안전 기능 명세](safety-functions.md), [안전 회로](safety-circuit.md) 5절):

- **S19** (비상정지 → 제동 시작 0.2 s, 동력 차단·체결 0.5 s): 배선 회로만 쓰고 SBC·MCU·CAN을 지나지 않는다. 버튼 130 ms, 무선 175 ms 그대로다. 영향 없음.
- **G11** (링크 끊김 → 제동 시작 200 ms): 주 수단은 수신기 안전 출력(하드웨어 185 ms)이라 영향 없다. 소프트웨어 경로는 MCU가 `수신 시각 − op_age`로 60 ms에 판정하므로 SBC 전달 지연이 판정에 이미 들어 있다. 호스트 시험에서 SBC 프레임이 멈춘 뒤 VESC 제동 프레임까지 56 ms (`GW_sbc_frames_stop_to_vesc_brake_frame`), 스프링 체결까지 약 155 ms다. **조건: SBC가 보내는 `op_age`가 40 ms 미만이어야 한다** ([펌웨어 설계](firmware-design.md) 3절). 하드웨어 인터페이스는 `SBC_OP_DRIVE`를 50 Hz로 보내므로 `op_age`에 최대 약 20 ms(2주기)가 더해진다. 그래서 `teleop_bridge`는 조작 패킷을 받은 뒤 10 ms 안에 GPIO에 써야 한다(요구값, 노드 아직 없음).
- **G3** (내부 통신 끊김 → 안전 정지 100 ms): `SBC_HEARTBEAT`를 `ros2_control` 프로세스가 직접 보내므로 프로세스가 멈추면 MCU가 60 ms에 안전 정지한다(이전과 같음). SBC 쪽 MCU 끊김 판정은 50~60 ms다.
- 팔 지령 추적: 추가 지연 약 11 ms는 `JointTrajectoryController` 허용 오차(궤적 0.1 rad)에 비해 작다. 실측은 J7.

### 확인 결과 (2026-11-08, WSL Ubuntu 24.04, ROS 2 Jazzy, 게이트웨이 구조)

| 항목 | 결과 |
|---|---|
| colcon 빌드 | `orchard_hw`, `orchard_bringup`, `orchard_rover_description` 3개 성공, 경고 0 |
| gtest | 19개 통과. 코덱이 `orchard_sbc.dbc`와 같은 바이트 (42 행, 14개 ID 전부), E2E CRC·다른 ID 거부, C++ 금지 구역 = Python (1,058 자세), ROS 부호 왕복, 고장 전달 (드라이버 끊김, 휠 끊김, 드라이버 고장, 과열, MCU FAULT, 링크 끊김, CRC, 전송 실패), 프레임 수 = DBC 주기, 동기 속도 제한, 주기 계산 2.8 µs (모의 MCU) |
| `orchard_hw_bench` (25 s, 벽시계 100 Hz, 모의 MCU) | 평균 100.00 Hz, 주기 p99 10.04 ms, 최대 10.18 ms, 15 ms 초과 0/2003. read+write p99 48 µs. T3 → T5 추종 오차 0.000°, KF 쪽 지령 439주기 거부 (실제 자세 구역 안 표본 0), 휠 6개 +4 rad/s, 회전 부호, `MCU_STATUS`·기록 2건·스냅숏 37.0 V 수신, J4 침묵 → `read()` ERROR 30 ms 뒤, 하드웨어 `unconfigured` |
| 펌웨어 호스트 시험 (게이트웨이 포함) | `make -C firmware/tests run`: 36개 시험, 검사 1,783개, 실패 0 |
| `ros2_control_node` 기동 | **실행 안 함: WSL의 ROS 패키지가 섞여 있다.** `controller_manager` 4.48.1 (2026-10)이 `diagnostic_updater` 4.2.6과 `hardware_interface` 4.44.0 (2026-04)에 링크되어 `undefined symbol` 로 죽는다. 저장소 문제가 아니라 설치 문제다. ROS 패키지를 갱신한 뒤 `control.launch.py` + `smoke_test --fault`를 돌려야 한다 |

모의 MCU(`MockMcu`)는 게이트웨이의 겉모습(프레임, 50 ms 끊김 판정, 데드맨·`op_age` 조건, 사양 속도 이동)만 흉내 낸다. MCU 상태 머신과 정지 범주는 펌웨어 호스트 시험이 맡는다. 실제 CAN 장치, 100 Hz 유지 측정 (G4 `측정`), SBC → 드라이버 지연 실측은 하드웨어 시험 (J7)에서 한다.

## 7. 팔 경로 계획 시험 (G5)

`orchard_rover/plan_urdf_cad.py`와 `orchard_rover/plan_arm.py`. ROS 없이 pytest로 돈다. MoveIt 2 설정 패키지는 아직 만들지 않았다 (WSL에 MoveIt 2는 설치되어 있음). 실제 계획기는 아래 제약을 MoveIt에 옮겨야 한다: 금지 구역은 경로 제약 또는 `orchard_hw`의 지령 거부, 차체 상자와 지면은 충돌 객체.

**URDF ↔ CAD**: URDF 파일의 관절 원점·축을 (1) 생성기 `urdf_export.joint_frames`, (2) 설계 시트 (`mass_budget` X_J3·X_J5·X_FLANGE, `arm_workspace` J2 원점, `wrist_joint` j4_offset), (3) CAD 형상 (베어링·보어·플랜지의 원형 모서리 중심과 법선, J2는 `base_joint`가 만든 숄더 브라켓 보어)과 비교한다. 18항목 모두 축선 거리 0.000000 mm, 방향 차 0.000000° (기준 0.01 mm, 0.01°).

**제약**: 관절 한계, 금지 구역 KF·KR (`motion_check.keep_out`), 계획 여유 2° (J1·J2·J3·J5를 흔든 자세도 구역 밖), 팔꿈치·손목·플랜지·툴 중간·툴 끝이 지면 30 mm 위, 차체 바운딩 박스 + 50 mm 밖 (툴은 CAD 간섭 검토에 없어서 상자로 막음). 시간은 관절 최고 속도와 S4 0.5 m/s.

**대표 궤적 29개**: 수관 목표 12곳 (앞·옆·뒤, 툴 끝 높이 0.8~2.0 m) 각각 운반 자세 T3 → 접근점 (관절 공간) → 목표까지 100 mm 직선 (5 mm 간격 IK) → 후퇴 → 운반 자세, 목표 사이 이동 11개, 접기·펴기 6개.

| 결과 (`sim/results/plan_arm.txt`) | 값 |
|---|---|
| 계획 성공 | 29/29 (100%) |
| 0.25° 간격 재검사 26,892 자세 | 금지 구역 진입 0, 제약 위반 0 |
| 최소 여유 | KF 28.6°, KR 103 mm |
| 최고 감시점 속도 | 0.500 m/s (S4 한계에 맞춰 시간을 정함) |
| 계획기 시험: 직선 보간이 막힌 임의 자세 12쌍 | RRT-Connect 12/12 성공, 진입 0 |

대표 궤적은 모두 직선 보간으로 풀렸다. 금지 구역이 관절 공간에서 볼록에 가까워서다. 직선이 막히는 경우는 위 계획기 시험으로 따로 확인한다. 느린 시험 `test_planned_waypoints_collision_free_in_cad`는 계획 경로 위 자세 (관절 공간 20° 간격 + 경유점, 직선 구간은 양 끝과 가운데)를 CAD 부품 간섭 검사(`motion_check`, 툴 없음)로 다시 본다. 2026-11-08 통과 (충돌 0). 다른 작업이 함께 돌던 PC에서 1,694 s 걸렸다. 가장 느린 시험이므로 CI 시간이 문제되면 간격을 넓힌다.

## 8. 하드웨어 없는 시뮬레이션 (G6)

```bash
PYTHONUTF8=1 .venv/Scripts/python.exe sim/run_all.py          # 약 1분, 결과 sim/results/*.txt
PYTHONUTF8=1 .venv/Scripts/python.exe sim/run_all.py --cad    # URDF ↔ CAD 형상 대조 포함
```

CI는 같은 함수를 `tests/test_plan_*.py`, `tests/test_sim_*.py`로 돌린다 (빠른 쪽 일부, 나머지는 `slow`). 화면 없이 돈다. Gazebo 월드는 아직 없다. 지금의 시뮬레이션은 운동학·힘 판정 모델이다.

| 시나리오 | 모델 | 판정 | 결과 |
|---|---|---|---|
| 팔 작업 사이클 | 100 Hz 경로 추종 + `tip_speed` 제한 + 상태 머신 50 Hz | 수관 3곳 도달, 금지 구역 진입 0, 감시점 0.5 m/s 이하, 팔 전개 중 주행 요청 거부 (S9), 복귀 후 자동 IDLE, 주행 허가 | 통과 |
| 팔 통신 끊김 | 같음 | 150 ms에 SAFE_STOP, 0.30 s에 정지, RESUME 후 복귀 | 통과 |
| 팔 드라이버 고장 | 같음 | 20 ms에 FAULT, 정지 유지, 고장 남은 RESET 거부 | 통과 |
| 평지 직진·정지 | 6륜 스키드 차체, 경사 평면, 접지·토크·전도 판정 | 1.0 m/s, 정지 0.32 m (S12 0.5 m, μ 0.4) | 통과 |
| 제자리 90° 선회 | 같음 | 오차 0.03°, 선회 여유비 1.60 (S9 1.5) | 통과 |
| 15° 등판 (μ 0.6) | 같음 | 1.0 m/s 유지, 접지 요구/한계 0.67, 연속 토크 0.56 | 통과 |
| 15° 내리막 정지 (μ 0.4) | 같음 | 정지 0.59 m (S12 1.0 m). 제동 중 앞 전도 여유 1.51 (기준 1.5, 경계) | 통과 |
| 15° 횡경사 0.5 m/s | 같음 | 횡 미끄럼 요구/한계 0.45, 전도 여유 3.29 | 통과 |
| 주행 통신 끊김 | 같음 | 160 ms에 SAFE_STOP, 1.15 s에 정지 | 통과 |
| S9 인터록 | 같음 | 팔 미복귀 시 주행 요청 거부, 지령이 있어도 정지 | 통과 |

**모델 한계**: 관절은 지령을 그대로 따른다 (추종 오차, 백래시, 처짐 없음). 차체는 휠 미끄럼, 서스펜션 동작, 요철을 모사하지 않고 접지 한계를 넘는지만 판정한다. 제동은 접지 한계 최대 제동으로 본다 (S12 계산과 같은 가정, 시험이 `traction_check.stopping_distance_m`과 대조).

**찾은 것**: 15° 내리막에서 최대 제동하면 앞쪽 전도 여유가 1.51로 1.5에 붙는다 (CG 높이 600 mm 가정, `traction_check.CG_Z_MM`). CG 높이가 실측(F11, J4)에서 오르면 내리막 제동 감속을 제한해야 한다.
