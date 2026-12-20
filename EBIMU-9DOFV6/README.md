# EBIMU-9DOFV6

E2BOX EBIMU-9DOFV6 9-DOF AHRS의 UART 데이터 수신, 출력 설정 및 품질 검증용 Python 코드입니다. 사족보행 로봇의 상태 추정에 사용할 자세, 각속도, 가속도, 타임스탬프를 확인합니다.

**현재 상태:** Linux USB-UART 환경에서 100 / 200 / 500 / 1000 Hz 출력 수신을 검증했습니다. ROS 2 Driver, 로봇 Body Frame 변환, 장기간 및 모터 진동 환경 검증은 아직 구현/완료되지 않았습니다. 제어기에 직접 연결하기 전 확인이 필요합니다.

## 1. 설치

Linux(Ubuntu), Python 3.10 이상(Python 3.12에서 테스트), EBIMU-9DOFV6 및 호환 USB-UART 연결이 필요합니다.

```bash
# 저장소를 내려받고 센서별 디렉터리로 이동
git clone https://github.com/Ro-bost/robost_sensors.git
cd robost_sensors/EBIMU-9DOFV6

# 가상환경 및 라이브러리
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

USB-UART를 연결하고 장치 파일을 확인합니다. 기본 포트는 `/dev/ttyUSB0`입니다. 실제 포트가 다르면 `--port /dev/ttyUSB1` 등으로 지정하세요.

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
ls -l /dev/serial/by-id/ 2>/dev/null
id -nG
```

Ubuntu에서 장치의 접근 그룹이 `dialout`이고 `Permission denied`가 발생하면 다음을 수행합니다. 로그아웃 후 재로그인 시에도 권한이 적용됩니다.

```bash
sudo usermod -aG dialout "$USER"
newgrp dialout
source .venv/bin/activate
```

다른 시리얼 모니터나 프로세스가 같은 포트를 열고 있다면 종료한 후 실행하세요. USB-UART 보드 및 센서 연결은 해당 제품 매뉴얼에 맞게 구성해야 합니다. 본 저장소에는 제조사 PDF를 재배포하지 않습니다.

## 2. 첫 실행 (공장 기본 UART: 115200 bps 가정)

센서를 움직이지 않고 실행합니다. `--configure`는 IMU의 출력 형식을 변경하고 내부 비휘발성 메모리에 저장합니다. 공장 초기화 또는 Calibration 명령은 실행하지 않습니다.

```bash
python imu_quadruped_test.py \
  --port /dev/ttyUSB0 --baud 115200 \
  --configure --orientation quaternion --period-ms 10 \
  --warmup 1 --duration 10 --stationary
```

이미 출력 설정과 Baudrate를 변경했다면 현재 값을 기준으로 실행해야 합니다. 예를 들어 921600bps / 1000Hz 설정인 센서는 다음 명령으로 수신만 테스트합니다.

```bash
python imu_quadruped_test.py --baud 921600 --orientation quaternion \
  --period-ms 1 --warmup 1 --duration 10 --stationary
```

`--period-ms`만 지정하면 기대 출력 간격을 설정할 뿐 센서를 변경하지 않습니다. 센서 출력 주기를 바꾸려면 `--set-rate` 또는 `--configure`를 함께 지정합니다. `--configure` 없이 출력 수신 시에는 앞에서 설정한 Orientation, Gyro, Accel, Timestamp 필드가 활성화되어 있다고 가정합니다.

## 3. 수신 데이터

ASCII 프레임의 순서: `*` + (Euler RPY 3개 **또는** Quaternion 4개), Gyro 3개, Accel 3개, Timestamp 1개 + CRLF. 다른 선택적 출력은 끈 구성입니다.

| 센서 출력 | 코드 출력 | 설명 |
| --- | --- | --- |
| Euler roll, pitch, yaw (deg) | roll, pitch, yaw (deg) | `--orientation euler` 선택 시 |
| Quaternion z,y,x,w | x,y,z,w | 제조사 순서 재배열 (`--orientation quaternion`) |
| Gyroscope x,y,z (deg/s) | x,y,z (rad/s) | rad/s로 변환 |
| Accelerometer x,y,z (g) | x,y,z (m/s²) | 표준중력 9.80665를 곱함; 중력 성분 포함 |
| Sensor timestamp (ms) | ms | 약 60초마다 Rollover; 간격 검사 시 처리 |
| Host elapsed time | s | `time.monotonic()`으로 파싱된 시점 |

출력 데이터는 센서 출력 기준입니다. Quaternion 재배열만 했으며 ROS 좌표계로 변환하거나 로봇 장착 오프셋을 적용하지 않았습니다. 사족보행 테스트에서 Quaternion 변화로 계산한 각속도와 실제 Gyro의 Y/Z 부호 차이를 관찰했으므로 이를 제어에 적용하기 전에 단일 축 회전 및 좌표계 검증이 필요합니다. `som0`은 지자기 **출력 필드**만 끄며 지자기 자체 또는 AHRS Fusion 비활성화를 뜻하지 않습니다.

## 4. Baudrate 및 출력 주파수 변경

`--baud`는 **현재 센서** UART 설정, `--set-baud`는 변경하고자 하는 Baudrate입니다. `--set-rate --period-ms N`은 1000/N Hz의 센서 출력 주기를 저장합니다. 지원 범위는 제조사 Rev.1.2 매뉴얼의 1~1000ms (1~1000Hz), 9600~921600bps입니다.

| 목표 주파수 | 주기 | 검증한 Baudrate |
| ---: | ---: | ---: |
| 100Hz | 10ms | 115200 |
| 200Hz | 5ms | 460800 |
| 500Hz | 2ms | 460800 |
| 1000Hz | 1ms | 921600 |

다음은 초기 115200bps / 100Hz, Quaternion 출력 구성이 완료된 상태에서 순차 실행하는 예입니다. 각 명령이 성공하고 실제 주파수를 확인한 뒤 다음 단계로 진행하세요.

```bash
# 200Hz로 변경하며 Baudrate 증가
python imu_quadruped_test.py --baud 115200 --set-baud 460800 \
  --orientation quaternion --set-rate --period-ms 5 --warmup 1 --duration 10 --stationary

# 500Hz (Baudrate 유지)
python imu_quadruped_test.py --baud 460800 --orientation quaternion \
  --set-rate --period-ms 2 --warmup 1 --duration 10 --stationary

# 최대 1000Hz
python imu_quadruped_test.py --baud 460800 --set-baud 921600 \
  --orientation quaternion --set-rate --period-ms 1 --warmup 1 --duration 10 --stationary
```

Baudrate를 변경할 경우 설정 ACK를 받은 후 호스트 측 속도를 변경합니다. `--set-baud`는 `--set-rate` 또는 `--configure`와 함께 사용합니다. 속도를 높일 때는 UART를 먼저 변경하고, 낮출 때는 출력 Hz를 먼저 낮춥니다.

### 초기 보행 실험 후보: 500Hz / 921600bps

1kHz / 921600bps인 센서에서는 아래 명령을 사용할 수 있습니다. 500Hz / 921600bps의 장기간 및 실제 로봇 부하 환경 검증은 아직 수행하지 않았습니다.

```bash
python imu_quadruped_test.py --baud 921600 --orientation quaternion \
  --set-rate --period-ms 2 --warmup 1 --duration 10 --stationary
```

### Baudrate 변경 실패 시

`<sb8>` 응답을 놓쳐도 센서 속도가 이미 변경됐을 수 있습니다. 같은 명령을 무작정 반복하지 말고 먼저 **설정 변경 옵션 없이** 변경 전/후 Baudrate의 데이터 수신을 확인하세요.

```bash
# 현재 속도가 921600으로 변경됐는지 확인 (출력 주기는 예시)
python imu_quadruped_test.py --baud 921600 --orientation quaternion \
  --period-ms 2 --warmup 1 --duration 5
```

데이터가 정상적으로 읽히고 실제 수신 Hz를 확인했다면 `--period-ms`를 실제 주기에 맞추거나 `--set-rate`를 사용하세요. 연결이 안 되면 기존 Baudrate 460800도 설정 변경 없이 확인하세요. 코드가 유효 프레임과 파싱 오류가 모두 없는 경우 출력 재개용 `>` / `<start>`를 보낼 수 있습니다.

### 115200bps / 100Hz로 복귀

현재 센서가 921600bps인 경우의 예입니다.

```bash
python imu_quadruped_test.py --baud 921600 --set-baud 115200 \
  --orientation quaternion --set-rate --period-ms 10 --warmup 1 --duration 10 --stationary
```

## 5. 데이터 기록 및 검증

정지 상태 60초 기록 (현재 센서 설정이 921600bps/500Hz인 경우):

```bash
python imu_quadruped_test.py --baud 921600 --orientation quaternion --period-ms 2 \
  --warmup 1 --duration 60 --stationary --csv imu_stationary.csv
```

움직임 테스트 (현재 센서 설정이 921600bps/1000Hz인 경우):

```bash
python imu_quadruped_test.py --baud 921600 --orientation quaternion --period-ms 1 \
  --warmup 1 --duration 30 --csv imu_motion.csv
```

`--duration 0`은 Ctrl+C까지 계속 수신합니다. `--csv`를 생략하면 콘솔만 출력합니다(기존 CSV 덮어쓰기 금지). 움직일 때는 `--stationary`를 사용하지 않습니다. `--warmup 1`은 초기 1초간의 malformed, gap 등을 별도로 기록하고 이후 실제 측정 시간을 계산합니다.

| 출력 지표 | 의미 |
| --- | --- |
| RX rate (host) | 정상 프레임 파싱 시각을 기준으로 산출한 수신 주파수 |
| Overall receive rate | 전체 측정 시간당 유효 프레임 수 |
| RX rate (sensor timestamps) | 센서 타임스탬프 간격 기반 주파수 |
| Sensor dt average/max | 센서 데이터 시간 간격 |
| Malformed / gaps / duplicates / backwards | 프레임 형식 오류 / 긴 Timestamp 간격 / 중복 / 역행 |
| Maximum host parse-time gap | PC 수준 패킷 처리 간격의 최댓값; 센서→PC 절대 지연은 아님 |
| Estimated UART occupancy | 측정된 패킷 크기 × 10bit/byte × 목표 Hz / Baudrate |
| Accel Norm / Gyro RMS | 정지 상태 기준(약 1g / 0 rad/s); 움직임에서는 해당 기준 사용하지 않음 |

`PASS`는 느슨한 벤치 품질 테스트 기준입니다(예: 목표 주파수 ±10%, 정지 Accel 평균 0.9~1.1g). **실시간 제어기 품질 보증이나 센서 정밀도 인증이 아닙니다.** AGC 및 내부 필터로 인해 정지 Gyro 값이 정확히 0인 경우가 많았으며, 실제 AGC/AVC 설정 및 원시 노이즈는 별도 검증해야 합니다.

### 참고 실측 (Linux PC, 2026-12-20~21)

| 조건 | Host 수신 Hz | Sensor dt | Malformed / Timestamp gap | UART 평균 / 최대 |
| --- | ---: | ---: | --- | --- |
| 100Hz 정지 (60s) | 100.00 | 10ms | 0 / 0 | 미측정 |
| 200Hz 정지 | 199.99 | 5ms | 0 / 0 | 30.4% / 31.2% |
| 500Hz 정지 | 500.01 | 2ms | 0 / 0 | 76.1% / 81.4% |
| 1000Hz 정지 | 1000.09 | 1ms | 0 / 0 | 76.1% / 79.2% |
| 1000Hz 움직임 (30s) | 1000.18 | 1ms (초기 예외) | 1 / 1 | 80.3% / 86.8% |

1000Hz 움직임에서 초기 약 6ms 시점에 132ms Timestamp gap이 있었으나 시작 0.2초 이후의 29,798개 샘플은 1ms 간격을 유지했습니다. 초기 버퍼링 이상 가능성을 추정하나 원인 미확정입니다. 최대 Host 처리 간격은 5.38ms로, 하드 실시간 1kHz 제어를 보장하지 않습니다. 이 때문에 `--warmup`을 추가했으며 가상 데이터 테스트로 검증했습니다. 실물에서 Warmup 기능은 재검증이 필요합니다.

## 6. 구현 파일 및 소프트웨어 테스트

```text
EBIMU-9DOFV6/
├── README.md
├── requirements.txt
├── imu_quadruped_test.py     # 설정 / 수신 / 진단 / CSV logging
├── .gitignore
└── tests/
    └── test_imu_quadruped.py # 장치 없이 실행하는 단위 테스트
```

```bash
python imu_quadruped_test.py --help
python -m unittest discover -s tests -v
```

## 7. 후속 작업

- 저속 단일축 회전 및 6면 정지 테스트, Bias와 방향 검증
- Robot Body Frame 및 ROS 2 `sensor_msgs/msg/Imu` 인터페이스 구현
- 모터/카메라/상태 추정 동시 실행 시 장시간 지연·누락 및 진동 검증

참고 문서: E2BOX EBIMU-9DOFV6 Specification Rev.1.2 (F/W v612) §§5–6, EBIMU-9DOF 시작하기 Rev.1.2, EBIMU-9DOFV6 상황별 설정 Rev.1.1. 제조사 문서는 [E2BOX](http://www.e2box.co.kr/)에서 별도로 확인하세요.
