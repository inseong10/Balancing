# Webots 밸런싱 로봇

STM32 프로젝트의 속도 P 제어, 자세 PD 제어, 상보 필터, 명령 램프를
`src/balance_control.c`에서 공유하는 두 바퀴 로봇 시뮬레이션입니다.
STM32 레지스터와 ARM ELF를 에뮬레이션하는 방식은 아니며, 같은 C 계산을
호스트용으로 컴파일하고 가상 센서·모터에 연결합니다.

## 실행

저장소 루트에서:

```sh
make sim
# 또는
python3 webots/run.py
```

실행기가 C 제어기를 빌드한 뒤 `worlds/balancing.wbt`를 엽니다.
이번 환경에는 공식 Webots R2027a를 `.tools/Webots.app`에 준비했습니다.
이 디렉터리는 Git에서 제외됩니다. 다른 컴퓨터에서는
[Webots](https://cyberbotics.com/)와 C 컴파일러/make를 설치하세요.
Python은 표준 라이브러리만 사용합니다.

```sh
python3 webots/run.py --webots-home /Applications/Webots.app
# Linux 예: --webots-home /usr/local/webots
```

`WEBOTS_HOME` 환경변수도 지원합니다. macOS에서는 `.app` 경로를 지정합니다.
ARM 툴체인은 시뮬레이션에 필요하지 않습니다.
GUI에서 직접 world를 열 때는 먼저 `python3 webots/run.py --build-only`로 빌드하세요.
CSV와 옵션 적용을 위해서는 실행기 사용을 권장합니다.

## 조작

Webots의 3D 화면을 클릭해서 키보드 포커스를 주세요.

| 키 | 동작 |
|---|---|
| W / S | 전진 / 후진 명령, 누르고 있는 동안 반복 |
| A / D | 좌회전 / 우회전 명령 |
| Space | 속도·회전 명령 0, 균형 제어는 계속 실행 |
| X | 모터 토크 차단, 다시 켜려면 시뮬레이션 Reset |
| 0 | 엔코더 정상 |
| 1 | 양쪽 속도 피드백을 0으로 고정 |
| 2 / 3 | 왼쪽 / 오른쪽 엔코더 부호 반전 |
| 4 | 양쪽 엔코더 부호 반전 |

명령 입력이 0.2초 없으면 속도·회전 명령은 0으로 돌아갑니다.
초기 기울기는 2도입니다. Reset으로 초기 상태부터 반복할 수 있습니다.

## 자세 입력과 고장 비교

기본 `--imu ideal`은 Webots의 실제 자세와 가상 자이로를 사용합니다.
엔코더와 제어기 부호를 먼저 점검하기 위한 기준 모드입니다.
`--imu fused`는 가상 가속도계·자이로와 원래의 0.98/0.02 상보 필터를 사용합니다.
이 경우 병진 가속도와 충격이 자세 추정에 들어오므로 기준 모드와 결과가 다를 수 있습니다.

```sh
# 15초 기준 시험. 종료 시 통계 출력, 불안정하면 종료 코드 1
python3 webots/run.py --batch --duration 15 --require-stable --csv webots/logs/hold.csv

# 3~5초 동안 전진 명령, 이후 명령 0
python3 webots/run.py --batch --duration 15 --scenario drive --require-stable --csv webots/logs/drive.csv

# 3초부터 피드백 0 / 부호 반전 주입
python3 webots/run.py --fault zero --fault-at 3
python3 webots/run.py --fault left-reversed --fault-at 3
python3 webots/run.py --fault both-reversed --fault-at 3

# 원래 상보 필터 경로와 비교
python3 webots/run.py --imu fused
```

`--batch`는 기본 15초 후 종료합니다. `--duration`을 지정한 GUI 실행도 자동 종료합니다.
고장 실험은 넘어지는 현상을 관찰하는 것이므로 기본적으로 불안정을 실행 오류로
처리하지 않습니다. `--require-stable`을 붙이면 아래 조건을 검사합니다.

- 실행을 끝까지 완료하고 모터 차단이 없을 것
- 마지막 3초의 실제 자세 절댓값이 5도 이하일 것
- 마지막 3초의 실제 평균 이동 속도가 0.05m/s 이하일 것

기울기 45도 초과, 시작점에서 4m 초과, 비정상 계산값이면 시뮬레이터가 모터를
차단합니다. 이 차단은 실제 자세를 아는 Webots 전용 기능이며 STM32 펌웨어에
추가된 기능이 아닙니다. 정지점으로 돌아오는 위치 제어도 없습니다.

## 로그

각도 단일 루프와 기존 이중 루프에 같은 외란을 주려면 다음 명령을 실행하세요.
두 모드 모두 같은 자세 PD를 사용하며, 단일 루프는 목표 기울기를 0도로 고정합니다.
`push`는 1초부터 0.2초간 차체 무게중심에 전진 방향으로 0.5N을 가합니다.

```sh
python3 webots/run.py --batch --loop angle --scenario push --csv webots/logs/compare/angle.csv
python3 webots/run.py --batch --loop cascade --scenario push --csv webots/logs/compare/cascade.csv
python3 webots/run.py --batch --loop cascade --scenario push --fault both-reversed --fault-at 0 --csv webots/logs/compare/cascade-reversed.csv
# Matplotlib이 설치된 Python에서 그래프 생성
python3 webots/plot_comparison.py webots/logs/compare
```

원래 자세 필터를 비교하려면 두 실행에 `--imu fused`를 추가하고 서로 다른 CSV
경로를 사용하세요. `vx_mps`는 전진 방향 실제 속도이며, `push_force_n`은
외란의 크기입니다. `cutoff_reason`은 미작동 0, 수동 1, 계산 오류 2,
기울기 한계 3, 이동 거리 한계 4입니다. 넘어져 차단된 뒤의 속도 0은 제어기의
정지 성공으로 해석하지 않습니다.

기본 로그는 `webots/logs/latest.csv`, 실행 요약은 같은 이름의 `.summary.json`입니다.
같은 경로를 다시 실행하면 덮어씁니다. 별도 실험에는 `--csv`로 다른 경로를 쓰세요.

```sh
python3 webots/analyze.py webots/logs/hold.csv webots/logs/drive.csv
```

- `pitch_deg`: 제어기에 전달된 자세, `true_pitch_deg`: 실제 자세
- `raw_left_count`, `raw_right_count`: 고장 주입 **전** 16비트 카운터
- `left_cps`, `right_cps`: 고장 주입 **후** 제어기에 전달된 counts/s
- `speed`: `(left_cps + right_cps) / 2 / 10`, 펌웨어와 같은 스케일
- `target_angle`: 외부 루프 출력, `pwm`: 공통 자세 제어기 출력
- `linear_speed_mps`, `x`, `y`: 실제 속도·위치. 고장 피드백과 독립적인 검증값
- `stopped`: 모터 차단 래치

## 모델 가정과 실제 기체 차이

| 항목 | 기본값 / 수정 위치 |
|---|---|
| 차체 질량 | 0.8kg, world의 Robot Physics |
| 무게중심 | 바퀴 축 위 0.12m, world의 centerOfMass |
| 바퀴 | 반지름 0.04m, 질량 각각 0.05kg, world |
| 엔코더 | 바퀴 1회전당 **4체배·기어비 포함 780 counts**, `--cpr` |
| 모터 정지 토크 | 각각 0.12Nm, `--stall-torque` |
| 모터 무부하 속도 | 바퀴 축 기준 35rad/s, `--no-load-speed` |
| 오른쪽 PWM 보정 | 1.15배, `--right-scale` (원래 코드와 같은 비율) |
| 제어 주기 | 고정 10ms, world의 basicTimeStep |

이 값은 실측한 기체 사양이 아니라 실행 예제의 가정입니다. 기본 예제가
전진 후 정지할 수 있도록 모델 파라미터를 확인했으며, 실제 모터를 식별한 것은 아닙니다.
모터는 `stall_torque × (PWM/1000 − wheel_speed/no_load_speed)`의 단순 DC 모델입니다.
기어 백래시, 마찰 데드존, 배터리 전압 강하, MPU6050 레지스터/I2C 동작은 재현하지 않습니다.

좌표는 +X 전진, +Y 왼쪽, +Z 위입니다. 양의 PWM과 양의 엔코더 속도가 +X 전진에
대응합니다. 원래 제어기의 부호를 유지하기 위해 펌웨어 자세는 Webots pitch의 음수,
자이로는 Y축 각속도의 음수이며, 가속도 자세는 `atan2(acc_x, acc_z)`를 사용합니다.
이는 가상 IMU를 Z축으로 180도 돌린 것과 같은 X/Y축 변환입니다.
실제 배선·IMU 장착 방향이 맞다는 증거는 아니므로 실물 부호 검사는 별도로 필요합니다.

원래 게인(P=60, I=0, D=1.2, 속도 P=0.043), 목표각 ±10도, PWM ±900,
속도 명령 ×0.07은 공통 C 모듈에 보존했습니다. 시뮬레이터는 모터 PWM의 토크 효과를
근사하며, 소프트웨어 지연 루프나 TIM1의 시간 측정 오차는 재현하지 않습니다.

## 검증

### Nucleo 실측 타이밍을 재생한 외란 시험

개선 전후의 정상 부하 기록과 NACK·START 타임아웃 기록을 각각 비교합니다.
추가로 반복 NACK 및 SDA 고착 상태 머신 기록을 별도 조건으로 재생합니다. 이
조건은 다른 장애 시나리오이므로 단발 장애 전후 결과와 직접 비교하지 않습니다.

```sh
out=webots/logs/timing-replay
python3 webots/replay_experiment.py prepare "$out"
for imu in fused ideal; do
    dest="$out"
    if [ "$imu" = ideal ]; then dest="$out/ideal"; fi
    for trial in before_clean after_clean before_i2c after_i2c guard_i2c; do
        python3 webots/run.py --batch --duration 15 --imu "$imu" --scenario push --push-at 0.6 \
            --timing-replay "$out/$trial.schedule.csv" --csv "$dest/$trial.csv" || exit 1
    done
    python3 webots/replay_experiment.py analyze "$dest" || exit 1
done
python3 webots/plot_timing_replay.py "$out"  # Matplotlib 필요
```

모든 조건에 0.6–0.8초 동안 같은 0.5N 전진 방향 외란을 적용합니다. 600회
실측 루프 간격을 누적하고, 각 루프에서 PWM 레지스터 쓰기까지 걸린 시간을 더해
가상 제어 명령 시점을 정합니다. Webots는 명령 시점을 다음 1ms 물리 스텝에
맞추며, 제어 계산에는 Nucleo가 기록한 주기를 사용합니다. IMU 실패 행은 계산을
건너뛰고 PWM을 0으로 설정합니다. 잠금 재생에는 기록된 구동 허용 상태를 사용하며,
차단 상태는 가상 모터의 토크를 0으로 둡니다. PWM 갱신 순간의 센서 읽기는
시뮬레이션 근사이고, I2C 전기 파형이나 STM32 명령을 에뮬레이션하지 않습니다.
원본 600회가 끝난 이후에는 같은 개선 단계의 정상 타이밍을 반복해 15초까지
관찰합니다. 장애는 원래 발생 순서와 시점을 유지하므로, 기록별 누적 시간이
다르면 같은 장애의 가상 시각도 달라집니다.

RMS와 최대 편차는 외란 시작부터 시험 종료까지 실제 자세와 직립 0°의 차이입니다.
넘어진 뒤의 자세도 포함합니다. 최고 속도는 같은 구간의 수평 이동 속도입니다.
정착 시간은 외란 종료 후 자세 ±1° 및 속도 0.05m/s 이하를 시험 종료까지
유지하기 시작한 시각까지의 시간입니다. 최소 1초간 유지해야 하며, 시뮬레이터
출력 차단이 발생하면 정착 실패로 기록합니다. 실제 자세를 피드백한 대조군은
상보 필터 경로만 바꿉니다. 자이로와 엔코더, 모델, 제어 게인은 같습니다.

### 상보 필터 입력, 주기, 센서 지연 분리

먼저 위의 타이밍 재생 작업으로 `webots/logs/timing-replay`를 준비하고,
`python3 webots/imu_experiment.py prepare webots/logs/imu-isolation`을 실행합니다.
각 시험에서 동일한 외란(0.6초부터 0.2초간 0.5N)과 기존 상보 필터를 사용합니다.
예를 들어 첫 가속도 샘플만 중력으로 대체하는 시험은 다음과 같습니다.

```sh
out=webots/logs/imu-isolation
python3 webots/run.py --batch --duration 15 --imu fused --scenario push --push-at 0.6 \
    --timing-replay "$out/after_clean.schedule.csv" --accel-motion-scale 1 \
    --imu-delay-ms 0 --gravity-only-until-ms 13 --csv "$out/startup_gravity.csv"
```

다른 시험의 입력 파일과 옵션은 `imu_experiment.py`의 CASES를 따릅니다.
`reference_no_push`는 기준과 같은 옵션에서 `--scenario hold`를 사용합니다.
수집 후 `python3 webots/imu_experiment.py analyze "$out"` 및
`python3 webots/plot_imu_isolation.py "$out"`(Matplotlib 필요)를 실행합니다.

- 가속도 성분 시험은 가상 가속도계 X/Z에서 실제 자세로 투영한 중력 반력을 빼고,
  남은 성분을 0%, 50%, 100%로 섞은 뒤 원래 필터에 전달합니다.
- 일정 주기 시험과 기존 주기 분포 시험은 PWM 계산 지연 1.640ms를 고정합니다.
  `phase_3`는 기준의 10ms 주기를 유지하며 모든 제어 시점을 3ms 이동합니다.
- 지연 시험은 PWM 실행 시각과 엔코더 입력을 고정하고, 가속도계와 자이로만
  1ms 해상도의 이력에서 지정한 시간만큼 이전의 값을 사용합니다. 이 추가 지연은
  실제 MPU6050 샘플의 나이를 측정한 값이 아닙니다.
- 추정 오차 RMS는 모든 비교군이 차단되지 않은 공통 구간의 제어 갱신에서
  `추정 pitch − 실제 pitch`로 계산합니다. 기체의 직립 오차 RMS와 구분합니다.

### 시작 시 저가속도 샘플 제외

`--startup-accel-gate`는 구동을 시작하거나 다시 허용한 뒤 상보 필터의 첫 10회
갱신에 적용합니다. XYZ 가속도 크기가 0.5g 미만이면 해당 갱신에서 자이로만 적분합니다.
0.5g 이상이거나 첫 10회 이후에는 기존 필터 계수를 사용합니다.
가상 실제 각도를 필터에 넣지 않습니다.

```sh
out=webots/logs/startup-accel-gate
schedule=webots/logs/imu-isolation/after_clean.schedule.csv
python3 webots/run.py --batch --duration 15 --imu fused --scenario push --push-at 0.6 \
    --timing-replay "$schedule" --accel-motion-scale 1 --csv "$out/before.csv"
python3 webots/run.py --batch --duration 15 --imu fused --scenario push --push-at 0.6 \
    --timing-replay "$schedule" --accel-motion-scale 1 --startup-accel-gate --csv "$out/after.csv"
python3 webots/plot_startup_accel.py "$out"  # Matplotlib 필요
```

시험은 동일한 10ms 제어 스케줄, 1ms 물리 스텝, 0.5N × 0.2초 외란으로 실행합니다.
지표 정의는 타이밍 재생 시험과 같습니다. 이 규칙은 시작 구간 저가속도만 다루며,
주행 중 병진 가속도나 큰 충격을 제거하는 가속도 보정은 포함하지 않습니다.

### 개선 전 기준선

정상 엔코더, 이중 루프, 기존 상보 필터 조건에서 정지 명령 유지와 외란 시험을
각각 15초씩 3회 실행합니다. 이전 결과를 덮어쓰지 않도록 실행마다 새 폴더를 지정합니다.

```sh
out=webots/logs/baseline-repeat
for scenario in hold push; do
    for trial in 1 2 3; do
        python3 webots/run.py --batch --duration 15 --imu fused --loop cascade \
            --scenario "$scenario" --csv "$out/$scenario-$trial.csv" || exit 1
    done
done
```

`sim_timestamp_us`와 `sim_loop_period_us`는 가상 시간입니다.
`sim_motor_command_us`는 가상 모터 명령을 등록한 시각이며, Webots는 다음
스텝 호출에서 이 명령을 반영합니다. STM32 PWM 에지, I2C 전송 시간, CPU 실행
시간은 보드에서 따로 측정해야 합니다. 속도 피드백은 `counts/s`를 유지합니다.
요약의 각도 오차 RMS는 차단 전 구간 기준입니다. 추정 오차의 기준은 Webots 실제
각도이고, 추종 오차의 기준은 자세 PD에 적용된 목표각 `-target_angle`입니다.

실물에서는 기존 바이너리의 USART2(115200 8N1) 출력을 먼저 확보합니다.
기존 속도 로그는 IMU 읽기에 성공한 제어 반복 20회마다 한 줄을 출력하며,
`dt`를 소수점 두 자리 초 단위로 표시합니다. 로그에는 세부 지터, 주기 누락,
I2C 전송과 복구 시간이 없으므로 외부 파형 또는 별도 계측 빌드로 수집합니다.
계측 빌드에는 동일한 GPIO 마커를 개선 전후에 적용하고, 같은 UART 부하와
배선 조건에서 루프 시작 간격, 실행 구간, I2C 구간을 비교합니다.

```sh
make test       # Webots 없이 공통 C 계산 회귀 테스트
make sim-check  # 기준 균형 유지 + 전진 후 정지, 각각 15초
make -B -j4    # STM32 전체 빌드, 플래시는 실행하지 않음
```

공식 API 참고: [토크 제어](https://cyberbotics.com/doc/reference/motor),
[엔코더 역할의 PositionSensor](https://cyberbotics.com/doc/reference/positionsensor),
[실제 자세를 반환하는 InertialUnit](https://cyberbotics.com/doc/reference/inertialunit).
