# STM32F103RB 밸런싱 로봇

## 펌웨어 개선 실험 결과

- [전체 실험 보고서 (Word)](output/docx/stm32-balancing-firmware-roadmap.docx)
- [제어 주기 개선 전후 타임라인](output/figures/stm32-control-loop-timeline.pdf)
- [Nucleo 제어 주기 원본 계측](webots/logs/baseline-before/stm32-periodic-comparison.json) 및 [I2C 장애 비교](webots/logs/baseline-before/stm32-i2c-bounded-comparison.json)
- [Webots 실측 타이밍 재생 결과](webots/logs/timing-replay/comparison.json) 및 [상보 필터 기동 보정 비교](webots/logs/startup-accel-gate/comparison.json)

Nucleo 계측은 모터 전원을 끄고 엔코더 없이 진행했습니다. 실물 구동 성능은 모터와 엔코더를 복구한 뒤 검증할 항목입니다.

STM32F103RB에서 MPU6050 자세 피드백과 바퀴 엔코더 속도 피드백을 사용하는
bare-metal 밸런싱 로봇 프로젝트입니다. 외부 속도 P 루프와 내부 자세 PD 루프로
모터를 제어하며, CMSIS/HAL 외부 라이브러리에 의존하지 않습니다.

## Webots에서 실행

```bash
make sim
```

공통 C 제어기를 가상 두 바퀴 로봇에 연결합니다. 엔코더 신호 0 고정·부호 반전과
자세 필터 비교, CSV 기록을 지원합니다. 설치와 조작 방법, 모델 가정은
[Webots 실행 안내](webots/README.md)를 참고하세요.

`make test`로 공통 제어 계산을 검사하고, `make sim-check`로 15초 균형 유지와
전진 후 정지 시나리오를 확인할 수 있습니다. 시뮬레이션은 실제 보드를 플래시하지 않습니다.

## 구성 요소

- `src/main.c` : 센서 측정 및 이중 루프 제어
- `src/balance_control.c` : STM32/Webots가 공유하는 제어 계산
- `src/motor.c` : 모터 PWM, 엔코더, 속도 명령 처리
- `src/sensor.c` : MPU6050 I2C 드라이버와 자세 추정
- `webots/` : 가상 로봇 world, C 제어기, 실행 및 로그 분석 도구
- `src/system_stm32f103xb.c` : 클럭 초기화 및 `SystemCoreClock` 관리
- `startup/startup_stm32f103xb.s` : 벡터 테이블과 초기화 루틴
- `include/stm32f103xb.h` : 최소한의 레지스터 정의
- `linker/stm32f103xb.ld` : 링크 스크립트(128KB Flash, 20KB SRAM 가정)
- `Makefile` : `arm-none-eabi-gcc` 기반 빌드 스크립트

## 필요 도구

- GNU Arm Embedded Toolchain (`arm-none-eabi-gcc`, `arm-none-eabi-objcopy`, `arm-none-eabi-size`)
- OpenOCD (선택 사항, `make flash` 사용 시 필요)

## 빌드 방법

```bash
make
```

빌드가 완료되면 `bin/` 디렉토리에 `*.elf`, `*.hex`, `*.bin` 파일이 생성됩니다.

## 보드에 다운로드

OpenOCD를 사용한다면 다음 명령으로 바로 다운로드할 수 있습니다.

```bash
make flash
```

OpenOCD 설정 파일은 `board/st_nucleo_f103rb.cfg`를 사용하도록 되어 있습니다. 다른 도구(예: ST-LINK CLI, STM32CubeProgrammer)를 사용한다면 `bin/nucleo-f103rb.hex` 또는 `bin/nucleo-f103rb.bin`을 직접 지정하여 다운로드하세요.

## 참고

### STM32 계측 전용 빌드

`make profile`은 `bin/profile/nucleo-f103rb-profile.elf`를 생성합니다.
이 빌드는 모터 드라이버의 STBY를 비활성 상태로 유지하면서 기존 루프, 제어 게인,
센서 읽기, PWM 레지스터 갱신과 주기적 UART 로그를 실행합니다. 모터·엔코더 없이
Nucleo와 IMU가 동작하는 조건의 기준선입니다.

계측 ELF를 기록하고 리셋하면 40회 예열 후 600회를 Cortex-M3 DWT 사이클
카운터로 측정해 RAM에 보관합니다. 샘플 수집이 끝나면 제어 루프를 종료하고
USART2의 `p` 요청에 저장된 프레임을 전송합니다. 같은 파일의 재수신은 새
측정이 아니므로 독립 반복 시험은 보드를 다시 리셋하세요.

```sh
make profile
python3 tools/capture_profile.py /dev/cu.usbmodem103 webots/logs/baseline-before/stm32-profile-repeat
```

포트는 보드에 맞게 변경합니다. 수집기는 원본 UART, CSV, JSON을 저장합니다.
각 시간은 다음 구간을 뜻합니다.

| 필드 | 측정 구간 |
| --- | --- |
| `period_us` | 이전 루프 시작부터 현재 루프 시작까지. 대기와 기존 UART 송신을 포함 |
| `through_pwm_us` | 루프 진입부터 PWM 설정 함수 반환까지 |
| `work_us` | 루프 진입부터 기존 UART 로그 처리 완료까지. 의도적 지연과 계측 데이터 저장 제외 |
| `i2c_us` | MPU6050 읽기 함수 호출부터 반환까지. 성공 시 14바이트 읽기와 해석, 실패 시 함수 내 복구도 포함 |

모터에 실제로 인가된 PWM 에지나 I2C 버스의 전기적 파형은 별도 계측이 필요합니다.
`periods_over_10ms`는 10ms를 비교 기준으로 삼은 초과 횟수입니다. 기존 루프에는
별도 10ms 데드라인 스케줄러가 없습니다. 계측 빌드의 플래시 기록 전 보존한 보드
이미지와 실측 데이터는 `webots/logs/baseline-before/`에 있습니다.

### 10ms 주기와 비동기 송신

`make periodic`은 일반 구동용 개선 ELF를, `make profile-periodic`은
모터 드라이버를 비활성화한 개선 계측 ELF를 각각 별도 디렉터리에 빌드합니다.
개선 계측 파일은 `bin/profile-periodic/nucleo-f103rb-profile-periodic.elf`에 있습니다.
기존 `make`와 `make profile`은 개선 전 동작을 재현하는 데 사용합니다.

TIM1은 기존 제어 시간차 계산에 쓰는 1MHz 자유 실행 카운터입니다.
채널 1 비교 인터럽트가 이전 비교 값에 10,000틱을 더하고 루프에 실행을 알립니다.
제어와 I2C는 메인 루프에 남습니다. 이미 놓친 실행 요청은 몰아서 처리하지 않고,
건너뛴 요청 수를 기록합니다. 기존 I2C 오류 경로의 20ms 대기는 유지합니다.
USART2는 기존 로그를 512바이트 링 버퍼에 넣고 TXE 인터럽트로 보냅니다.
버퍼가 꽉 차면 루프를 대기시키지 않고 버린 바이트를 집계합니다.
측정 프레임은 루프 종료와 UART 버퍼 전송 완료 후 기존 방식으로 출력합니다.

같은 보드에서 개선 계측 ELF를 기록 후 리셋하고, 기존 수집기를 다른 출력 경로로 실행합니다.

```sh
python3 tools/capture_profile.py /dev/cu.usbmodem103 webots/logs/baseline-before/stm32-profile-periodic-repeat
```

요약의 타이머 실행 누락, 실행 마감 초과, UART 유실 카운터에는 예열 40회가 포함됩니다.
주기와 실행 시간 분포는 예열 이후 600회 기준입니다. 주기 지터는 기록된 루프 시작
간격의 표준편차이며, MCU 내부 사이클 카운터 기준입니다.

### I2C 장애 주입 시험

`make profile-i2c`은 `bin/profile-i2c/nucleo-f103rb-profile-i2c.elf`를 만듭니다.
모터 드라이버를 비활성화한 상태에서만 이 실험 빌드를 사용합니다. 리셋하면
계측 샘플 60부터 25회 간격으로 NACK과 START 타임아웃을 교대로 각각 10회 주입합니다.

- NACK은 한 번의 읽기에서 주소를 `0x68`에서 `0x69`로 바꾸고, STM32의 AF 플래그와 실패 지점을 확인합니다.
- 타임아웃은 한 번의 읽기 전에 I2C2를 비활성화해 START의 SB 플래그를 기다리는 기존 소프트웨어 카운터를 만료시킵니다.
- 오류 검출, 기존 복구 함수 종료, 이후 첫 정상 읽기 완료를 DWT로 기록합니다. 첫 정상 읽기까지의 시간에는 기존 오류 경로의 지연과 다음 루프 실행이 포함됩니다.

기존 수집기로 저장하면 루프 CSV 외에 `-events.csv`와 요약 JSON이 생성됩니다.
타임아웃 주입은 대기 및 복구 경로 시험이며 배선·노이즈로 인한 버스 정체를 실측한 결과가 아닙니다.

### I2C 읽기 시간 상한과 분리 복구

`make periodic-bounded-i2c`은 구동용, `make profile-bounded-i2c`은
모터 드라이버를 끈 일반 계측용, `make profile-i2c-bounded`은 장애 주입 계측용입니다.
장애 조건과 계측 지점은 위의 `make profile-i2c` 시험과 동일합니다.

- I2C 트랜잭션의 모든 폴링은 TIM1의 1MHz 카운터로 잰 2,500µs 예산을 공유합니다.
  오류 판정과 함수 반환에는 각각의 짧은 오버헤드가 추가됩니다.
- 오류가 나면 해당 제어 반복에서 PWM 명령을 0으로 설정하고 복구를 요청합니다.
  기존 오류 경로의 고정 대기는 제거했습니다.
- 제어 주기 사이에 I2C2 리셋, 오픈드레인 SCL 9펄스, STOP 생성, 재초기화를 각각
  짧은 단계로 진행합니다. 각 단계의 간격은 150µs이며, 다음 타이머 실행 요청을
  매 단계 전에 확인합니다. 복구 처리 중에는 CPU가 타이머를 확인하고, 복구가 끝나면
  평소처럼 이벤트를 기다립니다.
- 예정된 제어 시점에 복구가 남아 있으면 읽기와 제어 계산을 보류하고 PWM 0을
  유지합니다. 계측 CSV의 `i2c_ok`는 성공 1, 실패 0, 복구 중 읽기 보류 2입니다.

복구 완료는 주변장치 재초기화가 끝난 시각이며, 센서 통신이 정상화된 시각은
다음 성공한 IMU 읽기로 별도 확인합니다. 이 시험에서는 지속적인 버스 고착이나
실물 모터 구동 중 전기적 장애를 재현하지 않았습니다.

### I2C 장애 시 구동 상태 머신

구동용은 `make guarded`, 모터 드라이버를 계속 비활성화하는 계측용은
`make profile-guarded`, 반복 NACK과 SDA 고착을 자동 주입하는 벤치 빌드는
`make profile-guard-faults`로 생성합니다.

| 상태 | 진입 및 전환 | 출력 |
| --- | --- | --- |
| 정지 | 부팅 직후 또는 정상 구동 중 첫 IMU 오류 | STBY LOW, PWM 0 |
| 잠금 | 안정 구간 이전에 센서 오류 3회 또는 버스 클리어 후에도 라인 LOW | STBY LOW, PWM 0 |
| 구동 | IMU 읽기 성공 및 가속도 기반 기울기 ±10° 이내가 연속 5회 확보된 시점 이후 새 `r` 요청 (USART3) | 기존 제어 계산 |

조건을 만족하기 전에 도착한 `r`은 보관하지 않습니다. 출력 차단 시 기존 속도와
회전 명령을 0으로 지우고, 재구동 시 자세 추정 및 적분 상태를 초기화합니다.
고착 중에는 SDA나 SCL이 LOW인 동안 동일한 버스 클리어를 반복하지 않습니다.
라인이 풀리면 짧은 주변장치 재초기화 단계를 마친 뒤 IMU를 다시 읽습니다.
재구동 조건은 운전 중 기울기 보호 기능과는 별개입니다.

벤치 빌드는 600회 중 인덱스 60–62에서 응답하지 않는 주소로 하드웨어 NACK을
발생시키고, 120–159에서 PB11을 오픈드레인 GPIO로 구동해 실제 SDA 입력을 LOW로
유지합니다. 166–173의 직립 조건 실패와 정해진 인덱스의 `r` 요청은 정책 시험을
위한 입력입니다. 실물 IMU 데이터와 PWM 레지스터를 계속 사용하며, STBY는 시험
전체에서 LOW로 강제합니다. 따라서 실제 모터의 토크나 정상 구동 빌드의 STBY HIGH
전환은 이 시험의 측정 대상이 아닙니다.

계측 CSV는 상태 번호(정지 0, 구동 1, 잠금 2), 요청·직립 조건, SDA 입력, 두 PWM
비교 레지스터와 STBY 출력 레지스터를 포함합니다. `i2c_ok=3`은 버스 고착 중
전송을 시작하지 않은 주기입니다.

상태 머신이 있는 빌드에서는 재구동 허용 후 첫 10회(10ms 기준 약 100ms)의
자세 필터 갱신에서 XYZ 가속도 크기가 0.5g 미만이면 자이로만 적분합니다.
재구동 전 직립 판정에도 같은 최소 크기를 요구해 약한 가속도로 초기 자세를 잡지
않습니다. MPU6050은 이 프로젝트에서 범위를 변경하지 않으므로 기본 ±2g의
16,384 counts/g을 사용합니다. 정상 갱신의 상보 필터 계수와 제어 게인은 유지합니다.
[Webots 비교 방법](webots/README.md#시작-시-저가속도-샘플-제외)을 참고하세요.

### 실물 기동 가속도 계측

`make profile-startup`은 `bin/profile-startup/nucleo-f103rb-profile-startup.elf`를
생성합니다. 모터와 엔코더가 없는 벤치에서만 사용하는 빌드입니다. STBY를 계속
LOW로 유지하고, 처음으로 가속도 크기 조건을 만족하는 정상 IMU 읽기 5회가
모이면 구동 허용 상태를 한 번 요청합니다. 고정된 보드의 자세는 벤치에서
직립 판정으로 대체하지만, 실제 IMU 입력과 가속도 크기 조건은 유지합니다.

기동 구간을 담기 위해 첫 제어 타이머 신호는 간격 측정의 기준으로 사용하고,
바로 다음 신호부터 600회 기록합니다. UART 출력은 수집 완료 후 요청합니다.

```sh
python3 tools/capture_profile.py /dev/cu.usbmodem103 webots/logs/baseline-before/stm32-startup-accel-repeat
```

CSV의 `accel_norm_g`는 실제 MPU6050 XYZ 가속도 크기입니다.
`startup_gate_active`는 기동 검사 중인 갱신이고, `startup_accel_skipped`는
실제로 보정을 건너뛴 갱신입니다. 정지 상태에서 임계값 미만 샘플이 들어오지
않으면 생략 횟수는 0입니다.

- 프로젝트는 외부 HSE(8MHz)를 PLL ×9로 승수해 72MHz 시스템 클럭을 구성합니다.
- 실물의 제어 루프 지연은 단순 루프 기반으로, 빌드 최적화 옵션에 따라 주기가 달라질 수 있습니다.
- 필요에 따라 `include/stm32f103xb.h`에 다른 주변장치 레지스터를 추가하면서 확장해 사용할 수 있습니다.
