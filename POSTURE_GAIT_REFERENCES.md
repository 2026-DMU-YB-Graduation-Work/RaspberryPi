# ARES 보행·자세 보정 공개 레퍼런스 검토

최초 검토일: 2026-08-28. 현재 보행·통신 수정과 검증은
[2026-09-16 검토 기록](../wiki/gait-protocol-review-2026-09-16.md)을 함께 참고한다.

이 문서는 현재 ARES 물리 치수나 서보 제한을 외부 프로젝트 값으로 바꾸기 위한
문서가 아니다. 공개 구현과 논문에서 검증 원칙만 확인하고, ARES 자체 코드와
측정값으로 다시 검증하기 위한 근거를 기록한다. 외부 소스 코드는 복사하지 않았다.

## 확인한 원문과 라이선스

| 원문 | 확인한 원칙 | 라이선스 |
|---|---|---|
| [CSIRO OpenSHC](https://github.com/csiro-robotics/syropod_highlevel_controller), [설계 논문](https://arxiv.org/abs/2006.04424) | 로봇 치수와 gait parameter를 설정으로 분리하고, tripod 외 wave/amble/ripple을 지원한다. IMU body compensation과 inclination compensation도 선택 기능으로 분리한다. | 저장소 내 BSD/MIT 변형 라이선스 |
| [KevinOchs/hexapod_ros](https://github.com/KevinOchs/hexapod_ros) | sinusoidal tripod/ripple gait를 분리하고 IMU 기반 auto body leveling을 선택 기능으로 둔다. 자세 보정은 보행 생성과 분리하고 OFF 경로를 보존한다. | [BSD 3-Clause 계열 LICENSE](https://github.com/KevinOchs/hexapod_ros/blob/master/LICENSE) |
| [mithi/hexapod](https://github.com/mithi/hexapod) | 몸체 3D 자세·이동을 발 좌표 변환에 반영한 뒤 다리별 IK를 푸는 구조와 tripod/ripple 시뮬레이션을 제공한다. | [Apache License 2.0](https://github.com/mithi/hexapod/blob/master/LICENSE) |
| [Static stability margin 연구](https://www.mdpi.com/2076-3417/10/8/2959) | 접지 발의 support polygon과 투영 무게중심 사이 최소 거리를 정적 안정성 지표로 사용한다. | CC BY 4.0 |

공개 프로젝트의 수치·코드는 복사하지 않았다. 현재 ARES의 실제 링크 길이, 서보
중립, tripod frame을 유지하고 아키텍처 원칙과 검증 기준만 독립적으로 적용했다.

## ARES에 적용한 검증 원칙

### Tripod 위상

현재 그룹은 `LF/RM/LR`와 `RF/LM/RR`이며 각 그룹에 앞·중간·뒤 다리와 좌·우가
교대로 포함된다. 두 그룹이 swing/stance를 교대하는 현재 `PHASES` 구조는 공개
레퍼런스의 alternating tripod 원칙과 일치한다. 물리 그룹이나 프레임 수는 바꾸지
않았다.

### Body IK와 workspace backoff

자세 보정은 planner의 발 목표에 누적하지 않고, IK 직전에 몸체 중심 inverse
roll/pitch 회전을 복사본에만 적용한다. 보정 목표가 안전한 서보 명령으로 변환되지
않으면 `100/75/50/25/0%` 순으로만 축소한다. 무보정 목표도 불가능할 때 기존 gait
error 경로를 사용한다. 이 방식은 관절 제한을 우회하거나 도달 불가능한 코사인 값을
강제로 통과시키지 않는다.

### 전환 평활화와 착지

현재 swing, stance, stand 전환은 경계 속도와 가속도가 0인 minimum-jerk 진행률을
사용한다. STOP에서는 먼저 현재 XY 위치로 착지하고 중립 자세로 이동한다. 방향 전환
중단 후 첫 명령의 관절 변화량도 테스트로 제한한다. 2026-09-16부터 중립 복귀는
접지발을 끌지 않도록 Tripod A/B 그룹별 swing으로 수행한다. 외부 프로젝트의 보폭, 높이,
속도 값은 가져오지 않았다.

### Support polygon

접지 중인 세 발의 몸체 좌표 convex hull과 몸체 원점 사이 signed margin을 계산하는
회귀 테스트를 추가했다. 현재 계획 궤적에서 몸체 원점을 CoM 투영의 대용값으로 둘 때
한 사이클 최소값은 다음과 같다.

- 전진/후진: 약 67.96 mm
- 좌/우 제자리 회전: 약 85.65 mm

이는 **계획 기하 검증**일 뿐 실제 정적 안정성 측정이 아니다. 배터리, Jetson,
배선까지 포함한 실제 무게중심 위치와 발 접촉 여부가 아직 입력되지 않기 때문이다.
실제 CoM과 발 접촉 센서가 확보되기 전에는 이 값을 안전 인증이나 자동 속도 증가의
근거로 사용하지 않는다.

## 보류한 변경

- 접촉 감지 기반 조기/지연 착지는 발 접촉 센서 계약이 없으므로 구현하지 않았다.
- support margin 기반 보폭·속도 자동 조정은 실제 CoM과 마찰계수가 없어 구현하지
  않았다.
- 당시 보류했던 Ripple/Wave는 현재 Pi와 Arduino 시험 스케치가 지원하며,
  2026-09-16에 지지발 궤적과 진입·반복 테이블을 재검증했다.
- Webots 물리 비교는 GUI display가 없는 현재 실행 환경에서는 수행할 수 없다. 동일
  planner의 수치 sweep과 관절 명령 회귀를 선행 검증으로 유지한다.

## 전기·고장 안전 검토

MPU6050과 PCA9685가 같은 I²C 버스에 있으므로 Wire timeout은 단순 센서 오류가 아니라
서보 출력 갱신 신뢰성 상실로 취급한다. Arduino는 이를 재부팅까지 latch하고 새 보행
frame과 재-ARM을 거부하며, `busFault`를 Pi에 전송한다. Pi는 정상 telemetry로 오인하지
않고 즉시 hardware ERROR/reconnect 경로로 넘긴다.

[NXP PCA9685 데이터시트](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf)의 active-low
`OE`는 모든 PWM 출력을 비동기 차단할 수 있다. 다만 현재 배선에서 OE가 어느 Mega
핀에 연결되는지 확정되지 않았으므로 임의의 핀을 코드에 지정하지 않았다. 다음 하드웨어
개정에서 pull-up/down을 포함한 fail-safe 회로와 MCU watchdog을 함께 검증해야 한다.

[Adafruit의 PCA9685 전원 지침](https://learn.adafruit.com/16-channel-pwm-servo-driver/hooking-it-up)에
따라 서보 V+는 로직/Arduino 5 V와 분리된 SBEC에서 공급하고 공통 GND만 공유해야 한다.
18개 서보의 stall current와 배선 전압강하를 실측하기 전에는 brownout 내성을 승인하지
않는다.
