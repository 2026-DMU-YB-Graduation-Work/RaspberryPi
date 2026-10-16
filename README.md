# Raspberry Pi runtime

1. Raspberry Pi 4B 또는 Pi 5에 64-bit Raspberry Pi OS Bookworm을 설치하고 업데이트한다.
2. `python3-picamera2`와 `python3-venv`를 apt로 설치하고 `rpicam-hello`로 카메라를 확인한다.
3. `python3 -m venv --system-site-packages .venv`로 Picamera2가 보이는 가상환경을 만든 뒤 `.venv/bin/pip install -r requirements.txt`를 실행한다.
4. `ares.env.example`을 `/etc/ares/ares.env`로 복사하고 실제 값을 넣은 뒤 파일 권한을 `600`으로 제한한다.
5. Mosquitto CA 인증서와 로컬 YOLO 모델을 배포한다. 모델은 실행 중 자동 다운로드하지 않는다.
6. `.venv/bin/python app.py`를 systemd 서비스로 실행한다.

Pi에서 `ARES_ENABLE_YOLO=true`가 기본값이다. `ARES_YOLO_BACKEND=ultralytics`(기본값)는
로컬 `.pt` 파일 또는 NCNN 모델 디렉터리를, `hailo`는 Hailo-8용 COCO YOLOv8 `.hef`를
`ARES_YOLO_MODEL`로 사용한다. 상대 경로는 `app.py`가 있는 디렉터리를 기준으로 한다.
카메라는 OpenCV가 바로 처리할 수 있는 `RGB888`(배열의 실제 순서는 BGR)로 받는다.
For a USB UVC webcam, set `ARES_CAMERA_BACKEND=opencv`,
`ARES_CAMERA_DEVICE=/dev/video0`, and `ARES_CAMERA_FPS=30`. The OpenCV
backend requests MJPG to reduce USB bandwidth and CPU overhead.

`ARES_CAMERA_WIDTH`/`HEIGHT`(기본 640×480), `ARES_YOLO_IMAGE_SIZE`(기본 320),
`ARES_YOLO_CONFIDENCE`(기본 0.5), `ARES_YOLO_MAX_FPS`(기본 5),
`ARES_VIDEO_JPEG_QUALITY`(기본 80)로 CPU·메모리·네트워크 부하를 조절한다. 모델 로드 실패 시 MQTT·하드웨어 제어는 계속 실행하지만
`/video_feed`는 503을 반환한다. 추론 실패 시에도 원본 영상을 분석 영상으로
대체하지 않고, `/health`의 `videoFresh`/`yoloError`에서 상태를 확인한다.
Pi 4B의 실제 FPS와 온도·전원·보행 반응성은 실물 장치에서 확인해야 한다.

### Raspberry Pi 5 전환

#### Hailo-8 카메라 독립 시험

현장 확인 환경은 Pi 5, Debian 13 Trixie aarch64, Hailo-8, HailoRT/드라이버/펌웨어
4.23.0이다. `hailortcli run`의 시험 입력 추론과 `.venv`의 `hailo_platform` import까지
확인되었다. 2026-10-14 현장 시험에서 카메라 198프레임 중 160프레임에서 사람을 탐지했고,
최고 confidence 0.95, HailoRT 호출 약 11~13ms였다. 시험의 약 9.9 FPS는 10 FPS 제한을
포함한 값이며 운영 웹 영상·동시 보행 성능은 별도 확인한다.

`hailo_camera_smoke.py`는 `/usr/share/hailo-models/yolov8s_h8.hef`의 RGB UINT8
640×640 입력과 COCO 80클래스 NMS 출력을 대상으로 한다. OpenCV BGR 프레임을
중앙 letterbox/RGB로 변환하고, person(class 0) 박스를 원본 영상 좌표로 복원한다.
Arduino·MQTT·운영 `app.py`를 import하지 않는 독립 진단이다. 로봇 정지 완료를 확인한 후
카메라를 점유한 `app.py`를 종료하고 실행한다. SSH에서도 화면 창 없이 동작한다.
공통 변환을 사용하는 `hailo_detector.py`도 같은 디렉터리에 배포한다.

```bash
.venv/bin/python hailo_camera_smoke.py --camera /dev/video0 --seconds 20
```

실행마다 새 `hailo-smoke-<시각>` 디렉터리에 `latest.jpg`와 탐지가 있을 때만
`best-person.jpg`를 저장한다. `--output`으로 지정한 디렉터리도 새 경로여야 한다.
`--confidence` 기본값은 0.5이고 HEF 자체 임계값 때문에 최솟값은 0.2다.
사람 0건은 추론 실패와 다르게 보고한다. 카메라/NPU/출력 형식/저장 오류는 실패로 종료한다.
시험은 최대 약 10 FPS로 제한하며 `infer_ms`는 HailoRT 호출 시간,
`loop_fps`는 캡처·전처리·추론 등을 포함한 시험 루프 속도다.

로컬 좌표/출력 검증: `python3 -m unittest discover -s RaspberryPi -p 'test_hailo_camera_smoke.py'`
(저장소 루트에서 실행, Hailo 장치 불필요).
API 형식은 [HailoRT 4.23 소스](https://github.com/hailo-ai/hailort/blob/v4.23.0/hailort/libhailort/bindings/python/platform/hailo_platform/pyhailort/pyhailort.py)를 따른다.
이 시험만으로 운영 앱이 Hailo를 사용하는 것은 아니다. 다음 환경 설정을 적용해야 한다.

#### Hailo-8 운영 앱 연결

`app.py`와 `hailo_detector.py`를 함께 Pi에 배포하고 `local.env`의 기존 항목을 수정한다
(중복 항목을 뒤에 추가하지 않는다). 카메라와 MQTT/TLS 설정은 기존 값을 사용한다.

```dotenv
ARES_ENABLE_YOLO=true
ARES_YOLO_BACKEND=hailo
ARES_YOLO_MODEL=/usr/share/hailo-models/yolov8s_h8.hef
ARES_YOLO_IMAGE_SIZE=640
ARES_YOLO_CONFIDENCE=0.5
ARES_YOLO_MAX_FPS=10
```

```bash
ARES_ENV_FILE="$PWD/local.env" .venv/bin/python app.py
```

시작 로그 `YOLO model ready: backend=hailo`는 모델 형식 확인,
`YOLO first frame: backend=hailo`는 첫 추론/JPEG 생성 성공을 뜻한다.
`/health`의 `yoloBackend=hailo`, `videoFresh=true`, `yoloError=null`과 웹의 사람 박스를
함께 확인한다. `yoloInferenceMs`는 전처리·HailoRT 호출·박스 그리기를 포함한 마지막 처리
시간이며 시험 스크립트의 `infer_ms`와 범위가 다르다. 실패 시 null로 초기화한다.
HEF 모델의 RGB UINT8 NHWC 640×640, COCO 80클래스 NMS-by-class 형식을 검사한다.
라벨 순서는 HEF만으로 검증할 수 없으므로 배포된 COCO `yolov8s_h8.hef`를 사용한다.
추론 stream timeout은 2초이며, 실패한 장치 자원은 해제한 뒤 다음 worker 재시도에서 연다.
Hailo 실패 시 CPU 또는 원본 영상으로 자동 전환하지 않는다.

브로커 ACL에서 **Pi 로그인 계정**에 `hexapod/robot-01/alert` 쓰기 권한이 필요하다.
기존 배포 ACL에 이 권한이 Jetson 계정에만 있다면 아래 줄을 `user robot-01` 영역에 추가하고
Mosquitto 설정을 reload한다. Pi의 robotId가 다르면 topic도 그 값에 맞춘다.

```text
topic write hexapod/robot-01/alert
```

alert의 캡처 시각·프레임 좌표·confidence·위치 추정·eventId·QoS·cooldown 계약은 기존과 같다.
화면의 모든 사람에게 박스를 그리지만 alert에는 최고 confidence의 한 박스를 사용한다.
백엔드·프론트엔드의 기존 영상 URL과 DTO를 변경할 필요는 없다.
운영 앱의 NPU 자원 생성·해제와 실패 처리는 호스트 테스트로 확인했으며,
실물 웹 영상·alert 수신·동시 보행의 최종 확인은 배포 후 수행한다.

현재 코드는 Pi 4B와 Pi 5에서 같은 Picamera2/libcamera API를 사용한다. Arduino Mega도
GPIO UART가 아니라 USB `/dev/ttyACM0`로 연결하므로 Pi 5의 UART 배치 변경에 영향을 받지 않는다.
Ultralytics 경로의 `ARES_YOLO_MODEL`은 기존 `.pt` 파일과 NCNN 모델 디렉터리를 허용한다.
Hailo-8을 사용하는 Pi 5에서는 위 HEF 설정을 사용한다. 모델 형식을 바꾼 뒤에는
기존 검증 영상으로 confidence와 bbox가 같은 기준을 유지하는지 확인한다.

Pi 5로 옮길 때는 다음 하드웨어 항목을 다시 확인한다.

- Pi 5는 카메라 커넥터가 22핀이라 기존 Pi 4B용 15핀 카메라 케이블에는 15핀-22핀 케이블이 필요하다.
- 64-bit Raspberry Pi OS Bookworm에서 `rpicam-hello`를 먼저 통과시킨다.
- YOLO 연속 추론에는 안정적인 Pi 5 전원과 냉각을 사용하고 throttling 여부를 확인한다.
- Arduino를 연결한 뒤 `/dev/ttyACM0`가 유지되는지 확인한다. 다른 USB ACM 장치가 함께 있으면
  `/dev/serial/by-id/`의 고정 경로를 `ARES_SERIAL_PORT`에 사용하는 편이 안전하다.
- `/health`의 `camera`, `videoFresh`, `yolo`, `arduino`, `mqtt`를 모두 확인한 뒤 실물 보행을 시작한다.

Spring의 `ARES_VIDEO_ACCESS_KEY`를 Pi의 키와 동일하게 설정하고
`ARES_VIDEO_ALLOWED_HOSTS`에 Pi 호스트/IP를 등록한다. 관리자 화면의 로봇 영상
주소를 `http://<Pi-IP>:5000/video_feed`로 변경한다. React는 인증된
`/api/video/{robotId}`만 호출한다. Jetson 탐지 서비스를 중지하여 같은 로봇의
alert가 중복 발행되지 않게 한다. 환경 파일 예제와 코드 변경은 실행 중인 원격 Pi나
Spring의 설정·DB에 자동 반영되지 않는다.

운영용 Arduino `main.ino`는 유효한 EEPROM trim이 없으면
`NACK:HELLO:CALIBRATION_REQUIRED`를 반환하며 서보 출력을 활성화하지 않는다.
받침대에서 `Arduino/ARES/ARES.ino`의 보정 절차를 수행하고 `V`로 저장한 뒤 운영 펌웨어로
전환한다. Pi는 이 거부 사유를 관제 화면에 전달한다. 저장된 trim만으로 PWM 범위·링크 길이·
실제 관절 방향이 검증되는 것은 아니므로 실물 확인은 계속 필요하다.

### MQTT 접속 설정

Pi는 브로커의 LAN 주소에 연결한다. 예제의 `Dogsign25.local`은 현재 로컬
브로커 서버 인증서에 있는 이름이며, Pi에서 이 이름이 실제 브로커 LAN IP로 해석되어야 한다.
백엔드의 `localhost`는 Mosquitto와 같은 PC에서 실행되는 경우를 뜻한다.
루트 `env.example`은 파일 위치 안내이며 Pi 실행 설정으로 복사하지 않는다.
Pi는 `ARES_ENV_FILE` 또는 `/etc/ares/ares.env`를 읽지만, 이미 설정된 프로세스 환경변수가 우선한다.
주소·인증서·이름 해석 확인 방법은 [MQTT 설정 안내](../docs/mqtt-configuration.md)를 따른다.

Pi의 분석 영상 엔드포인트는 Spring이 보내는 `X-Ares-Video-Key` 헤더가 있어야 접근할 수 있다.
MQTT TLS와 사용자 인증은 기본적으로 필수이며, 로봇별 topic ACL도 Mosquitto에서 설정해야 한다.

권장 Mosquitto ACL은 backend와 robot 계정을 분리한다. robot username을 robotId와 같게
만들면 다음 pattern을 사용할 수 있다.

```text
user ares-backend
topic read hexapod/+/sensors
topic read hexapod/+/alert
topic read hexapod/+/status
topic read hexapod/+/command-result
topic write hexapod/+/command

pattern read hexapod/%u/command
pattern write hexapod/%u/sensors
pattern write hexapod/%u/alert
pattern write hexapod/%u/status
pattern write hexapod/%u/command-result
```

익명 접속은 끄고 robot 계정의 다른 robotId topic 접근이 거부되는지 음성 테스트한다.
브로커 서버 인증서 SAN은 실제 broker hostname과 일치해야 하며 `ARES_MQTT_CA_CERT`는 서비스
계정만 읽을 수 있게 한다.

명령은 `commandId`, `gait`, `issuedAt`을 사용한다. Pi는 유효 명령에 `RECEIVED`, 해당
전환 정렬 후 첫 이동 frame의 Arduino ACK 확인에 `APPLIED`, NACK/timeout/하드웨어 오류에 `FAILED`를
`hexapod/{robotId}/command-result`로 발행한다. 센서 `timestamp`는 Pi 프레임 수신 시각이다.
온습도 `dht11.sampleAgeMs`는 Arduino가 프레임을 만들 때 마지막 유효 읽기의 나이다.
Pi는 0~5000ms 정수와 유효한 온습도 쌍을 전달하며 잘못된 나이·만료·비정상 값은 null로 처리한다.
구형 펌웨어의 나이 누락은 0으로 바꾸지 않는다. 백엔드는 수신 시각에서 나이를 빼서
온습도 기준 시각을 구하고, 탐지 이전 5초를 넘거나 시각을 모르면 환경점수를 평가 대기로 둔다.
이 계산은 직렬 전송 지연을 제거하지 않는 추정치다. 상세 계약은 [프로토콜 문서](../docs/protocol.md)를 따른다.
실제 ARES의 전방은 카메라 장착면이다. 기존 Antdroid 플래너 좌표에서 이 방향은 `-1.0`이므로
`WALK`는 `CAMERA_FORWARD_DIRECTION=-1.0`, `BACKWARD`는 반대인 `1.0`을 사용한다.
다리 이름과 Arduino 채널 순서는 기존 배선 호환성을 위해 변경하지 않는다.

이동 `APPLIED`는 보행 한 주기가 끝날 때까지 기다리지 않는다. STOP은 제자리 착지와
Tripod A→B 중립 복귀를 마친 뒤 마지막 frame ACK까지 확인해야 `APPLIED`를 보낸다.
이미 중립이어도 frame 한 개를 전송한다. 결과는 빠른 STOP에서도 `RECEIVED`가 먼저다.
브로커가 재연결 시 전달하는 retained 명령은 시각이 최근이어도 `RETAINED_COMMAND`로
거부하며 heartbeat를 갱신하지 않는다. `MOVE_VECTOR` 3자리 직렬화는 원래 유효한
벡터가 반올림 때문에 크기 `0.05~1.0`을 벗어나지 않게 보정한다.

### 보행 모드·속도·벡터 이동

`ARES_GAIT_MODE`는 `TRIPOD`, `RIPPLE`, `WAVE` 중 하나다. Tripod은 3개,
Ripple은 2개, Wave는 1개 다리를 한번에 들며 각각 3개, 4개, 5개
다리로 몸체를 지지한다. 속도는 `ARES_GAIT_PROFILE=SAFE`(18 frame/80 ms)와
`NORMAL`(12 frame/60 ms) 중 선택한다. NORMAL Tripod의 명목 1주기는 1.44초로
SAFE의 2.88초보다 2배 빠르지만, 반드시 받침대 위 시험 후 적용한다.
Pi의 프레임 전송기와 Arduino `main.ino`는 모두 관절당 240°/s 상한을 계속
적용한다.
STOP이나 방향 전환이 ACK 대기 직후 들어와도 이미 적용한 프레임의 hold 시간은
끝까지 유지한다. 이후 기존 동작을 취소하고 착지·중립 정렬로 넘어가며, 명령 변경으로
연속 프레임 사이 간격이 0이 되지 않는다. 이 시간은 SAFE 최소 80 ms, NORMAL 최소
60 ms이며 관절 이동량에 따른 속도 제한이 더 길면 그 시간을 따른다.

Pi 직렬 연결은 pySerial의 POSIX `exclusive` 잠금을 요청한다. 같은 잠금을 사용하는
앱의 중복 연결은 거부하지만 이를 사용하지 않는 시리얼 모니터까지 차단하는 것은 아니다.
`BAD_SHAPE`, 깨진 `IMU:` JSON 등이 발생하면 몸체를 지지하고 이동을 중단한 뒤
`fuser -v /dev/ttyACM0`으로 포트 점유를 확인한다. `app.py`, `gait.py`, Arduino 시리얼
모니터를 동시에 실행하지 않는다. 정상 형식으로 전송된 프레임도 배선·전원·USB 또는
센서 읽기와 UART 수신의 충돌로 손상될 수 있다. 각 프레임은 `crc` FNV-1a 32비트
체크섬을 포함하며 Arduino가 PWM 적용 전에 검증한다. ACK 유실이나 `BAD_SHAPE`,
`ANGLE_RANGE`, `CHECKSUM`으로 확인된 전송 손상에는 같은 `seq`와 동일한 프레임을
0.2초 간격으로 최대 4회 재전송한다. Arduino는 정확히 일치하는 마지막 수락 프레임에
PWM을 다시 쓰거나 watchdog 시간을 연장하지 않고 ACK만 재응답한다. 다른 내용으로
같은 `seq`를 재사용하면 `SEQUENCE_REUSE`로 거부한다. 최초 전송부터 재응답 대기까지
0.95초를 넘기거나 네 번의 재전송도 실패하면 기존처럼 연결 해제와 하드웨어 잠금으로 종료한다.
`ARES_SERIAL_DEBUG=true`는 전송 원문 확인용이며 받침대 위 시험에서만 사용한다.
프레임 ACK 제한은 기본 0.75초이며 `ARES_FRAME_ACK_TIMEOUT_SEC`로 0.25~0.90초 범위에서만
설정할 수 있다. Mega의 1초 motion watchdog보다 짧게 유지하고 재전송의 전체 제한도
최초 전송 기준 0.95초로 둔다. Pi 4B에서 카메라·MQTT와 UART telemetry가 겹칠 때 발생하는 짧은
스케줄링 지연은 허용하지만 NACK, 연결 세대 변경 또는 0.90초를 넘긴 무응답은 즉시
실패로 처리한다.

모든 지지발에 동일한 평행이동 또는 몸체 중심 원호 회전을 적용한다. 초기 자세에서
지지발 하나가 보폭 경계에 닿으면 해당 지지 그룹 전체의 이동량을 줄인다.
STOP은 보행 모드와 관계없이 최대 55프레임(기본 hold 합 4.40초)을 사용한다.
여기에는 ACK/직렬 전송/스케줄링 시간이 추가되며 실제 정지 시간의 보장값은 아니다.

MQTT `gait` 필드의 `MOVE_VECTOR:x,y`로 임의 방향을 지정한다. 좌표는
`-X=카메라 전방`, `-Y=카메라 왼쪽`, `+Y=카메라 오른쪽`이며 크기 `0.05~1.0`만 받는다. 예:

```text
MOVE_VECTOR:0.000,-1.000    # 카메라 왼쪽 평행이동
MOVE_VECTOR:0.000,1.000     # 카메라 오른쪽 평행이동
MOVE_VECTOR:-0.707,-0.707   # 카메라 전방+왼쪽 대각선
```

직접 직렬 시험은 다음과 같다.

```bash
ARES_GAIT_PROFILE=NORMAL python3 gait.py walk --gait-mode TRIPOD --cycles 1
python3 gait.py strafe-left --gait-mode RIPPLE --cycles 1
python3 gait.py vector --vector-x -0.6 --vector-y 0.8 --gait-mode WAVE --cycles 1
```
모든 QoS 1 발행은 Paho의 로컬 제출 성공과 broker `PUBACK` 성공을 구분한다. 별도 bounded
tracker가 `ARES_MQTT_PUBACK_TIMEOUT_SEC` 안의 확인만 성공으로 처리하므로 MQTT callback,
Arduino 수신 및 gait worker를 기다리게 하지 않는다. sensor/status/alert의 추적 용량
`ARES_MQTT_PUBACK_MAX_PENDING`과 command-result 전용 용량
`ARES_MQTT_COMMAND_PUBACK_MAX_PENDING`은 분리된다. 따라서 telemetry 포화가
`RECEIVED`→`APPLIED/FAILED` 제출 순서를 막지 않는다. `RECEIVED` 제출에 실패한 command의
terminal 결과는 단독 제출하지 않고 fail-closed 처리한다. 각 용량이 차면 새 발행은 broker
제출 전에 거부되며 Paho 자체 outbound queue도 `ARES_MQTT_MAX_QUEUED_MESSAGES`로 제한한다.
이 Paho 상한은 두 PUBACK tracker 상한의 합 이상이어야 command-result용 공간을 telemetry가
잠식하지 않는다. 잘못된 조합은 하드웨어 초기화 전에 시작을 거부한다.
사람 탐지 cooldown은 alert의 `PUBACK`가 확인된 시점부터 시작하며,
timeout·단절·용량 초과는 실패 재시도 간격을 적용한다. timeout 뒤 도착한 ACK는 이미 실패
처리된 시도를 성공으로 되돌리지 않는다. Paho는 개별 QoS 제출 취소 API를 제공하지 않으므로
timeout 항목은 실제 ACK 또는 disconnect까지 tracker 용량을 계속 점유한다. 이 방식으로
timeout 재시도가 Paho 내부 큐를 상한 너머로 누적시키지 않는다.

Arduino Mega 연결이 완료된 경우에만 로봇 상태를 `ONLINE`으로 발행한다. 시리얼 연결
실패, 5초 이상 수신 중단 또는 보행 프레임 오류가 발생하면 `ERROR`를 발행하고 5초마다
재연결한다. 단, Arduino가 `I2C_TIMEOUT`, `SERIAL_TIMEOUT_LATCHED` 또는 motion latch
영속화 실패를 반환하면 같은 프로세스에서 serial port를 다시 열지 않는다. 포트 open의
DTR reset으로 안전 latch를
지울 수 있기 때문이다. 또한 마지막 요청·적용 상태가 모두 STOP으로 확인되지 않은 동안
serial read/watchdog이 끊기면 Arduino의 timeout status와 EEPROM write가 함께 유실된
최악 경로로 간주한다. 이때 `ARES_HARDWARE_LOCKOUT_FILE`에 원인을 원자적으로 기록하고 Pi
프로세스 재시작 뒤에도 serial open을 거부한다. 서비스 계정은 해당 경로의 상위 디렉터리에
쓰기 권한이 있어야 한다. 몸체를 받치고 Arduino의 supported latch clear와 Mega reset을
완료한 뒤에만 Pi 서비스를 정지한 상태에서 이 host lockout 파일을 현장 절차로 삭제한다.
안전 절차를 우회하지 않도록 전원을 점검하고 프로세스를 명시적으로 재시작해야 한다. 카메라 초기화와
프레임 수집도 실패 시 백그라운드에서 자동 재시도한다.

Pi는 비STOP 명령을 적용하기 전에 같은 파일에 motion guard를 원자적 replace와 `fsync`로
write-ahead하고 다시 읽어 검증한다. 저장할 수 없으면 `RECEIVED`도 발행하지 않고 이동을
거부한다. 정상 실행 중 이 guard는 Arduino가 물리 STOP frame을 적용한 뒤에만 제거된다.
이동 guard 저장부터 명령 적용까지와 STOP의 guard 제거는 같은 잠금으로 직렬화하고,
제거 직전에 현재 요청·적용 상태가 모두 STOP인지 다시 검사한다. 따라서 이전 STOP의
늦은 callback이 새 이동의 guard를 지우지 않는다.
MQTT disconnect, gait ACK timeout 또는 현재 serial/control transport 장애가 요청·적용 상태를
불확실하게 만들면 guard를 hard lockout 원인으로 승격한다. 다음 프로세스는 serial port를 열지
않으므로 `RECEIVED` 직후 disconnect가 STOP 뒤 WALK로 역전되는 경로도 차단된다.

보호된 `/health`는 camera, video worker, Arduino, MQTT command subscription과 최근
outbound `PUBACK` 확인이 모두 준비된 경우에만 `status: ok`를 반환한다. 최초 연결은 status
발행의 PUBACK가 확인되기 전까지 degraded다. 하나라도 준비되지 않으면 HTTP 응답 자체는
200을 유지하되 `status: degraded`와 각 상태(`camera`, `videoWorker`, `videoFresh`,
`yolo`, `yoloError`, `arduino`, `mqtt`, `mqttPublishConfirmed`)로 원인을 제공한다. timeout, queue full, 제출 오류 또는
disconnect는 `mqttPublishConfirmed`를 false로 만들고 다음 정상 PUBACK가 true로 복구한다.

운영 검증에서는 올바른 계정의 command subscribe와 sensor/status/result publish, 다른
robot topic·익명·잘못된 CA·hostname 접근 거부, broker 재시작 후 LWT/retained status,
동일 `commandId`의 `RECEIVED` 뒤 `APPLIED/FAILED`, 단절 시 STOP/HOLD와 오래된 명령
거부를 실제 TLS broker에서 확인한다.

## MPU6050 자세 보정

Arduino는 MPU6050을 100 Hz로 읽어 Roll/Pitch를 추정하고, 25 Hz의 최신값 전용
`IMU:` 시리얼 행을 보낸다. Pi는 이 값을 `posture.py`의 thread-safe snapshot에 저장하며
`gait.py`가 기존 IK를 호출하기 직전에만 몸체 역회전 보정을 적용한다. `IK.py`의 링크 길이,
부호와 관절 계산은 변경하지 않는다.

새 IMU sample 또는 failure/bus-fault 상태가 바뀔 때만 행을 받는다. failure 상태가 먼저
바뀌어 동일 sequence의 `valid:false` 진단이 한 번 도착하면, Pi는 필수 필드와 기존
seq/millis 일치를 검증한 뒤 protocol 생존 신호로만 인정하고 자세 snapshot은 덮어쓰지
않는다. `busFault:true`는 sequence보다 먼저 처리하며 `busFaultSource`를 lockout 사유에
포함한다.

`ARES_ENABLE_IMU` 기본값은 `true`이다. `false`면 Pi가 `HELLO:IMU_OFF`를
보내고 Arduino의 정확한 `ACK:HELLO:IMU_OFF`를 받아야만 연결을 완료한다.
기존 firmware의 `ACK:HELLO`로 downgrade하거나 기존 `HELLO`로 재시도하지
않는다. IMU를 끄려면 두 설정을 함께 적용한다.

IMU 사용 handshake 중 Mega가 `NACK:HELLO:IMU_WARMING_UP`을 반환하면 Pi는
전체 handshake 제한시간 안에서 같은 `HELLO`만 재시도한다. 이는 출력 OFF 상태의
초기 센서 안정화 전용이며 `I2C_TIMEOUT`, `SERVO_HW` 등 다른 NACK은 즉시 실패한다.
이미 성공한 동일 모드 HELLO는 ACK만 다시 받고 동작 watchdog을 연장하지 않는다.

```text
ARES_ENABLE_IMU=false
ARES_POSTURE_ENABLED=false
```

`ARES_ENABLE_IMU=false`와 `ARES_POSTURE_ENABLED=true`를 같이 설정하면 자세
보정에 필요한 입력을 확인할 수 없으므로 시리얼 포트를 열기 전에 시작을
거부한다. boolean 설정은 `true/false`, `1/0`, `yes/no`, `on/off`만
허용하며 다른 값은 시작 오류로 처리한다.

자세 보정은 기본적으로 켜져 있다. 단, 유효하고 0.2초 이내의 MPU 샘플에만
개입하며 stale/invalid에서는 0도로 복귀한다. 축이 아직 확인되지 않은 실물은
IMU 센서 데이터는 유지하되 보정만 빼려면 `ARES_POSTURE_ENABLED=false`로
받침대 시험을 먼저 수행한다. 실제 MPU 축과 장착 방향을
확인한 뒤 운영 설정을 true로 유지한다.
Roll/Pitch 방향이 반대라면 각 `*_SIGN`을 `-1`로 바꾼다. 보정은 코드에서 최대
`3 deg`, 변화율 `8 deg/s`로 제한되며 0.2초 이상 새 샘플이 없거나 invalid이면 이전
값을 계속 사용하지 않고 0으로 복귀한다. IK 도달 불가 시 보정량을 단계적으로 줄이고,
무보정 좌표까지 실패할 때만 기존 gait 오류 처리를 사용한다.

보정이 켜진 동안에는 STOP 상태에서도 약 80 ms 간격으로 중립 발 목표를 다시 계산한다.
따라서 IMU가 stale/fault가 되면 slew 제한에 따라 실제 서보 명령도 무보정 중립으로
복귀한다. 보정이 꺼져 있으면 STOP 후 새 프레임을 보내지 않는 기존 동작을 그대로
유지한다. `SENSOR.posture.state`는 Arduino IMU 필터 상태이며, Pi가 실제로 적용한 값은
별도의 `compensationEnabled`, `compensationState`, `compensationScale`,
`appliedRoll`, `appliedPitch`로 전달한다. 적용값 진단은 Arduino 프레임 ACK 뒤에만
확정한다. NACK/timeout이면 `INVALID`로 표시하되, 적용각은 0으로 가장하지 않고
마지막으로 ACK가 확인된 값을 유지한다.

기본 SAFE 서보 프레임 주기는 80 ms(12.5 Hz)이고 보행 위상당 18프레임이다.
NORMAL은 60 ms와 12프레임을 사용한다. Swing은
꼭대기에서 정지하지 않는 연속 아치를 사용하지만 전체 제어는 여전히 저속 보행 및 느린
몸체 수평 보정용이다.
넘어짐을 막는 고속 동적 균형 제어로 사용하면 안 된다. 실물 활성화 전에는 다음을 확인한다.

1. 받침대에서 앞/뒤 및 좌/우 기울임에 대한 Roll/Pitch 부호를 확인한다.
2. 3도 이하의 알려진 각도에서 여섯 다리의 보정 방향과 간섭을 확인한다.
3. MPU 분리와 SDA 장애 때 보정이 해제되고 Arduino가 자동으로 보행을 재개하지 않는지 확인한다.
4. 30분 정지 시험에서 드리프트, 시리얼 ACK 누락, brownout 및 I2C 오류가 없는지 확인한다.
