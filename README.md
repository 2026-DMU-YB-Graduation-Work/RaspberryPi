# Raspberry Pi runtime

1. Raspberry Pi OS에서 `python3-picamera2`를 설치한다.
2. 가상환경에서 `pip install -r requirements.txt`를 실행한다.
3. `ares.env.example`을 `/etc/ares/ares.env`로 복사하고 실제 값을 넣은 뒤 파일 권한을 `600`으로 제한한다.
4. Mosquitto CA 인증서와 로컬 YOLO 모델 파일을 배포한다. 모델은 실행 중 자동 다운로드하지 않는다.
5. `python3 app.py`를 systemd 서비스로 실행한다.

영상 엔드포인트는 Spring 백엔드가 보내는 `X-Ares-Video-Key` 헤더가 있어야 접근할 수 있다.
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
CA 인증서 SAN은 실제 broker hostname과 일치해야 하며 `ARES_MQTT_CA_CERT`는 서비스
계정만 읽을 수 있게 한다.

명령은 `commandId`, `gait`, `issuedAt`을 사용한다. Pi는 유효 명령에 `RECEIVED`, 해당
보행 frame의 Arduino ACK 확인에 `APPLIED`, NACK/timeout/하드웨어 오류에 `FAILED`를
`hexapod/{robotId}/command-result`로 발행한다. 센서 `timestamp`는 Pi 측 측정 시각이다.

Arduino Mega 연결이 완료된 경우에만 로봇 상태를 `ONLINE`으로 발행한다. 시리얼 연결
실패, 5초 이상 수신 중단 또는 보행 프레임 오류가 발생하면 `ERROR`를 발행하고 5초마다
재연결한다. 카메라 초기화와 프레임 수집도 실패 시 백그라운드에서 자동 재시도한다.

운영 검증에서는 올바른 계정의 command subscribe와 sensor/status/result publish, 다른
robot topic·익명·잘못된 CA·hostname 접근 거부, broker 재시작 후 LWT/retained status,
동일 `commandId`의 `RECEIVED` 뒤 `APPLIED/FAILED`, 단절 시 STOP/HOLD와 오래된 명령
거부를 실제 TLS broker에서 확인한다.
