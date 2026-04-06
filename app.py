import cv2
import json
import time
import threading
import paho.mqtt.client as mqtt
from flask import Flask, Response
from flask_cors import CORS
from ultralytics import YOLO
from picamera2 import Picamera2

app = Flask(__name__)
CORS(app)

model = YOLO('yolov8n.pt')

picam2 = Picamera2()
config = picam2.create_video_configuration(
    main={"size": (640, 480)}
)
picam2.configure(config)
picam2.start()

#mqtt
MQTT_BROKER = "localhost"
MQTT_TOPIC_SENSORS = "ares/robot/sensors"
mqtt_client = mqtt.Client()

def on_connect(client, userdata, flags, rc):
    print(f"MQTT 브로커 연결 성공 (결과코드: {rc})")

mqtt_client.on_connect = on_connect
try:
    mqtt_client.connect(MQTT_BROKER, 1883, 60)
    mqtt_client.loop_start()
except:
    print("MQTT does not works.")


def send_fake_sensors():
    import random
    while True:
        sensor_data = {
            "robotId": "ARES-01",
            "gyroZ": round(random.uniform(-5, 5), 2),
            "accelX": round(random.uniform(0, 1), 2),
            "speed": round(random.uniform(0.5, 1.2), 2),
            "frontDistance": random.randint(30, 200),
            "survivalRate": round(random.uniform(0.1, 0.9), 2),
            "batteryLevel": 85
        }
        
        
        mqtt_client.publish(MQTT_TOPIC_SENSORS, json.dumps(sensor_data))
        print(f"[MQTT] Sent: {sensor_data}")
        time.sleep(1)

threading.Thread(target=send_fake_sensors, daemon=True).start()

def generate_frames():
    while True:
        frame = picam2.capture_array()
        frame = frame[:, :, :3]
        frame = frame[:, :, ::-1]
        results = model(frame, imgsz=320, conf=0.5, device='cpu', verbose=False)
        annotated_frame = results[0].plot()
        ret, buffer = cv2.imencode('.jpg', annotated_frame)
        if not ret:
            continue

        frame_bytes = buffer.tobytes()

        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')


@app.route('/video_feed')
def video_feed():
    return Response(
        generate_frames(),
        mimetype='multipart/x-mixed-replace; boundary=frame'
    )


if __name__ == "__main__":
    print("Flask 서버 실행 중...")
    app.run(host='0.0.0.0', port=5000, threaded=True)
