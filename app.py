import json
import time
import random
import paho.mqtt.client as mqtt

MQTT_BROKER = "localhost" 
MQTT_PORT = 1883
SENSOR_TOPIC = "hexapod/ARES-TEST/sensors"
ALERT_TOPIC = "hexapod/ARES-TEST/alert"

client = mqtt.Client()

try:
    client.connect(MQTT_BROKER, MQTT_PORT, 60)
    print("MQTT 브로커 연결 성공")
except Exception as e:
    print(f"연결 실패: {e}")
    exit()

def send_data():
    while True:
        current_posX = round(random.uniform(0.0, 50.0), 2)
        current_posY = round(random.uniform(0.0, 50.0), 2)
        survival_rate = round(random.uniform(0.1, 0.95), 2) 

        sensor_data = {
            "robotId": "ARES-TEST",
            "missionId": 1, 
            "timestamp": int(time.time() * 1000),
            "gyro": {
                "gyroX": round(random.uniform(-5.0, 5.0), 2),
                "gyroY": round(random.uniform(-5.0, 5.0), 2),
                "gyroZ": round(random.uniform(-5.0, 5.0), 2),
                "accelX": round(random.uniform(0.0, 1.0), 2),
                "accelY": round(random.uniform(0.0, 1.0), 2),
                "speed": 0.5
            },
            "distance": {
                "front": random.randint(30, 200)
            },
            "gas": {
                "level": round(random.uniform(10.0, 20.0), 2)
            },
            "ai": {
                "survivalRate": survival_rate
            },
            "position": {
                "posX": current_posX,
                "posY": current_posY,
                "heading": 90.0
            }
        }
        
        client.publish(SENSOR_TOPIC, json.dumps(sensor_data))
        print(f"센서데이터 보냄: 위치({current_posX}, {current_posY}), 가스({sensor_data['gas']['level']})")

        if survival_rate > 0.8:
            alert_data = {
                "robotId": "ARES-TEST",
                "missionId": 1,
                "timestamp": int(time.time() * 1000),
                "survivalRate": survival_rate,
                "posX": current_posX,
                "posY": current_posY,
                "heading": 90.0
            }
            client.publish(ALERT_TOPIC, json.dumps(alert_data))
            print(f"생존자 발견 백엔드로 전송함. 확률: {survival_rate}")

        time.sleep(1) 

if __name__ == "__main__":
    send_data()