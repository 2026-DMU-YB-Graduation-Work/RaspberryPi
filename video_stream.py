import cv2
from flask import Flask, Response
from flask_cors import CORS
from ultralytics import YOLO
from picamera2 import Picamera2

app = Flask(__name__)
CORS(app)

model = YOLO('yolov8n.pt')

# PiCamera2 설정
picam2 = Picamera2()
config = picam2.create_video_configuration(main={"size": (640, 480)})
picam2.configure(config)
picam2.start()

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
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == "__main__":
    print("Flask 서버 실행 중...")
    app.run(host='0.0.0.0', port=5000, threaded=True)