import cv2
from camera_gui import CameraGUI

# Przykłady użycia różnych źródeł kamery:
# 1. Lokalna kamera laptopa: cam_source=0 lub cam_source="0"  
# 2. HTTP stream z server.py: cam_source="http://127.0.0.1:5000"
# 3. Zewnętrzny IP: cam_source="http://192.168.0.101:5000"
# 4. RTSP stream: cam_source="rtsp://example.com/stream"

# Utwórz i uruchom aplikację GUI
app = CameraGUI(cam_source="0")
app.run()




      