from ultralytics import YOLO
import cv2
import time
import threading
import numpy as np
import torch
class Camera:
    """_summary_
    python=3.10.16
    Klasa do wykrywania obiektow na kamerze
     DetectObjects oraz DrawBoxes mozna wykorzystaca odzielnie, nie trzeba uzywac run
    """

    def __init__(self, model="yolov8n.pt",conf=0.5,selected_classes=0,rotate_angle=None,out_image_size=None,cam_idx=0):
        """_summary_
        Args:
            model (str, optional): wybor modelu dostepnego w ultralytics. Defaults to "yolov8n.pt".
            conf (float, optional): pewnosc z jaka model dokonuje detekcji obiektu. Defaults to 0.5.
            selected_classes (int, None, list[int] optional): wybór jakie klasy ma wykrywac model. Defaults to 0.
            image_size (touple(int), optional): zmiana rozmiaru wyswietlanego obrazu
            cam_idx (int, str, optional): indeks kamery lub URL. Defaults to 0.
        """
        self.object_model = YOLO(model)
        self.pose_model = YOLO("yolov8n-pose.pt")
        # Model segmentacji dla zakolorowania obiektów
        try:
            self.segmentation_model = YOLO("yolov8n-seg.pt")
        except:
            print("Nie można załadować modelu segmentacji, używam zwykłego modelu")
            self.segmentation_model = self.object_model
        
        # Przetwórz cam_idx - automatycznie rozpoznaj typ źródła
        self.cam_idx = self._process_camera_source(cam_idx)
        self.cam = None
        self.initialize_camera(self.cam_idx)
        self.conf = conf
        self.selected_classes = selected_classes
        self.image_size = out_image_size
        self.detection_mode = "object"  # "object" lub "pose"
        self.model = self.object_model
        self.zoom_level = 0.0  # 0.0 = brak zoom, 1.0 = 100% zoom
        self.grayscale_mode = False  # False = RGB, True = Grayscale
        
        # Nowe tryby
        self.mask_enabled = False  # Obrys i zakolorowanie obiektów
        
        # Sprawdź dostępność CUDA i ustaw device
        if torch.cuda.is_available():
            self.device = "cuda"
            print(f"✅ CUDA dostępne! Używam GPU: {torch.cuda.get_device_name(0)}")
            print(f"📊 Pamięć GPU: {torch.cuda.get_device_properties(0).total_memory / 1024**3:.1f} GB")
        else:
            self.device = "cpu"
            print("⚠️  CUDA niedostępne, używam CPU")
        
        # COCO pose keypoints connections (szkielet)
        self.pose_connections = [
            (0, 1), (0, 2), (1, 3), (2, 4),  # głowa
            (5, 6), (5, 7), (7, 9), (6, 8), (8, 10),  # ramiona
            (5, 11), (6, 12), (11, 12),  # tors
            (11, 13), (13, 15), (12, 14), (14, 16)  # nogi
        ]
        
        angles ={
            0: cv2.ROTATE_90_CLOCKWISE,
            1: cv2.ROTATE_180,
            2: cv2.ROTATE_90_COUNTERCLOCKWISE
        }
        
        if rotate_angle is not None:
            if rotate_angle in angles:
                self.angle = angles[rotate_angle]
            else: raise ValueError("Podaj 0, 1 lub 2")
        else: self.angle = None
    
    def _process_camera_source(self, cam_idx):
        """Przetwórz źródło kamery - rozpoznaj czy to URL czy lokalny indeks"""
        if isinstance(cam_idx, str):
            # Jeśli to string, sprawdź czy to URL
            if cam_idx.startswith(('http://', 'https://', 'rtsp://', 'rtmp://')):
                print(f"Używam źródła HTTP/RTSP: {cam_idx}")
                return cam_idx
            else:
                # Spróbuj przekonwertować string na int (np. "0" -> 0)
                try:
                    idx = int(cam_idx)
                    print(f"Używam lokalnej kamery o indeksie: {idx}")
                    return idx
                except ValueError:
                    print(f"Nieznany format źródła kamery: {cam_idx}, używam domyślnej kamery (0)")
                    return 0
        elif isinstance(cam_idx, int):
            print(f"Używam lokalnej kamery o indeksie: {cam_idx}")
            return cam_idx
        else:
            print(f"Nieznany typ źródła kamery: {type(cam_idx)}, używam domyślnej kamery (0)")
            return 0
    
    def get_camera_source_info(self):
        """Zwróć informację o źródle kamery"""
        if isinstance(self.cam_idx, str):
            return f"HTTP/Stream: {self.cam_idx}"
        else:
            return f"Lokalna kamera: {self.cam_idx}"
    
    def toggle_detection_mode(self):
        """Przełącz między object detection a pose detection"""
        if self.detection_mode == "object":
            self.detection_mode = "pose"
            self.model = self.pose_model
        else:
            self.detection_mode = "object"
            self.model = self.object_model
        return self.detection_mode
    
    def set_mask(self, enabled):
        """Włącz/wyłącz obrys i zakolorowanie obiektów"""
        self.mask_enabled = enabled
    

    
    def apply_mask(self, frame, results):
        """Nakłada obrys i zakolorowanie na wykryte obiekty używając segmentacji"""
        if not self.mask_enabled:
            return frame
        
        # Użyj modelu segmentacji do wykrycia obiektów z maskami
        predictions = self.segmentation_model.predict(frame, conf=self.conf, classes=self.selected_classes, device=self.device)
        prediction = predictions[0]
        
        # Jeśli nie ma masek segmentacji, wróć do oryginalnego sposobu
        if prediction.masks is None:
            return self.apply_bbox_mask(frame, results)
        
        # Stwórz kopię klatki do pracy
        masked_frame = frame.copy()
        
        # Różne kolory dla różnych klas obiektów
        color_map = {
            'person': (0, 255, 0),      # zielony
            'car': (255, 0, 0),         # niebieski
            'bicycle': (0, 255, 255),   # żółty
            'motorcycle': (255, 0, 255), # magenta
            'bus': (255, 165, 0),       # pomarańczowy
            'truck': (128, 0, 128),     # fioletowy
        }
        
        # Przetwórz każdą maskę
        if prediction.boxes is not None:
            for i, mask_data in enumerate(prediction.masks.data):
                if i < len(prediction.boxes.data):
                    # Pobierz informacje o klasie
                    box_data = prediction.boxes.data[i].tolist()
                    cls = int(box_data[5])
                    class_name = self.segmentation_model.names[cls]
                    
                    # Wybierz kolor na podstawie klasy
                    color = color_map.get(class_name, (0, 255, 0))
                    
                    # Konwertuj maskę do odpowiedniego rozmiaru
                    mask = mask_data.cpu().numpy()
                    mask = cv2.resize(mask, (frame.shape[1], frame.shape[0]))
                    mask = (mask > 0.5).astype(np.uint8) * 255
                    
                    # Stwórz kolorową warstwę
                    colored_layer = np.zeros_like(frame)
                    colored_layer[:] = color
                    
                    # Zastosuj półprzezroczystość tylko na obszar maski
                    alpha = 0.4  # 40% przezroczystości
                    for c in range(3):  # dla każdego kanału kolorów (BGR)
                        masked_frame[:, :, c] = np.where(
                            mask == 255,
                            (1 - alpha) * masked_frame[:, :, c] + alpha * colored_layer[:, :, c],
                            masked_frame[:, :, c]
                        )
                    
                    # Dodaj obrys wokół obiektu
                    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    cv2.drawContours(masked_frame, contours, -1, color, 3)
        
        return masked_frame
    
    def apply_bbox_mask(self, frame, results):
        """Fallback: nakłada kolorowanie na bbox gdy segmentacja nie jest dostępna"""
        masked_frame = frame.copy()
        
        color_map = {
            'person': (0, 255, 0),      # zielony
            'car': (255, 0, 0),         # niebieski
            'bicycle': (0, 255, 255),   # żółty
            'motorcycle': (255, 0, 255), # magenta
            'bus': (255, 165, 0),       # pomarańczowy
            'truck': (128, 0, 128),     # fioletowy
        }
        
        for result in results:
            first_corner = result["first_corner"]
            second_corner = result["second_corner"]
            class_name = result["class_name"]
            
            color = color_map.get(class_name, (0, 255, 0))
            
            # Stwórz maskę dla bbox
            mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            cv2.rectangle(mask, first_corner, second_corner, 255, -1)
            
            # Stwórz kolorową warstwę
            colored_layer = np.zeros_like(frame)
            colored_layer[:] = color
            
            # Zastosuj półprzezroczystość
            alpha = 0.3
            for c in range(3):
                masked_frame[:, :, c] = np.where(
                    mask == 255,
                    (1 - alpha) * masked_frame[:, :, c] + alpha * colored_layer[:, :, c],
                    masked_frame[:, :, c]
                )
            
            cv2.rectangle(masked_frame, first_corner, second_corner, color, 4)
        
        return masked_frame
    
    def apply_zoom(self, frame):
        """Zastosuj zoom do klatki"""
        if self.zoom_level <= 0.0:
            return frame
            
        height, width = frame.shape[:2]
        
        # Nowa logika: 0% = brak zoom, 100% = maksymalny zoom
        # Im wyższy zoom_level, tym większe przybliżenie
        if self.zoom_level == 0.0:
            return frame
            
        # Oblicz rozmiar przycięcia - im wyższy zoom, tym mniejszy crop
        zoom_factor = 1.0 - (self.zoom_level * 0.8)  # maksymalnie 80% crop przy 100% zoom
        crop_height = int(height * zoom_factor)
        crop_width = int(width * zoom_factor)
        
        # Oblicz środkowy punkt do przycięcia
        start_x = (width - crop_width) // 2
        start_y = (height - crop_height) // 2
        
        # Przytnij obraz ze środka
        cropped = frame[start_y:start_y + crop_height, start_x:start_x + crop_width]
        
        # Przeskaluj z powrotem do oryginalnego rozmiaru
        zoomed = cv2.resize(cropped, (width, height))
        
        return zoomed
    
    def apply_grayscale(self, frame):
        """Konwertuj do grayscale jeśli włączone, zachowaj 3 kanały dla YOLO"""
        if self.grayscale_mode:
            # Konwertuj do grayscale
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            # Przekonwertuj z powrotem do 3 kanałów dla YOLO
            frame = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        return frame
    
    def get_rotated_dimensions(self, width, height):
        """Oblicz nowe wymiary po rotacji"""
        if self.angle in [cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_90_COUNTERCLOCKWISE]:
            # Dla rotacji 90° i 270° zamień szerokość z wysokością
            return height, width
        else:
            # Dla rotacji 0° i 180° zachowaj oryginalne wymiary
            return width, height
    
    def release_camera(self):
        """Zwolnij zasoby kamery"""
        if self.cam and self.cam.isOpened():
            self.cam.release()
            cv2.destroyAllWindows()
    
    def initialize_camera(self, cam_idx):
        """Zainicjalizuj kamerę"""
        if self.cam and self.cam.isOpened():
            self.cam.release()
        
        self.cam = cv2.VideoCapture(cam_idx)
        
        # Sprawdź czy kamera została otwarta prawidłowo
        if not self.cam.isOpened():
            print(f"Nie można otworzyć kamery: {cam_idx}")
            return False
            
        return True
        
    def DetectObjects(self,frame,conf=None,selected_classes=None):
        """_summary_

        Args:
            frame (_type_): klatka z kamery
            conf (float,None optional): jesli nie jest podane to bierze z konstruktora. Defaults to None.
            selected_classes (int,float,list[int], optional): jesli nie jest podane to bierze z konstruktora. Defaults to None.
            image_size (int, optional): jesli nie jest podane to bierze z konstruktora. Defaults to None.

        Returns:
            list[dict]: zwraca liste slownikow zawierjacych informacje o wykrytych obiektach
            class_name (str): nazwa klasy
            confidence (float): pewnosc z jaka model wykryl obiekt
            first_corner (tuple): pierwszy róg prostokata
            second_corner (tuple): drugi róg prostokata
        """
        results = []
        
        if conf is None:
            conf = self.conf
            
        if selected_classes is None:
            selected_classes = self.selected_classes
        
        predictions = self.model.predict(frame, conf=conf, classes=selected_classes, device=self.device)
        prediction = predictions[0]
        
        if self.detection_mode == "pose":
            return self.process_pose_results(prediction)
        else:
            return self.process_object_results(prediction)
    
    def process_object_results(self, prediction):
        """Przetwórz wyniki object detection"""
        results = []
        if prediction.boxes is None:
            return results
        for box in prediction.boxes.data.tolist():
            x1, y1, x2, y2, conf, cls = box
            first_corner = (int(x1), int(y1))
            second_corner = (int(x2), int(y2))
            class_name = self.model.names[int(cls)]
            confidence = round(conf,2)
            results.append(
                {
                    "class_name": class_name,
                    "confidence": confidence,
                    "first_corner": first_corner,
                    "second_corner": second_corner,
                    "type": "object"
                }
            )
        return results
    
    def process_pose_results(self, prediction):
        """Przetwórz wyniki pose detection"""
        results = []
        if prediction.keypoints is None:
            return results
        
        for i, keypoints in enumerate(prediction.keypoints.data):
            if prediction.boxes is not None and len(prediction.boxes.data) > i:
                box_data = prediction.boxes.data[i].tolist()
                x1, y1, x2, y2, conf, cls = box_data
                first_corner = (int(x1), int(y1))
                second_corner = (int(x2), int(y2))
                confidence = round(conf, 2)
                
                # Keypoints format: [x, y, visibility] for each point
                pose_points = []
                for j, point in enumerate(keypoints):
                    if len(point) >= 3:
                        x, y, visibility = point[:3]
                        if visibility > 0.5:  # tylko widoczne punkty
                            pose_points.append((int(x), int(y)))
                        else:
                            pose_points.append(None)  # placeholder dla niewidocznych punktów
                    else:
                        pose_points.append(None)
                
                results.append({
                    "class_name": "person",
                    "confidence": confidence,
                    "first_corner": first_corner,
                    "second_corner": second_corner,
                    "keypoints": pose_points,
                    "type": "pose"
                })
        return results
    
    def DrawBoxes(self,frame,results):
        """_summary_

        Args:
            frame (_type_): klatka z kamery
            results (list[dict]): lista slownikow zawierjacych informacje o wykrytych obiektach

        Returns:
            _type_: klatka z narysowanymi prostokatami
        """
        for result in results:
            first_corner = result["first_corner"]
            second_corner = result["second_corner"]
            class_name = result["class_name"]
            confidence = result["confidence"]
            result_type = result.get("type", "object")
            
            # Przygotuj tekst do wyświetlenia
            label = f"{class_name} {confidence}"
            
            if result_type == "pose":
                color = (255, 0, 0)  # niebieski dla pose
                # Nie rysuj bbox dla pose detection
                cv2.putText(frame, label, (first_corner[0], first_corner[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            else:
                color = (0, 255, 0)  # zielony dla obiektów
                cv2.rectangle(frame, first_corner, second_corner, color, 2)
                cv2.putText(frame, label, (first_corner[0], first_corner[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            
            # Rysuj keypoints i szkielet dla pose detection
            if result_type == "pose" and "keypoints" in result:
                keypoints = result["keypoints"]
                
                # Rysuj punkty
                for point in keypoints:
                    if point is not None:
                        cv2.circle(frame, point, 5, (0, 0, 255), -1)  # czerwone punkty
                
                # Rysuj szkielet
                for connection in self.pose_connections:
                    point1_idx, point2_idx = connection
                    if (point1_idx < len(keypoints) and point2_idx < len(keypoints) and 
                        keypoints[point1_idx] is not None and keypoints[point2_idx] is not None):
                        point1 = keypoints[point1_idx]
                        point2 = keypoints[point2_idx]
                        cv2.line(frame, point1, point2, (0, 255, 255), 2)  # żółte linie
                    
        return frame


    
    def run(self):
        """_summary_
        uruchamia kamere i wykrywa obiekty
        "q" aby zakonczyc
        """
        while True:
            start = time.time()
            if not self.cam or not self.cam.isOpened():
                print("Camera not available, trying to reinitialize...")
                if not self.initialize_camera(self.cam_idx):
                    print("Failed to reinitialize camera")
                    break
                    
            # Dodatkowe sprawdzenie przed użyciem kamery
            if not self.cam:
                print("Camera object is None")
                break
                    
            ret, frame = self.cam.read()
            if not ret:
                print("Failed to grab frame")
                # Spróbuj zrestartować kamerę
                if not self.initialize_camera(self.cam_idx):
                    break
                continue
            if self.angle is not None: frame = cv2.rotate(frame,self.angle)
            frame = self.apply_zoom(frame)
            frame = self.apply_grayscale(frame)
            results = self.DetectObjects(frame)
            frame = self.apply_mask(frame, results)  # Dodaj maskę (obrys i zakolorowanie)
            frame = self.DrawBoxes(frame, results)
            stop = time.time()-start
            fps = int(1/stop)
            cv2.putText(frame, f"FPS: {fps}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            cv2.putText(frame, f"Mode: {self.detection_mode}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
            cv2.putText(frame, f"Zoom: {int(self.zoom_level * 100)}%", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
            cv2.putText(frame, f"Mask: {'ON' if self.mask_enabled else 'OFF'}", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
            cv2.putText(frame, f"Device: {self.device.upper()}", (10, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            
            # Zastosuj zmianę rozmiaru zgodnie z rotacją
            if self.image_size is not None:
                width, height = self.image_size
                rotated_width, rotated_height = self.get_rotated_dimensions(width, height)
                frame = cv2.resize(frame, (rotated_width, rotated_height))
            
            cv2.imshow("Camera", frame)
            
            if cv2.waitKey(1) == ord('q'):
                self.release_camera()
                break
    
    def run_with_gui(self, gui_instance=None):
        """
        Uruchamia kamerę z możliwością kontroli przez GUI
        """
        while gui_instance and gui_instance.running:
            start = time.time()
            if not self.cam or not self.cam.isOpened():
                print("Camera not available, trying to reinitialize...")
                if not self.initialize_camera(self.cam_idx):
                    print("Failed to reinitialize camera")
                    break
                    
            # Dodatkowe sprawdzenie przed użyciem kamery
            if not self.cam:
                print("Camera object is None")
                break
                    
            ret, frame = self.cam.read()
            if not ret:
                print("Failed to grab frame")
                # Spróbuj zrestartować kamerę
                if not self.initialize_camera(self.cam_idx):
                    break
                continue
            if self.angle is not None: 
                frame = cv2.rotate(frame, self.angle)
            frame = self.apply_zoom(frame)
            frame = self.apply_grayscale(frame)
            results = self.DetectObjects(frame)
            frame = self.apply_mask(frame, results)  # Dodaj maskę (obrys i zakolorowanie)
            frame = self.DrawBoxes(frame, results)
            stop = time.time()-start
            fps = int(1/stop)
            cv2.putText(frame, f"FPS: {fps}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            cv2.putText(frame, f"Mode: {self.detection_mode}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
            cv2.putText(frame, f"Zoom: {int(self.zoom_level * 100)}%", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
            cv2.putText(frame, f"Mask: {'ON' if self.mask_enabled else 'OFF'}", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
            cv2.putText(frame, f"Device: {self.device.upper()}", (10, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
            
            # Zastosuj zmianę rozmiaru zgodnie z rotacją
            if self.image_size is not None:
                width, height = self.image_size
                rotated_width, rotated_height = self.get_rotated_dimensions(width, height)
                frame = cv2.resize(frame, (rotated_width, rotated_height))
            
            cv2.imshow("Camera", frame)
            
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
        
        self.release_camera()
