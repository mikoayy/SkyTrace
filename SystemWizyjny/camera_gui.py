import tkinter as tk
from tkinter import ttk, messagebox
import cv2
from model import Camera
import threading
from PIL import Image, ImageTk

class CameraGUI:
    def __init__(self, cam_source="http://192.168.0.101:5000"):
        self.root = tk.Tk()
        self.root.title("Camera Detection Control")
        self.root.geometry("450x520")
        
        # Inicjalizacja kamery
        self.camera = Camera(cam_idx=cam_source)
        self.running = False
        
        # Tworzenie interfejsu
        self.create_widgets()
        
        # Thread dla kamery
        self.camera_thread = None
        
    def create_widgets(self):
        # Etykieta z informacją o źródle kamery
        source_info = self.camera.get_camera_source_info()
        self.source_label = tk.Label(self.root, text=source_info, font=('Arial', 9), fg='blue')
        self.source_label.pack(pady=2)
        
        # Etykieta statusu
        self.status_label = tk.Label(self.root, text=f"Tryb: {self.camera.detection_mode}", font=('Arial', 12))
        self.status_label.pack(pady=5)
        
        # Frame dla opcji rozdzielczości
        res_frame = tk.Frame(self.root)
        res_frame.pack(pady=5)
        
        tk.Label(res_frame, text="Rozdzielczość:", font=('Arial', 9)).pack(side=tk.LEFT)
        self.resolution_var = tk.StringVar(value="720p")
        self.resolution_combo = ttk.Combobox(res_frame, textvariable=self.resolution_var, 
                                           values=["480p", "720p", "1080p"], width=8, state="readonly")
        self.resolution_combo.pack(side=tk.LEFT, padx=5)
        self.resolution_combo.bind('<<ComboboxSelected>>', self.change_resolution)
        
        # Frame dla rotacji
        rotation_frame = tk.Frame(self.root)
        rotation_frame.pack(pady=5)
        
        tk.Label(rotation_frame, text="Rotacja:", font=('Arial', 10)).pack(side=tk.LEFT)
        self.rotation_angles = [0, 90, 180, 270]
        self.current_rotation_index = 0
        self.rotation_label = tk.Label(rotation_frame, text="0°", font=('Arial', 10), width=5)
        self.rotation_label.pack(side=tk.LEFT, padx=5)
        
        tk.Button(rotation_frame, text="-", command=self.decrease_rotation, width=3, font=('Arial', 10)).pack(side=tk.LEFT, padx=3)
        tk.Button(rotation_frame, text="+", command=self.increase_rotation, width=3, font=('Arial', 10)).pack(side=tk.LEFT, padx=3)
        
        # Frame dla zoom
        zoom_frame = tk.Frame(self.root)
        zoom_frame.pack(pady=5)
        
        tk.Label(zoom_frame, text="Zoom:", font=('Arial', 10)).pack(side=tk.LEFT)
        self.zoom_levels = [0, 20, 40, 60, 80, 100]
        self.current_zoom_index = 0
        self.zoom_label = tk.Label(zoom_frame, text="0%", font=('Arial', 10), width=5)
        self.zoom_label.pack(side=tk.LEFT, padx=5)
        
        tk.Button(zoom_frame, text="-", command=self.decrease_zoom, width=3, font=('Arial', 10)).pack(side=tk.LEFT, padx=3)
        tk.Button(zoom_frame, text="+", command=self.increase_zoom, width=3, font=('Arial', 10)).pack(side=tk.LEFT, padx=3)
        
        # Przycisk przełączania trybu
        self.toggle_button = tk.Button(
            self.root, 
            text="Przełącz na Pose Detection", 
            command=self.toggle_mode,
            font=('Arial', 11),
            bg='lightblue',
            width=30,
            height=2
        )
        self.toggle_button.pack(pady=10)
        
        # Przycisk RGB/Grayscale
        self.grayscale_button = tk.Button(
            self.root,
            text="Przełącz na Grayscale",
            command=self.toggle_grayscale,
            font=('Arial', 11),
            bg='lightgray',
            width=30,
            height=2
        )
        self.grayscale_button.pack(pady=5)
        
        # Przycisk start/stop
        self.start_button = tk.Button(
            self.root,
            text="Start Camera",
            command=self.toggle_camera,
            font=('Arial', 11),
            bg='lightgreen',
            width=30,
            height=2
        )
        self.start_button.pack(pady=10)
        
        # Przycisk obrysów i zakolorowania
        self.mask_enabled = False
        self.mask_button = tk.Button(
            self.root,
            text="Włącz obrys i zakolorowanie",
            command=self.toggle_mask,
            font=('Arial', 11),
            bg='purple',
            fg='white',
            width=30,
            height=2
        )
        self.mask_button.pack(pady=5)
        
        # Instrukcja
        instructions = tk.Label(
            self.root, 
            text="Naciśnij 'q' w oknie kamery aby zatrzymać",
            font=('Arial', 8),
            fg='gray'
        )
        instructions.pack(pady=5)
        
        # Obsługa zamknięcia okna
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
    
    def toggle_mode(self):
        """Przełącz tryb detekcji"""
        new_mode = self.camera.toggle_detection_mode()
        self.status_label.config(text=f"Tryb: {new_mode}")
        
        if new_mode == "pose":
            self.toggle_button.config(text="Przełącz na Object Detection")
        else:
            self.toggle_button.config(text="Przełącz na Pose Detection")
    
    def change_resolution(self, event=None):
        """Zmień rozdzielczość wyjściową"""
        resolution = self.resolution_var.get()
        resolution_map = {
            "480p": (640, 480),
            "720p": (1280, 720),
            "1080p": (1920, 1080)
        }
        if resolution in resolution_map:
            self.camera.image_size = resolution_map[resolution]
    
    def change_rotation(self):
        """Zmień rotację obrazu"""
        rotation_angle = self.rotation_angles[self.current_rotation_index]
        rotation_map = {
            0: None,
            90: cv2.ROTATE_90_CLOCKWISE,
            180: cv2.ROTATE_180, 
            270: cv2.ROTATE_90_COUNTERCLOCKWISE
        }
        self.camera.angle = rotation_map.get(rotation_angle)

    def toggle_mask(self):
        """Włącz/wyłącz obrys i zakolorowanie obiektów"""
        self.mask_enabled = not self.mask_enabled
        if self.mask_enabled:
            self.mask_button.config(text="Wyłącz obrys i zakolorowanie", bg='indigo')
        else:
            self.mask_button.config(text="Włącz obrys i zakolorowanie", bg='purple')
        # Dodaj logikę do obsługi maski w obiekcie self.camera
        if hasattr(self.camera, 'set_mask'):
            self.camera.set_mask(self.mask_enabled)
    
    def decrease_rotation(self):
        """Zmniejsz rotację (w lewo)"""
        self.current_rotation_index = (self.current_rotation_index - 1) % len(self.rotation_angles)
        angle = self.rotation_angles[self.current_rotation_index]
        self.rotation_label.config(text=f"{angle}°")
        self.change_rotation()
    
    def increase_rotation(self):
        """Zwiększ rotację (w prawo)"""
        self.current_rotation_index = (self.current_rotation_index + 1) % len(self.rotation_angles)
        angle = self.rotation_angles[self.current_rotation_index]
        self.rotation_label.config(text=f"{angle}°")
        self.change_rotation()
    
    def change_zoom(self):
        """Zmień poziom zoom"""
        zoom_value = self.zoom_levels[self.current_zoom_index] / 100.0
        self.camera.zoom_level = zoom_value
    
    def decrease_zoom(self):
        """Zmniejsz zoom"""
        if self.current_zoom_index > 0:
            self.current_zoom_index -= 1
            zoom = self.zoom_levels[self.current_zoom_index]
            self.zoom_label.config(text=f"{zoom}%")
            self.change_zoom()
    
    def increase_zoom(self):
        """Zwiększ zoom"""
        if self.current_zoom_index < len(self.zoom_levels) - 1:
            self.current_zoom_index += 1
            zoom = self.zoom_levels[self.current_zoom_index]
            self.zoom_label.config(text=f"{zoom}%")
            self.change_zoom()
    
    def toggle_grayscale(self):
        """Przełącz między RGB a Grayscale"""
        self.camera.grayscale_mode = not self.camera.grayscale_mode
        if self.camera.grayscale_mode:
            self.grayscale_button.config(text="Przełącz na RGB", bg='dimgray')
        else:
            self.grayscale_button.config(text="Przełącz na Grayscale", bg='lightgray')
    
    def toggle_camera(self):
        """Start/Stop kamery"""
        if not self.running:
            # Przed startem upewnij się, że kamera jest prawidłowo zainicjalizowana
            try:
                if not self.camera.initialize_camera(self.camera.cam_idx):
                    messagebox.showerror("Błąd", "Nie można zainicjalizować kamery")
                    return
            except Exception as e:
                messagebox.showerror("Błąd", f"Błąd inicjalizacji kamery: {e}")
                return
                
            self.running = True
            self.start_button.config(text="Stop Camera", bg='lightcoral')
            self.camera_thread = threading.Thread(target=self.run_camera, daemon=True)
            self.camera_thread.start()
        else:
            self.running = False
            # Daj czas na zakończenie wątku
            if self.camera_thread and self.camera_thread.is_alive():
                self.camera_thread.join(timeout=2)
            self.start_button.config(text="Start Camera", bg='lightgreen')
    
    def run_camera(self):
        """Uruchom kamerę w osobnym wątku"""
        try:
            self.camera.run_with_gui(gui_instance=self)
        except Exception as e:
            print(f"Błąd kamery: {e}")
        finally:
            self.running = False
            self.root.after(0, lambda: self.start_button.config(text="Start Camera", bg='lightgreen'))
    
    def on_closing(self):
        """Obsługa zamknięcia aplikacji"""
        self.running = False
        if self.camera_thread and self.camera_thread.is_alive():
            # Poczekaj na zakończenie wątku kamery
            self.camera_thread.join(timeout=2)
        
        # Zwolnij zasoby kamery
        try:
            self.camera.release_camera()
        except:
            pass
            
        self.root.destroy()
    
    def run(self):
        """Uruchom aplikację"""
        self.root.mainloop()

if __name__ == "__main__":
    app = CameraGUI()
    app.run()