#!/usr/bin/env python3
import cv2
import gi
import numpy as np
import time

gi.require_version('Gst', '1.0')
from gi.repository import Gst #type:ignore

class SimpleServer:
    def __init__(self, host="127.0.0.1", port=5000, width=640, height=480, framerate=30, camera_id=0):
        self.host = host
        self.port = port
        self.width = width
        self.height = height
        self.framerate = framerate
        self.camera_id = camera_id
        
        # Inicjalizuj kamerę
        self.cap = cv2.VideoCapture(camera_id)
        if not self.cap.isOpened():
            raise RuntimeError(f"Nie można otworzyć kamery {camera_id}")
        
        # Ustaw parametry kamery
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, framerate)
        
        # Sprawdź rzeczywiste parametry
        actual_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
        
        print(f"Kamera {camera_id} otwarta:")
        print(f"  Rozdzielczość: {actual_width}x{actual_height} (żądana: {width}x{height})")
        print(f"  FPS: {actual_fps} (żądana: {framerate})")
        
        # Użyj rzeczywistych parametrów dla pipeline
        self.width = actual_width
        self.height = actual_height
        self.frame_count = 0
        
        Gst.init(None)
        
        # Prosty pipeline: appsrc -> x264enc -> RTP -> UDP
        pipeline_str = (
            f'appsrc name=source is-live=true block=false format=GST_FORMAT_TIME '
            f'caps=video/x-raw,format=BGR,width={self.width},height={self.height},framerate={self.framerate}/1 ! '
            f'videoconvert ! '
            f'x264enc tune=zerolatency bitrate=1000 speed-preset=ultrafast ! '
            f'rtph264pay config-interval=1 pt=96 ! '
            f'udpsink host={self.host} port={self.port} sync=false'
        )
        
        print(f"Pipeline: {pipeline_str}")
        self.pipeline = Gst.parse_launch(pipeline_str)
        self.appsrc = self.pipeline.get_by_name('source')
        
        # Skonfiguruj appsrc
        self.appsrc = self.pipeline.get_by_name("source")
        self.appsrc.set_property("is-live", True)
        self.appsrc.set_property("block", False)
        self.appsrc.set_property("format", Gst.Format.TIME)
        
        # Bus do monitorowania błędów
        bus = self.pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message", self.on_message)
        
        # Uruchom pipeline - przejdzie do PLAYING gdy zaczniemy wysyłać dane
        ret = self.pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            raise Exception("Nie można uruchomić pipeline")
        
        self.frame_count = 0
        print(f"Pipeline: {pipeline_str}")
        print("Pipeline stworzony - gotowy na dane")
    
    def on_message(self, bus, message):
        t = message.type
        if t == Gst.MessageType.EOS:
            print("Koniec strumienia")
        elif t == Gst.MessageType.ERROR:
            err, debug = message.parse_error()
            print(f"Błąd GStreamer: {err}")
            print(f"Debug: {debug}")
        elif t == Gst.MessageType.WARNING:
            warn, debug = message.parse_warning()
            print(f"Ostrzeżenie: {warn}")
        return True
        
    def capture_camera_frame(self):
        """Przechwyć klatkę z kamery"""
        ret, frame = self.cap.read()
        if not ret:
            print("BŁĄD: Nie można odczytać klatki z kamery")
            return None
        
        # Upewnij się, że frame ma właściwy rozmiar
        if frame.shape[:2] != (self.height, self.width):
            frame = cv2.resize(frame, (self.width, self.height))
        
        # Dodaj informacje na klatkę
        cv2.putText(frame, f"Kamera: {self.camera_id}", (10, 30), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, f"Klatka: {self.frame_count}", (10, 60), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, f"{self.width}x{self.height}", (10, 90), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        
        return frame
    
    def push_frame(self, frame):
        """Wyśle klatkę do pipeline GStreamer"""
        try:
            # Upewnij się, że frame ma właściwy format
            if frame.dtype != np.uint8:
                frame = frame.astype(np.uint8)
            
            if frame.shape != (self.height, self.width, 3):
                print(f"BŁĄD: Nieprawidłowy rozmiar: {frame.shape}")
                return False
            
            # Konwertuj do bytes
            data = frame.tobytes()
            
            # Stwórz buffer GStreamer
            buf = Gst.Buffer.new_allocate(None, len(data), None)
            buf.fill(0, data)
            
            # Ustaw timestampy
            duration = int(1.0 / self.framerate * Gst.SECOND)
            buf.duration = duration
            buf.pts = self.frame_count * duration
            buf.dts = self.frame_count * duration
            
            # Wyślij do pipeline
            ret = self.appsrc.emit('push-buffer', buf)
            
            if ret != Gst.FlowReturn.OK:
                print(f"BŁĄD push-buffer: {ret}")
                return False
                
            self.frame_count += 1
            return True
            return True
            
        except Exception as e:
            print(f"Błąd w push_frame: {e}")
            return False
    
    def close(self):
        """Zamknij pipeline i kamerę"""
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
            print("Kamera zamknięta")
        if hasattr(self, 'pipeline'):
            self.pipeline.set_state(Gst.State.NULL)
            print("Pipeline zamknięty")

def main():
    server = None
    try:
        # Sprawdź dostępne kamery
        print("Sprawdzanie dostępnych kamer...")
        for i in range(5):  # Sprawdź kamery 0-4
            cap = cv2.VideoCapture(i)
            if cap.isOpened():
                print(f"Kamera {i}: DOSTĘPNA")
                cap.release()
            else:
                print(f"Kamera {i}: niedostępna")
        
        # Użyj pierwszej dostępnej kamery (zwykle 0)
        camera_id = 0
        print(f"\nUżywam kamery {camera_id}")
        
        # Stwórz serwer z kamerą
        server = SimpleServer(host="192.168.1.155", port=5000, width=640, height=480, camera_id=camera_id)
        
        print("Pipeline stworzony - rozpoczynanie streamowania z kamery...")
        print("appsrc potrzebuje danych żeby przejść do PLAYING")
        print("Naciśnij Ctrl+C aby zatrzymać")
        
        frame_count = 0
        
        while True:
            # Przechwyć klatkę z kamery
            frame = server.capture_camera_frame()
            if frame is None:
                print("Nie można pobrać klatki z kamery - kończymy")
                break
            
            # Wyślij klatkę
            if server.push_frame(frame):
                frame_count += 1
                
                # Status co 30 klatek (co sekundę)
                if frame_count % 30 == 0:
                    current_state = server.pipeline.get_state(0)[1]
                    print(f"Wysłane klatki: {frame_count}, stan pipeline: {current_state}")
            else:
                print("Błąd wysyłania klatki")
                break
            
            # Pauza dla FPS (kamera już ogranicza FPS, ale dodajemy małe opóźnienie)
            # time.sleep(1.0 / 35)  # Nieco szybciej niż rzeczywiste FPS kamery
            
    except KeyboardInterrupt:
        print("\nZatrzymywanie...")
    except Exception as e:
        print(f"Błąd: {e}")
        import traceback
        traceback.print_exc()
    finally:
        try:
            if server is not None:
                server.close()
                print("Serwer zatrzymany")
        except:
            pass

if __name__ == "__main__":
    main()