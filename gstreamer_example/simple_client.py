#!/usr/bin/env python3
import cv2
import gi
import numpy as np
import time

gi.require_version('Gst', '1.0')
from gi.repository import Gst, GLib #type:ignore

def main():
    Gst.init(None)
    
    # Pipeline: odbiór H264 przez UDP -> dekodowanie -> wyświetlanie
    pipeline_str = (
        'udpsrc address=192.168.1.100 port=5000 ! '  # Zmień 192.168.1.100 na IP serwera
        'application/x-rtp, payload=96 ! '
        'rtph264depay ! '
        'avdec_h264 ! '
        'videoconvert ! '
        'video/x-raw,format=BGR ! '
        'appsink name=sink emit-signals=true'
    )
    
    print(f"Pipeline: {pipeline_str}")
    
    try:
        pipeline = Gst.parse_launch(pipeline_str)
        
        # Pobierz appsink
        appsink = pipeline.get_by_name('sink')
        appsink.set_property('sync', False)
        appsink.set_property('drop', True)
        appsink.set_property('max-buffers', 5)
        
        # Dodaj obsługę komunikatów
        bus = pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message", on_message)
        
        print("Uruchamianie pipeline...")
        ret = pipeline.set_state(Gst.State.PLAYING)
        
        if ret == Gst.StateChangeReturn.FAILURE:
            print("Błąd: Nie można uruchomić pipeline!")
            return
            
        print("Pipeline uruchomiony. Odbieranie strumienia...")
        print("Naciśnij 'q' w oknie lub Ctrl+C aby zatrzymać")
        
        frame_count = 0
        
        # Główna pętla odbioru ramek
        while True:
            sample = appsink.emit('pull-sample')
            if sample:
                frame_count += 1
                
                # Pobierz buffer i informacje o ramce
                buf = sample.get_buffer()
                caps = sample.get_caps()
                
                # Wyodrębnij dane
                success, map_info = buf.map(Gst.MapFlags.READ)
                if success:
                    # Pobierz wymiary
                    structure = caps.get_structure(0)
                    width = structure.get_value('width')
                    height = structure.get_value('height')
                    
                    # Konwertuj na numpy array
                    data = np.frombuffer(map_info.data, dtype=np.uint8)
                    
                    # Sprawdź czy rozmiar się zgadza
                    expected_size = height * width * 3
                    if len(data) >= expected_size:
                        # Reshape do obrazu
                        frame = data[:expected_size].reshape((height, width, 3))
                        
                        # Wyświetl ramkę
                        cv2.imshow('Received Stream', frame)
                        
                        # Sprawdź czy naciśnięto 'q'
                        if cv2.waitKey(1) & 0xFF == ord('q'):
                            break
                            
                        if frame_count % 30 == 0:  # Co sekundę przy 30fps
                            print(f"Odebrane ramki: {frame_count}, rozmiar: {width}x{height}")
                    else:
                        print(f"Nieprawidłowy rozmiar danych: {len(data)} != {expected_size}")
                    
                    buf.unmap(map_info)
                else:
                    print("Nie można zmapować bufora")
            else:
                # Brak ramki, krótka pauza
                time.sleep(0)
                
    except KeyboardInterrupt:
        print("\nZatrzymywanie...")
    except Exception as e:
        print(f"Błąd: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Cleanup
        cv2.destroy_all_windows()
        if 'pipeline' in locals():
            pipeline.set_state(Gst.State.NULL) #type:ignore
            print("Pipeline zatrzymany")

def on_message(bus, message):
    t = message.type
    if t == Gst.MessageType.EOS:
        print("Koniec strumienia")
    elif t == Gst.MessageType.ERROR:
        err, debug = message.parse_error()
        print(f"Błąd: {err}")
        print(f"Debug: {debug}")
    elif t == Gst.MessageType.WARNING:
        warn, debug = message.parse_warning()
        print(f"Ostrzeżenie: {warn}")
    elif t == Gst.MessageType.STATE_CHANGED:
        if hasattr(message.src, 'get_name') and message.src.get_name() == 'pipeline0':
            old, new, pending = message.parse_state_changed()
            print(f"Pipeline: {old} -> {new}")
    return True

if __name__ == "__main__":
    main()