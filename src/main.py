import argparse
import os
import threading
import time

# Paksa backend XCB untuk plugin Qt bawaan OpenCV sebelum cv2 diimpor di mana
# pun, sehingga tidak terjadi native segfault (python3.12 crash) pada
# Ubuntu 24.04 Wayland ketika DISPLAY ada tetapi QT_QPA_PLATFORM belum di-set.
if os.environ.get("DISPLAY") and not os.environ.get("QT_QPA_PLATFORM"):
    os.environ["QT_QPA_PLATFORM"] = "xcb"

import numpy as np
from config import ConfigManager
from master_controller import MasterController
from yolo_worker import YoLoWorker
from command_processing import CommandProcessor
from web_bridge import WebBridge

PREVIEW_WINDOW_NAME = "SIGAP-LALIN YOLO Preview"

# Batas waktu menunggu SerialHandler siap (port terbuka + reader siap) sebelum
# hardware dimulai dan perintah kamera dikirim.
SERIAL_CONNECT_TIMEOUT_SEC = 10.0


def main():
    parser = argparse.ArgumentParser(description="SIGAP-LALIN Traffic Light Node")
    parser.add_argument(
        "--preview",
        action="store_true",
        default=False,
        help="Show OpenCV window with captured frames and YOLO bounding boxes",
    )
    args = parser.parse_args()

    preview = args.preview
    if preview and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        print("[WARN] --preview requested without an active display; disabling preview window.")
        preview = False

    print("Sistem Traffic Light Memulai Booting...")

    config_mgr = ConfigManager()

    while not config_mgr.is_valid:
        print("[CONFIG] Konfigurasi tidak valid, menunggu perbaikan (edit file)...")
        for err in config_mgr.errors:
            print(f"  - {err}")
        time.sleep(2)
        config_mgr.reload_if_changed()

    config_mgr.print_all_config()

    yolo = YoLoWorker(config_mgr, preview=preview)
    controller = MasterController(config_mgr, yolo_worker=yolo)

    # Initialize CommandProcessor and inject into controller
    command_processor = CommandProcessor(controller)
    controller.command_processor = command_processor

    # Web Bridge (daemon) - bind 127.0.0.1:8000 for local dashboard access
    web_host = "127.0.0.1"
    web_port = 8000
    web_bridge = WebBridge(config_mgr, controller=controller, command_processor=command_processor, host=web_host, port=web_port)
    try:
        web_bridge.start()
    except Exception as e:
        print(f"[WEB][WARN] Gagal memulai web bridge: {e}. MasterController tetap berjalan.")

    # --- Gate hardware startup: buka port serial dan tunggu sampai siap ---
    # --- SEBELUM memulai YoLoWorker atau mengirim CMD_INIT / CMD_CAM_HOME. ---
    # SerialHandler mematikan DTR/RTS sebelum ser.open() sehingga ESP32 tidak
    # reboot (dan tidak terpaksa homing ulang) saat port dibuka.
    controller._open_serial()
    deadline = time.time() + SERIAL_CONNECT_TIMEOUT_SEC
    while not controller.serial_connected:
        if time.time() > deadline:
            print(
                "[MASTER][INIT][ERR] Port serial tidak dapat dibuka/diakses dalam "
                f"{SERIAL_CONNECT_TIMEOUT_SEC:.0f}s; CMD_INIT / CMD_CAM_HOME ditunda."
            )
            break
        time.sleep(0.05)
    if controller.serial_connected:
        print("[MASTER][INIT] Port serial siap; ESP32 tidak di-reset saat open.")

    # Baru setelah serial terhubung, mulai YoLoWorker. Homing kamera
        # (CMD_CAM_HOME -> ACK_CAM_DONE) dilakukan oleh worker setelah serial siap.
    yolo.start()

    ctrl_thread = None
    try:
        if preview:
            import cv2

            ctrl_thread = threading.Thread(target=controller.run, name="master_controller", daemon=True)
            ctrl_thread.start()
            # Window dibuat secara lazy hanya saat pertama kali ada frame valid;
            # jangan buat saat startup sementara belum ada frame.
            window_created = False
            try:
                while ctrl_thread.is_alive():
                    vis = yolo.get_preview_frame()
                    if vis is not None and isinstance(vis, np.ndarray) and vis.size > 0:
                        if not window_created:
                            cv2.namedWindow(PREVIEW_WINDOW_NAME, cv2.WINDOW_NORMAL)
                            window_created = True
                        cv2.imshow(PREVIEW_WINDOW_NAME, vis)
                        # waitKey hanya di main thread dan hanya setelah window dibuat.
                        key = cv2.waitKey(30) & 0xFF
                        if key in (ord("q"), 27):
                            controller.stop()
                            break
                    else:
                        # Belum ada frame valid: jangan panggil waitKey GUI
                        # sebelum window ada.
                        time.sleep(0.01)
            finally:
                if window_created:
                    try:
                        cv2.destroyAllWindows()
                    except Exception:
                        pass
        else:
            controller.run()
    except KeyboardInterrupt:
        print("\n[SHUTDOWN] Sistem dihentikan oleh pengguna.")
    finally:
        if ctrl_thread is not None:
            ctrl_thread.join(timeout=5.0)
        try:
            web_bridge.stop()
        except Exception:
            pass
        yolo.stop()
        controller.shutdown()


if __name__ == "__main__":
    main()
