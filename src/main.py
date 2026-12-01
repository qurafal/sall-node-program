import os
import time
from config import ConfigManager
from master_controller import MasterController
from yolo_worker import YoLoWorker
from command_processing import CommandProcessor
from web_bridge import WebBridge


def main():
    print("Sistem Traffic Light Memulai Booting...")

    config_mgr = ConfigManager()

    while not config_mgr.is_valid:
        print("[CONFIG] Konfigurasi tidak valid, menunggu perbaikan (edit file)...")
        for err in config_mgr.errors:
            print(f"  - {err}")
        time.sleep(2)
        config_mgr.reload_if_changed()

    config_mgr.print_all_config()

    yolo = YoLoWorker(config_mgr)
    yolo.start()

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

    try:
        controller.run()
    except KeyboardInterrupt:
        print("\n[SHUTDOWN] Sistem dihentikan oleh pengguna.")
    finally:
        try:
            web_bridge.stop()
        except Exception:
            pass
        yolo.stop()
        controller.shutdown()


if __name__ == "__main__":
    main()