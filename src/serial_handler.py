import threading
import time
import sys
from collections import deque

import serial

from protocol import HEADER_BYTES, Command, build_frame, parse_stream

try:
    import termios
except Exception:  # pragma: no cover - non-POSIX
    termios = None

# Settle minimal setelah open (tanpa mengandalkan reboot ESP32).
OPEN_SETTLE_SEC = 0.2

# Kapasitas antrian frame kamera; frame tertanggal dibuang saat penuh.
CAM_QUEUE_MAXLEN = 32

# Kapasitas antrian frame non-kamera (untuk MasterController).
FRAME_QUEUE_MAXLEN = 64


class SerialHandler:
    def __init__(self, config_mgr):
        self.config = config_mgr
        self._buffer = bytearray()
        self._write_lock = threading.Lock()
        # Serialisasi akses ke port serial dan _buffer (hanya reader thread +
        # clear_rx_buffer). read_frames() sekarang baca dari _frame_queue.
        self._read_lock = threading.Lock()
        self._cam_listeners = []
        self._cam_lock = threading.Lock()
        self._frame_lock = threading.Lock()
        # Antrian frame non-kamera (ACK_TRANSITION, ACK_INIT_OK, dst.) untuk
        # MasterController. Diisi oleh reader thread latar belakang.
        self._frame_queue = deque(maxlen=FRAME_QUEUE_MAXLEN)
        # Antrian frame kamera (ACK_CAM_DONE / ACK_CAM_ERROR) untuk YoLoWorker.
        self._cam_queue = deque(maxlen=CAM_QUEUE_MAXLEN)
        self._cam_event = threading.Event()
        self.serial = None
        # Reader thread latar belakang: selalu mencuri port serial sehingga
        # frame kamera di-routing ke _cam_queue segera tiba, tidak bergantung
        # pada kapan MasterController memanggil read_frames().
        self._reader_stop = threading.Event()
        self._reader_thread = None
        # Ter-set setelah port berhasil dibuka (dan pembaca RX siap); thread-safe.
        self._connected_event = threading.Event()
        self._open()

    def _disable_hupcl_posix(self):
        """Nonaktifkan HUPCL agar ESP32 tidak reset saat proses Python tutup/restart (POSIX)."""
        if termios is None or self.serial is None:
            return
        try:
            if not sys.platform.startswith(("linux", "darwin", "freebsd", "openbsd", "netbsd")):
                return
            fd = self.serial.fileno()
            attrs = termios.tcgetattr(fd)
            # c_cflag index 2
            attrs[2] &= ~getattr(termios, "HUPCL", 0)
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except Exception:
            pass

    def _open(self):
        # Buka port tanpa memicu auto-reset (DTR/RTS low sebelum open)
        ser = serial.Serial()
        ser.port = self.config.serial_port
        ser.baudrate = self.config.baud_rate
        ser.timeout = 0
        try:
            ser.dtr = False
            ser.rts = False
        except Exception:
            pass
        ser.open()
        try:
            ser.dtr = False
            ser.rts = False
        except Exception:
            pass
        self.serial = ser
        self._disable_hupcl_posix()
        # Flush buffer & settle minimal; sinkronisasi state via CMD_RESYNC/CMD_INIT
        try:
            self.serial.reset_input_buffer()
            self.serial.reset_output_buffer()
        except Exception:
            pass
        time.sleep(OPEN_SETTLE_SEC)
        try:
            self.serial.reset_input_buffer()
        except Exception:
            pass
        # Port terbuka dan buffer bersih: tandai siap terhubung (thread-safe).
        self._connected_event.set()
        # Mulai reader thread latar belakang.
        self._reader_stop.clear()
        self._reader_thread = threading.Thread(
            target=self._reader_loop, daemon=True, name="serial_reader"
        )
        self._reader_thread.start()

    def clear_rx_buffer(self):
        """Buang byte serial yang belum terbaca + semua antrian frame.

        Dipanggil tepat sebelum command baru dikirim supaya ACK basi
        (mis. ACK_TRANSITION / ACK_REJECTED dari siklus sebelumnya) tidak
        pernah dipenuhi oleh _wait_ack() untuk command berikutnya.
        """
        try:
            if self.serial is not None and self.serial.is_open:
                with self._read_lock:
                    self.serial.read_all()
        except Exception:
            pass
        self._buffer.clear()
        with self._frame_lock:
            self._frame_queue.clear()
        self.clear_camera_queue()

    @property
    def is_open(self) -> bool:
        return self.serial is not None and self.serial.is_open

    def is_connected(self) -> bool:
        """Thread-safe: True hanya setelah port berhasil dibuka dan siap baca."""
        return self._connected_event.is_set() and self.is_open

    def register_camera_listener(self, cb):
        """Daftarkan callback ``cb(cmd:int, payload:bytes)`` untuk ACK kamera.

        Listener dipanggil setiap kali ``read_frames()`` menerima ``ACK_CAM_DONE``
        atau ``ACK_CAM_ERROR``. Frame kamera tidak diteruskan ke MasterController.
        """
        with self._cam_lock:
            self._cam_listeners.append(cb)

    def _dispatch_camera(self, cmd: int, payload: bytes):
        with self._cam_lock:
            listeners = list(self._cam_listeners)
        for cb in listeners:
            try:
                cb(cmd, payload)
            except Exception:
                pass

    def read_frames(self):
        """Ambil semua frame non-kamera dari antrian reader thread.

        Frame kamera (ACK_CAM_DONE / ACK_CAM_ERROR) telah di-routing oleh
        reader thread ke _cam_queue dan tidak akan muncul di sini.
        """
        result = []
        with self._frame_lock:
            while self._frame_queue:
                result.append(self._frame_queue.popleft())
        return result

    def pop_camera_frame(self):
        """Ambil dan hapus satu frame kamera dari antrian tanpa menunggu.

        Mengembalikan (cmd, payload) atau None jika antrian kosong.
        """
        with self._cam_lock:
            if not self._cam_queue:
                return None
            return self._cam_queue.popleft()

    def wait_camera_frame(self, timeout=None):
        """Tunggu frame kamera sampai timeout (detik).

        Mengembalikan (cmd, payload) atau None jika timeout. Frame yang diambil
        dihapus dari antrian. Dipakai konsumen kamera (YoLoWorker) untuk menunggu
        ACK_CAM_DONE / ACK_CAM_ERROR secara independen dari loop MasterController.
        """
        deadline = None if timeout is None else time.time() + timeout
        while True:
            with self._cam_lock:
                if self._cam_queue:
                    return self._cam_queue.popleft()
                # Antrian kosong: reset event agar frame baru akan men-set-nya.
                self._cam_event.clear()
            if deadline is not None and time.time() > deadline:
                return None
            remaining = None if deadline is None else max(0.001, deadline - time.time())
            self._cam_event.wait(remaining)

    def clear_camera_queue(self):
        """Buang seluruh antrian frame kamera dan reset event-nya."""
        with self._cam_lock:
            self._cam_queue.clear()
        self._cam_event.clear()

    def _reader_loop(self):
        """Thread latar belakang: baca serial terus-menerus dan route frame.

        Frame kamera -> _cam_queue (+ _cam_event) untuk YoLoWorker.
        Frame non-kamera -> _frame_queue untuk MasterController (read_frames).
        Satu-satunya thread yang menyentuh port serial untuk pembaca, sehingga
        tidak ada dua thread berebut membaca serial.
        """
        while not self._reader_stop.is_set():
            if self.serial is None:
                time.sleep(0.01)
                continue
            try:
                data = self.serial.read_all()
            except Exception:
                time.sleep(0.01)
                continue
            if not data:
                time.sleep(0.005)
                continue
            with self._read_lock:
                self._buffer.extend(data)
                frames = parse_stream(self._buffer)
                self._compact_buffer()
            for cmd, payload in frames:
                if cmd in (Command.ACK_CAM_DONE, Command.ACK_CAM_ERROR):
                    self._dispatch_camera(cmd, payload)
                    with self._cam_lock:
                        self._cam_queue.append((cmd, payload))
                    self._cam_event.set()
                else:
                    with self._frame_lock:
                        self._frame_queue.append((cmd, payload))

    def _compact_buffer(self):
        buf = self._buffer
        n = len(buf)
        i = 0
        while i <= n - 5:
            if buf[i:i+3] == HEADER_BYTES:
                length = buf[i+3]
                if length == 0:
                    # LEN == 0 adalah sampah; resync seperti parse_stream
                    i += 1
                    continue
                if n >= i + 4 + length:
                    i += 4 + length
                    continue
                del buf[:i]
                return
            i += 1
        del buf[:i]

    def send_frame(self, cmd: int, payload: bytes = b''):
        if self.serial is None:
            raise RuntimeError("serial not connected")
        frame = build_frame(cmd, payload)
        with self._write_lock:
            self.serial.write(frame)
            self.serial.flush()

    def close(self):
        try:
            if self.serial is not None and self.serial.is_open:
                self.serial.close()
        except Exception:
            pass
        self.serial = None
        # Hentikan reader thread.
        self._reader_stop.set()
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=2.0)
            self._reader_thread = None
        self._buffer.clear()
        with self._frame_lock:
            self._frame_queue.clear()
        self.clear_camera_queue()
        self._connected_event.clear()

