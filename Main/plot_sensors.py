import argparse
import csv
import sys
import threading
from collections import deque
from typing import Optional

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Thieu thu vien 'pyserial'. Hay cai dat bang lenh: pip install pyserial matplotlib")
    sys.exit(1)

try:
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
except ImportError:
    print("Thieu thu vien 'matplotlib'. Hay cai dat bang lenh: pip install pyserial matplotlib")
    sys.exit(1)


# Nguong tham chieu giong trong code STM32 Main
TARGET_SENSOR1 = 5.0
TARGET_SENSOR2 = 5.0
MAX_SAFE_FORCE = 9.0

GRIP_LABELS = {
    0: "Mo",
    1: "Dang kep",
    2: "Dang giu",
    3: "Dang mo",
}

STEPPER_LABELS = {
    0: "Dung (0 vong)",
    1: "Dang quay len",
    2: "Dang quay ve 0",
}


def choose_serial_port(cli_port: Optional[str]) -> str:
    """Chon cong COM ket noi USB-TTL voi UART3 cua STM32 Main."""
    if cli_port:
        return cli_port

    ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
    if not ports:
        print("Khong tim thay cong COM nao. Hay cam mach USB-TTL roi thu lai.")
        sys.exit(1)

    if len(ports) == 1:
        print(f"Tu dong chon cong COM duy nhat: {ports[0].device} ({ports[0].description})")
        return ports[0].device

    print("Danh sach cong COM tim thay:")
    for idx, port in enumerate(ports, start=1):
        print(f"  [{idx}] {port.device} - {port.description}")

    while True:
        choice = input("Nhap so thu tu cong COM (Enter de chon [1]): ").strip()
        if choice == "":
            return ports[0].device
        if choice.isdigit() and 1 <= int(choice) <= len(ports):
            return ports[int(choice) - 1].device
        print("Lua chon khong hop le, vui long nhap lai.")


class TelemetryBuffer:
    """Bo dem an toan da luong luu du lieu 2 cam bien theo thoi gian."""

    def __init__(self, max_points: int = 2000):
        self.lock = threading.Lock()
        self.times: deque[float] = deque(maxlen=max_points)
        self.avg1: deque[float] = deque(maxlen=max_points)
        self.avg2: deque[float] = deque(maxlen=max_points)
        self.grip_state: int = 0
        self.stepper_state: int = 0
        self.pos_revs: float = 0.0
        self.connected: bool = False
        self.last_error: str = ""

        self._base_stm_ms: Optional[int] = None
        self._last_stm_ms: Optional[int] = None
        self._time_offset_s: float = 0.0

    def set_connected(self, state: bool) -> None:
        with self.lock:
            self.connected = state

    def set_error(self, msg: str) -> None:
        with self.lock:
            self.connected = False
            self.last_error = msg

    def append_sample(
        self,
        stm_ms: int,
        val1: float,
        val2: float,
        grip_state: int,
        stepper_state: int,
        pos_revs: float,
    ) -> float:
        with self.lock:
            if self._base_stm_ms is None:
                self._base_stm_ms = stm_ms
            elif self._last_stm_ms is not None and stm_ms < self._last_stm_ms:
                # STM32 vua bi reset: noi tiep truc thoi gian ma khong nhay lui
                self._time_offset_s += (self._last_stm_ms - self._base_stm_ms) / 1000.0
                self._base_stm_ms = stm_ms

            self._last_stm_ms = stm_ms
            elapsed_s = self._time_offset_s + (stm_ms - self._base_stm_ms) / 1000.0

            self.times.append(elapsed_s)
            self.avg1.append(val1)
            self.avg2.append(val2)
            self.grip_state = grip_state
            self.stepper_state = stepper_state
            self.pos_revs = pos_revs
            return elapsed_s

    def snapshot(self):
        with self.lock:
            return (
                list(self.times),
                list(self.avg1),
                list(self.avg2),
                self.grip_state,
                self.stepper_state,
                self.pos_revs,
                self.connected,
                self.last_error,
            )


def serial_reader_worker(
    port_name: str,
    baud: int,
    buf: TelemetryBuffer,
    stop_event: threading.Event,
    csv_path: Optional[str],
) -> None:
    """Luong doc Serial lien tuc de khong bao gio bi tre buffer."""
    csv_file = None
    csv_writer = None
    ser = None

    try:
        ser = serial.Serial(port_name, baudrate=baud, timeout=0.5)
        buf.set_connected(True)
        ser.reset_input_buffer()

        if csv_path:
            csv_file = open(csv_path, mode="w", newline="", encoding="utf-8")
            csv_writer = csv.writer(csv_file)
            csv_writer.writerow(
                ["time_s", "stm32_ms", "sensor1_avg", "sensor2_avg", "grip_state", "stepper_state", "pos_revs"]
            )

        while not stop_event.is_set():
            raw = ser.readline()
            if not raw:
                continue

            line = raw.decode("utf-8", errors="ignore").strip()
            if line.startswith("#"):
                print(f"[STM32] {line}")
                continue
            if not line.startswith("$DATA,"):
                continue

            parts = line.split(",")
            if len(parts) != 7:
                continue

            try:
                stm_ms = int(parts[1])
                val1 = float(parts[2])
                val2 = float(parts[3])
                grip_state = int(parts[4])
                stepper_state = int(parts[5])
                pos_revs = float(parts[6])
            except ValueError:
                continue

            elapsed_s = buf.append_sample(stm_ms, val1, val2, grip_state, stepper_state, pos_revs)
            if csv_writer is not None:
                csv_writer.writerow([f"{elapsed_s:.3f}", stm_ms, val1, val2, grip_state, stepper_state, pos_revs])

    except serial.SerialException as exc:
        err_msg = f"Loi ket noi {port_name}: {exc}"
        buf.set_error(err_msg)
        print(err_msg)
    finally:
        buf.set_connected(False)
        if ser is not None and ser.is_open:
            ser.close()
        if csv_file is not None:
            csv_file.close()


def update_axis_limits(ax, times: list[float], values: list[float], target: float, window_s: float) -> None:
    """Cap nhat khung nhin truc X (cua so truot) va truc Y cho tung do thi."""
    if not times:
        ax.set_xlim(0, window_s)
        ax.set_ylim(-1.0, MAX_SAFE_FORCE + 2.0)
        return

    t_max = times[-1]
    t_min = max(0.0, t_max - window_s)
    ax.set_xlim(t_min, max(window_s, t_max + 0.5))

    # Chi tinh min/max tren khoang thoi gian dang hien thi
    visible_vals = [v for t, v in zip(times, values) if t >= t_min]
    if not visible_vals:
        visible_vals = values

    y_low = min(min(visible_vals), 0.0) - 1.0
    y_high = max(max(visible_vals), target, MAX_SAFE_FORCE) + 1.5
    if y_high - y_low < 4.0:
        y_high = y_low + 4.0
    ax.set_ylim(y_low, y_high)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Ve do thi thoi gian thuc 2 gia tri trung binh cam bien tu STM32 Main (UART3)."
    )
    parser.add_argument("--port", type=str, default=None, help="Ten cong COM (vi du: COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Toc do baud (mac dinh: 115200)")
    parser.add_argument("--window", type=float, default=30.0, help="Cua so thoi gian hien thi (giay)")
    parser.add_argument("--csv", type=str, default=None, help="Duong dan file CSV de luu du lieu (tuy chon)")
    args = parser.parse_args()

    port_name = choose_serial_port(args.port)
    print(f"Dang mo cong {port_name} o toc do {args.baud} baud... (Dong cua so do thi de thoat)")

    buf = TelemetryBuffer(max_points=max(1000, int(args.window * 40)))
    stop_event = threading.Event()
    reader = threading.Thread(
        target=serial_reader_worker,
        args=(port_name, args.baud, buf, stop_event, args.csv),
        daemon=True,
    )
    reader.start()

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    fig.subplots_adjust(hspace=0.28, top=0.88, bottom=0.09, left=0.09, right=0.96)

    # Do thi 1: Gia tri trung binh Cam bien 1
    (line1,) = ax1.plot([], [], color="#1f77b4", linewidth=2.0, label="Trung bình Cảm biến 1")
    ax1.axhline(TARGET_SENSOR1, color="#2ca02c", linestyle="--", linewidth=1.2, label=f"Ngưỡng kẹp ({TARGET_SENSOR1})")
    ax1.axhline(MAX_SAFE_FORCE, color="#d62728", linestyle=":", linewidth=1.2, label=f"Ngưỡng an toàn ({MAX_SAFE_FORCE})")
    ax1.set_title("Cảm biến 1 (Trung bình): ---")
    ax1.set_ylabel("Giá trị lực (TB)")
    ax1.grid(True, linestyle="--", alpha=0.4)
    ax1.legend(loc="upper left", ncol=3, fontsize=9)

    # Do thi 2: Gia tri trung binh Cam bien 2
    (line2,) = ax2.plot([], [], color="#ff7f0e", linewidth=2.0, label="Trung bình Cảm biến 2")
    ax2.axhline(TARGET_SENSOR2, color="#2ca02c", linestyle="--", linewidth=1.2, label=f"Ngưỡng kẹp ({TARGET_SENSOR2})")
    ax2.axhline(MAX_SAFE_FORCE, color="#d62728", linestyle=":", linewidth=1.2, label=f"Ngưỡng an toàn ({MAX_SAFE_FORCE})")
    ax2.set_title("Cảm biến 2 (Trung bình): ---")
    ax2.set_xlabel("Thời gian (giây)")
    ax2.set_ylabel("Giá trị lực (TB)")
    ax2.grid(True, linestyle="--", alpha=0.4)
    ax2.legend(loc="upper left", ncol=3, fontsize=9)

    def on_close(_event):
        stop_event.set()

    fig.canvas.mpl_connect("close_event", on_close)

    def animate(_frame):
        times, avg1, avg2, grip_st, step_st, pos_revs, connected, err = buf.snapshot()

        if err:
            fig.suptitle(err, color="red", fontsize=12, fontweight="bold")
            return line1, line2

        line1.set_data(times, avg1)
        line2.set_data(times, avg2)

        update_axis_limits(ax1, times, avg1, TARGET_SENSOR1, args.window)
        update_axis_limits(ax2, times, avg2, TARGET_SENSOR2, args.window)

        if times:
            ax1.set_title(f"Cảm biến 1 (Trung bình): {avg1[-1]:.2f}")
            ax2.set_title(f"Cảm biến 2 (Trung bình): {avg2[-1]:.2f}")

        conn_str = "Đã kết nối" if connected else "Đang chờ dữ liệu..."
        grip_txt = GRIP_LABELS.get(grip_st, str(grip_st))
        step_txt = STEPPER_LABELS.get(step_st, str(step_st))
        fig.suptitle(
            f"[{port_name} - {conn_str}]   Kẹp: {grip_txt}   |   Stepper: {step_txt} (Vị trí: {pos_revs:.2f} vòng)",
            fontsize=11,
            fontweight="bold",
        )
        return line1, line2

    _ani = FuncAnimation(fig, animate, interval=50, blit=False, cache_frame_data=False)

    try:
        plt.show()
    finally:
        stop_event.set()
        reader.join(timeout=1.0)


if __name__ == "__main__":
    main()
