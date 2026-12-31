"""Live velocity/position plot and PID tuning tool for the STM32 SimpleFOC firmware."""

from __future__ import annotations

import argparse
import csv
import math
import queue
import re
import signal
import threading
import tkinter as tk
from collections import deque
from tkinter import ttk

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


DATA_PREFIX = "DATA,"
_NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
# Bare letter (e.g. "P") is a query; letter + number (e.g. "P0.5") sets a value.
COMMAND_PATTERN = re.compile(rf"^[AKJLMPIDO](?:{_NUMBER})?$")
# Text replies produced by the firmware's command GET branches.
PARAM_PATTERNS = (
    (re.compile(rf"^Kp\s*=\s*({_NUMBER})"), "p_value"),
    (re.compile(rf"^Ki\s*=\s*({_NUMBER})"), "i_value"),
    (re.compile(rf"^Kd\s*=\s*({_NUMBER})"), "d_value"),
    (re.compile(rf"^Output ramp\s*=\s*({_NUMBER})"), "output_ramp_value"),
    (re.compile(rf"^Pos P\s*=\s*({_NUMBER})"), "pos_p_value"),
    (re.compile(rf"^Pos I\s*=\s*({_NUMBER})"), "pos_i_value"),
    (re.compile(rf"^Pos D\s*=\s*({_NUMBER})"), "pos_d_value"),
    (re.compile(rf"^Pos ramp\s*=\s*({_NUMBER})"), "pos_ramp_value"),
    (re.compile(rf"^desired_angle\s*=\s*({_NUMBER})"), "target_value"),
)


class SerialReader:
    def __init__(self, port: str, baudrate: int) -> None:
        self.serial = serial.Serial(port, baudrate, timeout=0.2)
        self.lines: queue.Queue[str] = queue.Queue()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def _read_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                line = self.serial.readline().decode("ascii", errors="replace").strip()
            except serial.SerialException as exc:
                self.lines.put(f"Serial error: {exc}")
                return
            if line:
                self.lines.put(line)

    def send(self, command: str) -> None:
        if not COMMAND_PATTERN.fullmatch(command):
            raise ValueError("Invalid command")
        self.serial.write((command + "\n").encode("ascii"))

    def close(self) -> None:
        self.stop_event.set()
        self.thread.join(timeout=1.0)
        if self.serial.is_open:
            self.serial.close()


class VelocityTuner(tk.Tk):
    def __init__(self, reader: SerialReader, history_seconds: float) -> None:
        super().__init__()
        self.reader = reader
        self.history_seconds = history_seconds
        self.start_time: float | None = None
        self.times: deque[float] = deque()
        self.position_targets: deque[float] = deque()
        self.positions: deque[float] = deque()
        self.velocity_targets: deque[float] = deque()
        self.velocities: deque[float] = deque()
        self.current_q: deque[float] = deque()
        self.current_d: deque[float] = deque()
        self._after_id: str | None = None
        self._closed = False
        self.status = tk.StringVar(value="Connected - querying board...")
        self.target_value = tk.StringVar(value="0")
        self.pos_p_value = tk.StringVar(value="20.0")
        self.pos_i_value = tk.StringVar(value="0.0")
        self.pos_d_value = tk.StringVar(value="0.0")
        self.pos_ramp_value = tk.StringVar(value="2000.0")
        self.p_value = tk.StringVar(value="0.8")
        self.i_value = tk.StringVar(value="0.5")
        self.d_value = tk.StringVar(value="0.0")
        self.output_ramp_value = tk.StringVar(value="100.0")
        self.initfoc_status = tk.StringVar(value="initFOC: waiting")

        self.title("Mi_X Driver Tuner - Cascade Angle")
        self.geometry("1050x1000")
        self.protocol("WM_DELETE_WINDOW", self.close)
        self._build_controls()
        self._build_plot()
        self.animation = FuncAnimation(
            self.figure, self._update_plot, interval=30, blit=False, cache_frame_data=False
        )
        self._after_id = self.after(20, self._consume_serial)
        self.after(500, self._query_all)

    def _build_controls(self) -> None:
        controls = ttk.LabelFrame(self, text="Motor control")
        controls.pack(fill=tk.X, padx=8, pady=(8, 4))
        ttk.Label(controls, text="Angle setpoint (deg)").grid(row=0, column=0, padx=(8, 2), pady=8)
        ttk.Entry(controls, textvariable=self.target_value, width=11).grid(row=0, column=1, padx=2)
        ttk.Button(controls, text="Send A", command=lambda: self._send_value("A", self.target_value)).grid(
            row=0, column=2, padx=(2, 8), pady=8
        )
        ttk.Button(controls, text="Refresh params", command=self._query_all).grid(
            row=0, column=3, padx=(2, 8), pady=8
        )

        position_frame = ttk.LabelFrame(self, text="Position loop (outer)")
        position_frame.pack(fill=tk.X, padx=8, pady=4)
        self._build_field_row(
            position_frame,
            (("Pos P (1/s)", "K", self.pos_p_value), ("Pos I", "L", self.pos_i_value),
             ("Pos D", "M", self.pos_d_value), ("Pos ramp", "J", self.pos_ramp_value)),
            row=0,
        )

        velocity_frame = ttk.LabelFrame(self, text="Velocity PID (inner loop)")
        velocity_frame.pack(fill=tk.X, padx=8, pady=4)
        self._build_field_row(
            velocity_frame,
            (("Kp", "P", self.p_value), ("Ki", "I", self.i_value),
             ("Kd", "D", self.d_value), ("Output ramp", "O", self.output_ramp_value)),
            row=0,
        )
        ttk.Label(velocity_frame, textvariable=self.status).grid(
            row=1, column=0, columnspan=10, sticky=tk.W, padx=8, pady=(0, 6)
        )
        self.initfoc_indicator = tk.Canvas(velocity_frame, width=18, height=18, highlightthickness=0)
        self.initfoc_indicator.grid(row=1, column=10, padx=(8, 2))
        self.initfoc_circle = self.initfoc_indicator.create_oval(2, 2, 16, 16, fill="gray", outline="")
        ttk.Label(velocity_frame, textvariable=self.initfoc_status).grid(row=1, column=11, padx=2)

    def _build_field_row(self, frame: ttk.LabelFrame, fields: tuple, row: int) -> None:
        for column, (label, command, variable) in enumerate(fields):
            base_column = column * 3
            ttk.Label(frame, text=label, width=12, anchor=tk.W).grid(
                row=row, column=base_column, padx=(8, 2), pady=5
            )
            ttk.Entry(frame, textvariable=variable, width=11).grid(
                row=row, column=base_column + 1, padx=2, pady=5
            )
            ttk.Button(
                frame, text=f"Send {command}",
                command=lambda c=command, v=variable: self._send_value(c, v),
            ).grid(row=row, column=base_column + 2, padx=(2, 8), pady=5)

    def _build_plot(self) -> None:
        self.figure, (self.position_axis, self.velocity_axis, self.current_axis) = plt.subplots(
            3, 1, figsize=(9, 7), sharex=True
        )
        self.position_target_line, = self.position_axis.plot([], [], label="Position setpoint")
        self.position_line, = self.position_axis.plot([], [], label="Actual position")
        self.velocity_target_line, = self.velocity_axis.plot([], [], label="Velocity setpoint")
        self.velocity_line, = self.velocity_axis.plot([], [], label="Velocity")
        self.current_q_line, = self.current_axis.plot([], [], label="Current q")
        self.current_d_line, = self.current_axis.plot([], [], label="Current d")
        self.position_axis.set_ylabel("Position (deg)")
        self.velocity_axis.set_ylabel("Velocity (rad/s)")
        self.current_axis.set_ylabel("Current (A)")
        self.current_axis.set_xlabel("Time (s)")
        for axis in (self.position_axis, self.velocity_axis, self.current_axis):
            axis.grid(True)
            axis.legend(loc="upper left")
        self.canvas = FigureCanvasTkAgg(self.figure, master=self)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

    def _send_value(self, command: str, variable: tk.StringVar) -> None:
        value = variable.get().strip()
        if value:
            try:
                numeric = float(value)
            except ValueError:
                self.status.set(f"Invalid value for {command}: {value}")
                return
            if not math.isfinite(numeric):
                self.status.set(f"Invalid value for {command}: {value}")
                return
        try:
            self.reader.send(command + value)
        except ValueError:
            self.status.set(f"Invalid value for {command}: {value}")
            return
        self.status.set(f"Sent {command}{value}" if value else f"Queried {command}")

    def _query_all(self) -> None:
        if self._closed:
            return
        for command in ("A", "K", "L", "M", "J", "P", "I", "D", "O"):
            try:
                self.reader.send(command)
            except ValueError:
                pass
        self.status.set("Queried board for current parameters")

    def _consume_serial(self) -> None:
        while True:
            try:
                line = self.reader.lines.get_nowait()
            except queue.Empty:
                break
            if line.startswith(DATA_PREFIX):
                self._add_sample(line)
            elif line.startswith("INIT FOC,"):
                self._update_initfoc(line)
            elif line.startswith("PID,"):
                self._update_pid(line)
            elif line.startswith("Serial error:"):
                self.status.set(line)
            else:
                self._update_param(line)
        if not self._closed:
            self._after_id = self.after(20, self._consume_serial)

    def _add_sample(self, line: str) -> None:
        try:
            _, timestamp, position_target, position, velocity_target, velocity, current_q, current_d = next(
                csv.reader([line])
            )
            sample_time = float(timestamp) / 1000.0
            position_target_value = float(position_target)
            position_value = float(position)
            velocity_target_value = float(velocity_target)
            velocity_value = float(velocity)
            current_q_value = float(current_q)
            current_d_value = float(current_d)
        except (ValueError, StopIteration):
            return
        if self.start_time is None:
            self.start_time = sample_time
        relative_time = sample_time - self.start_time
        self.times.append(relative_time)
        self.position_targets.append(position_target_value)
        self.positions.append(position_value)
        self.velocity_targets.append(velocity_target_value)
        self.velocities.append(velocity_value)
        self.current_q.append(current_q_value)
        self.current_d.append(current_d_value)
        cutoff = relative_time - self.history_seconds
        while self.times and self.times[0] < cutoff:
            self.times.popleft()
            self.position_targets.popleft()
            self.positions.popleft()
            self.velocity_targets.popleft()
            self.velocities.popleft()
            self.current_q.popleft()
            self.current_d.popleft()

    def _update_initfoc(self, line: str) -> None:
        result = line.partition(",")[2].strip().upper()
        color = "green" if result == "OK" else "red" if result == "FAIL" else "gray"
        self.initfoc_indicator.itemconfigure(self.initfoc_circle, fill=color)
        self.initfoc_status.set(f"initFOC: {result.lower()}")

    def _update_pid(self, line: str) -> None:
        try:
            _, p, i, d, ramp = next(csv.reader([line]))
            self.p_value.set(p)
            self.i_value.set(i)
            self.d_value.set(d)
            self.output_ramp_value.set(ramp)
        except (ValueError, StopIteration):
            return

    def _update_param(self, line: str) -> None:
        for pattern, attribute in PARAM_PATTERNS:
            match = pattern.match(line)
            if match:
                getattr(self, attribute).set(match.group(1))
                return

    def _update_plot(self, _frame: object) -> None:
        if not self.times:
            return
        times = list(self.times)
        self.position_target_line.set_data(times, list(self.position_targets))
        self.position_line.set_data(times, list(self.positions))
        self.velocity_target_line.set_data(times, list(self.velocity_targets))
        self.velocity_line.set_data(times, list(self.velocities))
        self.current_q_line.set_data(times, list(self.current_q))
        self.current_d_line.set_data(times, list(self.current_d))
        for axis in (self.position_axis, self.velocity_axis, self.current_axis):
            axis.set_xlim(max(0.0, times[-1] - self.history_seconds), max(self.history_seconds, times[-1]))
        self._set_axis_limits(self.position_axis, list(self.position_targets) + list(self.positions))
        self._set_axis_limits(self.velocity_axis, list(self.velocity_targets) + list(self.velocities))
        self._set_axis_limits(self.current_axis, list(self.current_q) + list(self.current_d))
        self.canvas.draw_idle()

    @staticmethod
    def _set_axis_limits(axis: plt.Axes, values: list[float]) -> None:
        minimum, maximum = min(values), max(values)
        margin = max(0.5, (maximum - minimum) * 0.1)
        axis.set_ylim(minimum - margin, maximum + margin)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._after_id is not None:
            try:
                self.after_cancel(self._after_id)
            except tk.TclError:
                pass
            self._after_id = None
        if self.animation is not None:
            try:
                self.animation.event_source.stop()
            except (AttributeError, RuntimeError):
                pass
        try:
            self.reader.close()
        finally:
            try:
                self.destroy()
            except tk.TclError:
                pass


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, for example COM5")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--history", type=float, default=10.0, help="Visible plot history in seconds")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    try:
        reader = SerialReader(args.port, args.baudrate)
    except serial.SerialException as exc:
        raise SystemExit(f"Could not open {args.port}: {exc}") from exc
    app = VelocityTuner(reader, args.history)

    def handle_sigint(_signum: int, _frame: object) -> None:
        # Schedule on the Tk thread; the periodic after() loop lets Python run this handler.
        app.after(0, app.close)

    signal.signal(signal.SIGINT, handle_sigint)
    try:
        app.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        app.close()


if __name__ == "__main__":
    main()
