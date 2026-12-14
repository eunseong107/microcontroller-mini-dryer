import time
from collections import deque
from contextlib import closing

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import serial


def decode(line):
    fields = line.decode("ascii", errors="replace").strip().split(",")
    if len(fields) != 8 or fields[0] != "DRY":
        return None
    try:
        return fields[1], float(fields[2]), float(fields[3]), int(fields[4]), int(fields[5])
    except ValueError:
        return None


def main():
    with closing(serial.Serial(baudrate=115200, timeout=0)) as port:
        port.port = "COM10"
        port.dtr = False
        figure, (temp_axis, humidity_axis) = plt.subplots(2, 1, sharex=True, figsize=(8, 5))
        figure.canvas.manager.set_window_title("Mini Dryer Monitor")
        title = figure.suptitle("Waiting for temperature and humidity")
        temp_line, = temp_axis.plot([], [], color="#d46b20")
        humidity_line, = humidity_axis.plot([], [], color="#147a81")
        temp_axis.set_ylabel("Temperature (°C)")
        humidity_axis.set_ylabel("Humidity (% RH)")
        humidity_axis.set_ylim(0, 100)
        humidity_axis.set_xlabel("Time (s)")
        for axis in (temp_axis, humidity_axis):
            axis.grid(alpha=0.3)
        figure.tight_layout()
        samples = deque(maxlen=120)
        buffer = b""
        start = time.monotonic()
        last_sample = -1.0

        def update(_frame):
            nonlocal buffer, last_sample
            if not port.is_open:
                try:
                    port.open()
                    title.set_text("COM10 connected · waiting for sensor data")
                except (OSError, serial.SerialException):
                    title.set_text("Waiting for COM10 · close other serial monitors")
                    return
            try:
                data = port.read(port.in_waiting)
            except (OSError, serial.SerialException):
                port.close()
                buffer = b""
                return
            lines = (buffer + data).split(b"\n")
            buffer = lines.pop()[-256:]
            elapsed = time.monotonic() - start
            for line in lines:
                packet = decode(line)
                if packet is None:
                    continue
                state, temp, humidity, progress, pwm = packet
                title.set_text(f"{state} · {temp:.1f} °C · {humidity:.1f}% RH · Progress {progress}% · Fan {pwm}%")
                if elapsed - last_sample >= 1:
                    samples.append((elapsed, temp, humidity))
                    last_sample = elapsed
            if samples:
                x, temperatures, humidities = zip(*samples)
                temp_line.set_data(x, temperatures)
                humidity_line.set_data(x, humidities)
                humidity_axis.set_xlim(max(0, x[-1] - 120), max(10, x[-1] + 1))
                temp_axis.set_ylim(min(temperatures) - 1, max(temperatures) + 1)

        animation = FuncAnimation(figure, update, interval=250, cache_frame_data=False)
        plt.show()
        return animation


if __name__ == "__main__":
    main()
