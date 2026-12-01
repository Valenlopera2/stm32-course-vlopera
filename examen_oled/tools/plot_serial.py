#!/usr/bin/env python3
"""
plot_serial.py - Grafica en el PC la senal del ADC y el acelerometro que
manda la Nucleo con el comando "stream on".

Formato de cada linea que llega (50 por segundo):
    $,<ms>,<adc 0..4095>,<ax mg>,<ay mg>,<az mg>

Las demas lineas (eco, respuestas, prompt) se imprimen en la consola.
Los botones de abajo mandan "mode clock" / "mode accel" a la tarjeta, asi
los modos tambien se cambian desde aqui.

Uso (con CoolTerm CERRADO, el puerto solo lo puede tener un programa):
    pip install pyserial matplotlib
    python3 plot_serial.py                    # /dev/ttyACM0 a 115200
    python3 plot_serial.py /dev/ttyACM1       # otro puerto
    python3 plot_serial.py --csv datos.csv    # ademas guarda las muestras

Autor: Valentina Lopera Urrego
"""

import argparse
import collections
import threading
import time

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button

WINDOW = 500          # muestras visibles: 500 x 20 ms = 10 s
VREF = 3.3            # voltaje de referencia del ADC
FULL_SCALE = 4095.0   # 12 bits


def main():
    parser = argparse.ArgumentParser(description="Grafica el stream de la Nucleo")
    parser.add_argument("port", nargs="?", default="/dev/ttyACM0", help="puerto serie")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--csv", help="archivo donde guardar las muestras")
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    csv_file = open(args.csv, "w") if args.csv else None
    if csv_file:
        csv_file.write("ms,adc,v,ax_mg,ay_mg,az_mg\n")

    t = collections.deque(maxlen=WINDOW)
    v = collections.deque(maxlen=WINDOW)
    ax = collections.deque(maxlen=WINDOW)
    ay = collections.deque(maxlen=WINDOW)
    az = collections.deque(maxlen=WINDOW)
    lock = threading.Lock()
    running = True

    def send(cmd):
        """Manda un comando como si se escribiera en la terminal."""
        ser.write((cmd + "\r").encode())

    def reader():
        """Hilo que lee lineas del puerto y llena las colas."""
        buf = b""
        while running:
            buf += ser.read(256)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="ignore").strip()
                if line.startswith("$,"):
                    parts = line.split(",")
                    if len(parts) != 6:
                        continue
                    try:
                        ms, adc, x, y, z = (int(p) for p in parts[1:])
                    except ValueError:
                        continue
                    volts = adc * VREF / FULL_SCALE
                    with lock:
                        t.append(ms / 1000.0)
                        v.append(volts)
                        ax.append(x / 1000.0)
                        ay.append(y / 1000.0)
                        az.append(z / 1000.0)
                    if csv_file:
                        csv_file.write(f"{ms},{adc},{volts:.4f},{x},{y},{z}\n")
                elif line:
                    print(line.lstrip("> "))

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    time.sleep(0.2)
    send("stream on")

    fig, (ax_adc, ax_acc) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
    fig.subplots_adjust(bottom=0.18, hspace=0.15)
    fig.canvas.manager.set_window_title("Nucleo F411RE - ADC y MPU6050")

    (line_v,) = ax_adc.plot([], [], lw=1.5, label="ADC PA0")
    ax_adc.set_ylabel("Voltaje [V]")
    ax_adc.set_ylim(-0.1, VREF + 0.1)
    ax_adc.grid(True, alpha=0.3)
    ax_adc.legend(loc="upper left")

    (line_x,) = ax_acc.plot([], [], lw=1.2, label="X")
    (line_y,) = ax_acc.plot([], [], lw=1.2, label="Y")
    (line_z,) = ax_acc.plot([], [], lw=1.2, label="Z")
    ax_acc.set_ylabel("Aceleracion [g]")
    ax_acc.set_xlabel("Tiempo [s]")
    ax_acc.set_ylim(-2.1, 2.1)
    ax_acc.grid(True, alpha=0.3)
    ax_acc.legend(loc="upper left", ncol=3)

    def update(_frame):
        with lock:
            if not t:
                return line_v, line_x, line_y, line_z
            tt = list(t)
            line_v.set_data(tt, list(v))
            line_x.set_data(tt, list(ax))
            line_y.set_data(tt, list(ay))
            line_z.set_data(tt, list(az))
        ax_acc.set_xlim(tt[0], max(tt[-1], tt[0] + 1.0))
        return line_v, line_x, line_y, line_z

    b_clock = Button(fig.add_axes([0.13, 0.03, 0.2, 0.06]), "Modo hora")
    b_accel = Button(fig.add_axes([0.36, 0.03, 0.2, 0.06]), "Modo acelerometro")
    b_info = Button(fig.add_axes([0.59, 0.03, 0.12, 0.06]), "info")
    b_clock.on_clicked(lambda _e: send("mode clock"))
    b_accel.on_clicked(lambda _e: send("mode accel"))
    b_info.on_clicked(lambda _e: send("info"))

    _anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    try:
        plt.show()
    finally:
        running = False
        send("stream off")
        time.sleep(0.1)
        ser.close()
        if csv_file:
            csv_file.close()


if __name__ == "__main__":
    main()
