#!/usr/bin/env python3
"""
plot_serial.py - Grafica en el PC el ADC (PA0, PA1) y el acelerometro (X, Y, Z)
de la Nucleo, y permite mandar comandos sin abrir CoolTerm.

La placa manda una linea por muestra con el comando "stream on" (el script lo
envia solo al abrir y manda "stream off" al cerrar):
    $,<ms>,<PA0 0..4095>,<PA1 0..4095>,<ax mg>,<ay mg>,<az mg>

Las demas lineas (respuestas de los comandos) salen en el cuadro de la derecha.

Uso (con CoolTerm CERRADO o desconectado: el puerto es de un solo programa):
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
from matplotlib.widgets import Button, TextBox

WINDOW = 200          # muestras visibles: 200 x 50 ms = 10 s
VREF = 3.3            # voltaje de referencia del ADC
FULL_SCALE = 4095.0   # 12 bits
REPLY_LINES = 14      # lineas de respuesta que se ven en el cuadro


def main():
    parser = argparse.ArgumentParser(description="Grafica el stream de la Nucleo")
    parser.add_argument("port", nargs="?", default="/dev/ttyACM0", help="puerto serie")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--csv", help="archivo donde guardar las muestras")
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    csv_file = open(args.csv, "w") if args.csv else None
    if csv_file:
        csv_file.write("ms,pa0,pa1,v0,v1,ax_mg,ay_mg,az_mg\n")

    t = collections.deque(maxlen=WINDOW)
    v0 = collections.deque(maxlen=WINDOW)
    v1 = collections.deque(maxlen=WINDOW)
    ax = collections.deque(maxlen=WINDOW)
    ay = collections.deque(maxlen=WINDOW)
    az = collections.deque(maxlen=WINDOW)
    replies = collections.deque(maxlen=REPLY_LINES)
    lock = threading.Lock()
    running = True

    def send(cmd):
        """Manda un comando como si se escribiera en la terminal."""
        ser.write((cmd.strip() + "\r").encode())

    def reader():
        """Hilo que lee lineas del puerto: muestras a las colas, lo demas al cuadro."""
        buf = b""
        while running:
            buf += ser.read(256)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="ignore").strip()
                if line.startswith("$,"):
                    parts = line.split(",")
                    if len(parts) != 7:
                        continue
                    try:
                        ms, a0, a1, x, y, z = (int(p) for p in parts[1:])
                    except ValueError:
                        continue
                    with lock:
                        t.append(ms / 1000.0)
                        v0.append(a0 * VREF / FULL_SCALE)
                        v1.append(a1 * VREF / FULL_SCALE)
                        ax.append(x / 1000.0)
                        ay.append(y / 1000.0)
                        az.append(z / 1000.0)
                    if csv_file:
                        csv_file.write(f"{ms},{a0},{a1},{a0 * VREF / FULL_SCALE:.4f},"
                                       f"{a1 * VREF / FULL_SCALE:.4f},{x},{y},{z}\n")
                else:
                    line = line.lstrip("> ").strip()
                    if line and not line.startswith("ok: stream"):
                        with lock:
                            replies.append(line)

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()
    time.sleep(0.2)
    send("stream on")

    fig = plt.figure(figsize=(13, 7))
    fig.canvas.manager.set_window_title("Nucleo F411RE - ADC y MPU6050")
    grid = fig.add_gridspec(2, 2, width_ratios=[2.2, 1], left=0.06, right=0.98,
                            bottom=0.17, top=0.95, hspace=0.18, wspace=0.12)
    ax_adc = fig.add_subplot(grid[0, 0])
    ax_acc = fig.add_subplot(grid[1, 0], sharex=ax_adc)
    ax_txt = fig.add_subplot(grid[:, 1])

    (line_v0,) = ax_adc.plot([], [], lw=1.5, label="PA0")
    (line_v1,) = ax_adc.plot([], [], lw=1.2, label="PA1")
    ax_adc.set_ylabel("ADC [V]")
    ax_adc.set_ylim(-0.1, VREF + 0.1)
    ax_adc.grid(True, alpha=0.3)
    ax_adc.legend(loc="upper left", ncol=2)

    (line_x,) = ax_acc.plot([], [], lw=1.2, label="X")
    (line_y,) = ax_acc.plot([], [], lw=1.2, label="Y")
    (line_z,) = ax_acc.plot([], [], lw=1.2, label="Z")
    ax_acc.set_ylabel("Aceleracion [g]")
    ax_acc.set_xlabel("Tiempo [s]")
    ax_acc.set_ylim(-2.1, 2.1)
    ax_acc.grid(True, alpha=0.3)
    ax_acc.legend(loc="upper left", ncol=3)

    ax_txt.set_axis_off()
    ax_txt.set_title("Respuestas de la placa", fontsize=10, loc="left")
    txt = ax_txt.text(0.0, 1.0, "", va="top", ha="left", family="monospace", fontsize=8.5,
                      transform=ax_txt.transAxes)

    def update(_frame):
        with lock:
            txt.set_text("\n".join(replies))
            if not t:
                return
            tt = list(t)
            line_v0.set_data(tt, list(v0))
            line_v1.set_data(tt, list(v1))
            line_x.set_data(tt, list(ax))
            line_y.set_data(tt, list(ay))
            line_z.set_data(tt, list(az))
            now = (v0[-1], v1[-1], ax[-1], ay[-1], az[-1])
        ax_acc.set_xlim(tt[0], max(tt[-1], tt[0] + 1.0))
        ax_adc.set_title(f"PA0 = {now[0]:.3f} V    PA1 = {now[1]:.3f} V", fontsize=10, loc="left")
        ax_acc.set_title(f"X = {now[2]:+.2f} g    Y = {now[3]:+.2f} g    Z = {now[4]:+.2f} g",
                         fontsize=10, loc="left")

    # Casilla de comandos: se escribe y se presiona Enter
    box = TextBox(fig.add_axes([0.13, 0.04, 0.33, 0.055]), "Comando ")

    def on_submit(text):
        if text.strip():
            with lock:
                replies.append("> " + text.strip())
            send(text)
        box.set_val("")

    box.on_submit(on_submit)

    b_clock = Button(fig.add_axes([0.50, 0.04, 0.12, 0.055]), "Modo hora")
    b_accel = Button(fig.add_axes([0.63, 0.04, 0.15, 0.055]), "Modo acelerometro")
    b_info = Button(fig.add_axes([0.79, 0.04, 0.08, 0.055]), "info")
    b_clock.on_clicked(lambda _e: on_submit("mode clock"))
    b_accel.on_clicked(lambda _e: on_submit("mode accel"))
    b_info.on_clicked(lambda _e: on_submit("info"))

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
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
