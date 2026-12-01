#!/usr/bin/env python3
"""
sync_time.py - Pone en hora la Nucleo con la fecha y hora del PC.

Manda "date DD/MM/AA" y "time HH:MM:SS" por el puerto serie. Si el Tiny RTC
contesta, la hora queda en el RTC; si no, en el reloj del micro.

Uso (con CoolTerm CERRADO o desconectado):
    python3 sync_time.py                 # /dev/ttyACM0
    python3 sync_time.py /dev/ttyACM1

Autor: Valentina Lopera Urrego
"""

import datetime
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"

with serial.Serial(port, 115200, timeout=0.5) as ser:
    now = datetime.datetime.now()
    # Se espera al cambio de segundo para que la hora quede lo mas exacta posible
    time.sleep(1.0 - now.microsecond / 1e6)
    now = datetime.datetime.now()
    ser.write(f"date {now:%d/%m/%y}\r".encode())
    time.sleep(0.2)
    ser.write(f"time {now:%H:%M:%S}\r".encode())
    time.sleep(0.3)
    print(ser.read(400).decode(errors="ignore").replace("> ", "").strip())
