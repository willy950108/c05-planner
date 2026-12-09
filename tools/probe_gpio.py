#!/usr/bin/env python3
"""Find out which GPIO a (possibly already wired) button is on.
Lists lines already claimed, then watches every free GPIO with pull-up for
20 s: press the button a few times and the pin that toggles is printed.
Run on the Pi host:  python3 probe_gpio.py"""
import subprocess
import time

try:
    print(subprocess.run(["gpioinfo"], capture_output=True, text=True).stdout[:4000])
except FileNotFoundError:
    print("(gpioinfo not installed: sudo apt install gpiod)")

from gpiozero import Button
from gpiozero.exc import GPIOZeroError

SKIP = {0, 1, 2, 3, 14, 15, 17, 22, 23, 27}   # I2C/EEPROM/UART + IR sensors
btns = {}
for pin in range(2, 28):
    if pin in SKIP:
        continue
    try:
        btns[pin] = Button(pin, pull_up=True, bounce_time=0.02)
    except GPIOZeroError as e:
        print("GPIO%d busy: %s" % (pin, e))
print("watching", sorted(btns), "for 20 s - press the button now")
last = {p: b.is_pressed for p, b in btns.items()}
for p, v in last.items():
    if v:
        print("GPIO%d already reads pressed (shorted to GND?)" % p)
t0 = time.time()
while time.time() - t0 < 20:
    for p, b in btns.items():
        v = b.is_pressed
        if v != last[p]:
            print("%.1fs GPIO%d %s" % (time.time() - t0, p, "PRESSED" if v else "released"))
            last[p] = v
    time.sleep(0.005)
