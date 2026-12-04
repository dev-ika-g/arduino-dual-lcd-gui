#!/usr/bin/env python3
"""Bring-up test for ONE LCD board (no GUI).

    python lcd_test.py /dev/cu.usbmodem1101
    python lcd_test.py SIM:SPI1

Fills black, white, black, then shows a font digit in the four corners
and the centre, printing how long each step took.
"""
import sys
import time

import render
from lcd_protocol import IMG, LCD_H, LCD_W, LcdLink


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with LcdLink(sys.argv[1], log=print) as lcd:
        print(f"Connected: {lcd.board} firmware v{lcd.version}")
        for gray in (0, 255, 0):
            print(f"fill {gray:3d}: {lcd.fill(gray):.2f} s")
            time.sleep(0.5)
        digit = render.font_digit(7, render.default_font_name())
        s = 4
        side = IMG * s
        spots = {"top-left": (0, 0), "top-right": (LCD_W - side, 0),
                 "bottom-left": (0, LCD_H - side), "bottom-right": (LCD_W - side, LCD_H - side),
                 "centre": ((LCD_W - side) // 2, (LCD_H - side) // 2)}
        for name, (x, y) in spots.items():
            t = lcd.show_image(digit, x, y, s)
            print(f"digit {name:12s} ({x},{y}): {t:.2f} s   <- check it appears there")
            time.sleep(1.0)
    print("Done.")


if __name__ == "__main__":
    main()
