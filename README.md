# Dual LCD control

Two Arduino Megas, one per LCD, both driven from one Python GUI over USB.

```
firmware/spi_lcd1/spi_lcd1.ino   -> Mega #1 = LCD1 (3.5" SPI LCD, reports "SPI1")
firmware/spi_lcd2/spi_lcd2.ino   -> Mega #2 = LCD2 (3.5" SPI LCD, reports "SPI2")
                                    both need "GFX Library for Arduino" (Moon On Our Nation)
                                    INVERT_GRAY 1 near the top swaps black/white on that LCD
firmware/old/                    older single-board versions (huga_lcd, spi_lcd), not used by the GUI
host/lcd_gui.py                  GUI
host/lcd_protocol.py             serial protocol (LcdLink), usable from your own scripts
host/render.py                   MNIST / font digit / pinhole / ring / file loaders
host/lcd_sim.py                  fake boards ("SIM:SPI1", "SIM:SPI2") for testing without hardware
host/lcd_test.py                 command-line bring-up test for one board
```

## 1. Upload the firmware (once per board)

Firmware stays in the Mega's flash memory, so this is only needed again if the `.ino` changes.

1. Plug in **one** Mega. In the Arduino IDE open `firmware/spi_lcd1/spi_lcd1.ino`,
   pick *Board: Arduino Mega 2560* and its port, then Upload.
2. Unplug it, plug in the other Mega, open `firmware/spi_lcd2/spi_lcd2.ino`, then Upload.
   (If a screen stays blank, set `CONTROLLER_ST7796 0` to try the ILI9488 driver.)
3. **Close the Serial Monitor** before running the GUI, because only one program can use
   a port at a time.

(Old HUGA firmware only: if the HUGA misbehaves, set `#define FAST_BUS 0` in
`firmware/old/huga_lcd/huga_lcd.ino` to switch back to the original, slower `digitalWrite` bus code.)

## 2. Python setup

Use the Anaconda Python, which already has numpy, Pillow and Tk. Add pyserial:

```
pip install pyserial
```

## 3. Run

```
cd host
python lcd_gui.py          # run from a terminal, not inside Spyder
```

* **Auto-detect boards** opens every USB serial port, asks each board what it is
  (`PING` -> `PONG,SPI1,2`), and connects SPI1 to LCD1 and SPI2 to LCD2.
* Build the **IMAGE** and the **FILTER** on the left; *Show on* picks the LCD for each.
  Choosing an LCD that's already taken swaps the two; **⇄ Swap LCDs** does the same.
* Drag on a preview (or type X/Y/Scale) to position the 28×28 image; *Centre* centres it.
* **Send BOTH** draws both LCDs at the same time and logs when both have finished.
  *Auto-send on change* pushes edits automatically.

Bring-up test for a single board, before using the GUI:

```
python lcd_test.py /dev/cu.usbmodemXXXX     # or SIM:SPI1
```

## Protocol v5 (both boards)

| Packet | Bytes | Effect |
|---|---|---|
| `MN` | id:u16 x:u16 y:u16 scale:u8 + 784 px | original v1 image; zero pixels not drawn |
| `IM` | id:u16 x:u16 y:u16 scale:u8 flags:u8 bg:u8 + 784 px | image; flags bit0 = draw zeros; bg = erase colour |
| `IS` | id:u16 x:u16 y:u16 side:u16 flags:u8 bg:u8 + 784 px | like `IM` but drawn side×side px, so any scale (3.5 → 98 px); used by the GUI |
| `FL` | id:u16 gray:u8 | fill the whole screen |
| `ST` | id:u16 dir:u8 width:u16 gap:u16 on:u8 off:u8 | whole-screen stripes: `width` px of `on`, `gap` px of `off`, repeating; dir 0 = horizontal, 1 = vertical (v4) |
| `CK` | id:u16 size:u16 on:u8 off:u8 | whole-screen checkerboard of size×size px squares, `on` at top-left (v5) |
| `PING\n` | text | `PONG,<SPI1 or SPI2>,5` |
| `NEXT,<id>\n` | text | `NEXT_OK,<id>` (keeps the old pinhole script working) |

Replies: `ARDUINO_READY`, `DISPLAYED,<id>`, `ERROR,<reason>[,<id>]`. The board accepts the
next packet as soon as `DISPLAYED` is printed. A packet that stops arriving for 300 ms is
dropped with `ERROR,TIMEOUT`.
