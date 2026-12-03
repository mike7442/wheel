# ESP32-S3 USB <-> UART bridge

Byte-for-byte bridge between a PC and the MM32 board. PlatformIO, Arduino
framework, native USB CDC (`esp32s3_native_usb`).

- **Device side:** UART1 RX = **GPIO16**, TX = **GPIO17**, 115200 8N1
- **PC side A:** native USB CDC (the socket wired to the chip)
- **PC side B:** UART0 (the CH343/CP2102 USB-UART socket, COM port of the
  converter)

Both PC sockets are bridged to UART1, so it does not matter which one is
plugged in. Writing to the native CDC port is a no-op when no host is attached.

## Wiring to the MM32

| ESP32-S3 | Direction | MM32 |
|---|---|---|
| **GPIO17** (UART1 TX) | → | **PB4** (RX) |
| **GPIO16** (UART1 RX) | ← | **PB6** (TX) |
| **GND** | — | **GND** |

On the DevKitC-1 headers the pins are printed as plain numbers: **16** and
**17**, right after `15`, on the side with `3V3` / `RST`.

> The pins labelled `TX` / `RX` on the other edge are **GPIO43/GPIO44 (UART0)**
> and belong to the CH343 converter socket. Wiring the MM32 there gives a live
> bridge and a silent board.

Different S3 board without 16/17 on the headers? Override the pins without
editing the source: add two flags to `build_flags` in `platformio.ini` and
re-upload the bridge.

```ini
build_flags =
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
    -DEXT_UART_RX=8
    -DEXT_UART_TX=9
```

The pin check without the MM32 is a jumper `17 <-> 16` plus
`serial_probe.py --send ping`.

## Pedals

Two potentiometers, wipers on **GPIO4** (throttle) and **GPIO5** (brake), ends
to **3V3** and **GND**. The ESP32 reads them 12-bit and sends a 7-byte frame to
the PC every 10 ms:

```
0x5A | 0x01 | thr_lo | thr_hi | brk_lo | brk_hi | xor
```

- `0x5A` is not the CANSimple start byte `0xA5`, so both streams share one wire.
- The frame goes to the PC only, never to the MM32.
- It is sent only after the MM32 link has been idle for 2 ms, so it cannot split
  a CANSimple reply.
- `scripts/vjoy_ffb.py` parses it and maps 0..4095 to vJoy Y (throttle) and Z
  (brake), 0..32767.

If the pedal axis sits at maximum when released, add `--invert-throttle` or
`--invert-brake`. To check without the game, run the script with `--dry-run`:
it prints the mapped `thr`/`brk` values once a second.

```powershell
pio run -t upload --upload-port COM3    # COM3 = the converter socket
pio run -t upload                        # or let PlatformIO pick
pio device monitor
```

Notes:

- Opening either COM port resets the chip (DTR/RTS). Wait ~2 s before the first
  byte; the scripts do that with `--boot-delay`.
- On the converter socket the ESP32 ROM prints its boot log at 115200 before
  the app starts. The protocol parser skips anything that is not a valid frame,
  so this is harmless.
- The converter socket is a real UART: no CDC reconnect quirks, and it can go
  faster than 115200 later if the latency work needs it.

It is deliberately dumb: the PC speaks CANSimple to the MM32 through it. It
will be replaced by a composite CDC + HID device when the wheel position has
to reach the game as an axis; this copy is the known-good fallback.
