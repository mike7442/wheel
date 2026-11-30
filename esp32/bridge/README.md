# ESP32-S3 USB <-> UART bridge

Byte-for-byte bridge between a PC and the MM32 board. PlatformIO, Arduino
framework, native USB CDC (`esp32s3_native_usb`).

- **Device side:** UART1 RX = **GPIO16**, TX = **GPIO17**, 115200 8N1
- **PC side A:** native USB CDC (the socket wired to the chip)
- **PC side B:** UART0 (the CH343/CP2102 USB-UART socket, COM port of the
  converter)

Both PC sockets are bridged to UART1, so it does not matter which one is
plugged in. Writing to the native CDC port is a no-op when no host is attached.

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
