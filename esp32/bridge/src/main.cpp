#include <Arduino.h>

// Transparent bridge between a PC and the MM32 board.
//
//   PC link A: native USB CDC  (Serial)   -> the USB socket wired to the chip
//   PC link B: UART0           (Serial0)  -> the CH343/CP2102 USB-UART socket
//   Device   : UART1           (Serial1)  -> MM32, TX GPIO17 / RX GPIO16
//
// Both PC sockets are bridged to UART1, so the wheel works from whichever one
// is plugged in. Writing to the native CDC port is a no-op when no host is
// attached (USBCDC::write returns 0), so an empty native socket is harmless.
//
// The bridge is byte-for-byte and protocol-agnostic: the PC speaks CANSimple
// to the MM32, the bridge does not look inside.

#define EXT_UART_RX 16
#define EXT_UART_TX 17

HardwareSerial ExtSerial(1);

void setup() {
  Serial.begin(115200);                  // native USB CDC
  Serial0.begin(115200);                 // UART0: TX 43 / RX 44 -> CH343
  ExtSerial.begin(115200, SERIAL_8N1, EXT_UART_RX, EXT_UART_TX);

  if (Serial) {
    Serial.println("bridge: USB CDC + UART0 <-> UART1 (TX17/RX16)");
  }
}

void loop() {
  // PC -> MM32 (either socket)
  while (Serial.available() > 0) {
    ExtSerial.write((uint8_t)Serial.read());
  }
  while (Serial0.available() > 0) {
    ExtSerial.write((uint8_t)Serial0.read());
  }

  // MM32 -> PC (both sockets; the CDC write is skipped when unplugged)
  while (ExtSerial.available() > 0) {
    uint8_t c = (uint8_t)ExtSerial.read();
    Serial.write(c);
    Serial0.write(c);
  }
}
