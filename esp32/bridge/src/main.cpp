#include <Arduino.h>

// Transparent bridge between a PC and the MM32 board, plus two pedal inputs.
//
//   PC link A: native USB CDC  (Serial)   -> the USB socket wired to the chip
//   PC link B: UART0           (Serial0)  -> the CH343/CP2102 USB-UART socket
//   Device   : UART1           (Serial1)  -> MM32, TX GPIO17 / RX GPIO16
//              On the DevKitC-1 headers these are the pins printed 16 and 17,
//              not the pins labelled TX/RX (those are GPIO43/44, UART0/CH343).
//
// Both PC sockets are bridged to UART1, so the wheel works from whichever one
// is plugged in. Writing to the native CDC port is a no-op when no host is
// attached (USBCDC::write returns 0), so an empty native socket is harmless.
//
// Pedals: two potentiometers on GPIO4 (throttle) and GPIO5 (brake), wipers to
// the pins, ends to 3V3 and GND. Every 10 ms the ESP32 sends a 7-byte frame to
// the PC only (never to the MM32):
//
//   0x5A | 0x01 | thr_lo | thr_hi | brk_lo | brk_hi | xor
//
// 0x5A cannot be confused with the CANSimple start byte 0xA5, so both streams
// share one wire. The frame is sent only when the MM32 link has been silent for
// a couple of milliseconds, so it never lands inside a CANSimple reply.

#ifndef EXT_UART_RX
#define EXT_UART_RX 16
#endif
#ifndef EXT_UART_TX
#define EXT_UART_TX 17
#endif

#define PEDAL_THROTTLE_PIN 4
#define PEDAL_BRAKE_PIN    5
#define PEDAL_START        0x5A
#define PEDAL_TYPE         0x01
#define PEDAL_PERIOD_MS    10
#define EXT_IDLE_MS        2

HardwareSerial ExtSerial(1);

static uint32_t last_ext_rx_ms = 0;
static uint32_t last_pedal_ms = 0;

static uint16_t read_pedal(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(pin);
  }
  return (uint16_t)(sum / 8);
}

static void send_pedals(uint16_t thr, uint16_t brk) {
  uint8_t f[7] = {
    PEDAL_START, PEDAL_TYPE,
    (uint8_t)(thr & 0xFF), (uint8_t)(thr >> 8),
    (uint8_t)(brk & 0xFF), (uint8_t)(brk >> 8),
    0
  };
  uint8_t chk = 0;
  for (int i = 0; i < 6; i++) {
    chk ^= f[i];
  }
  f[6] = chk;
  Serial.write(f, sizeof(f));    // native USB CDC
  Serial0.write(f, sizeof(f));   // CH343 / UART0
}

void setup() {
  analogReadResolution(12);
  analogSetPinAttenuation(PEDAL_THROTTLE_PIN, ADC_11db);
  analogSetPinAttenuation(PEDAL_BRAKE_PIN, ADC_11db);

  Serial.begin(115200);                  // native USB CDC
  Serial0.begin(115200);                 // UART0: TX 43 / RX 44 -> CH343
  ExtSerial.begin(115200, SERIAL_8N1, EXT_UART_RX, EXT_UART_TX);

  if (Serial) {
    Serial.println("bridge: USB CDC + UART0 <-> UART1 (TX17/RX16); pedals on 4/5");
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
    last_ext_rx_ms = millis();
  }

  // Pedals -> PC, only between CANSimple bursts
  uint32_t now = millis();
  if (now - last_ext_rx_ms >= EXT_IDLE_MS && now - last_pedal_ms >= PEDAL_PERIOD_MS) {
    last_pedal_ms = now;
    send_pedals(read_pedal(PEDAL_THROTTLE_PIN), read_pedal(PEDAL_BRAKE_PIN));
  }
}
