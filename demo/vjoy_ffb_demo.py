#!/usr/bin/env python3
"""Presentation build: wheel position + pedals -> vJoy, game FFB -> torque.

This file is self-contained: it does not need the vendor/ directory or any
other project file. Copy it together with run.bat and README.txt to the
presentation laptop.

What it needs on the laptop:
  - Python 3.11
  - pip install pyserial pyvjoyffb
  - vJoy 2.2.2.0 signed fork, device 1, axes X/Y/Z, Enable FFB
  - ESP32 bridge and MM32 already flashed (nothing to build on the laptop)

Run:
  python vjoy_ffb_demo.py                 # auto-detect COM port, 0.4 Nm
  python vjoy_ffb_demo.py --dry-run       # no motor, print only
  python vjoy_ffb_demo.py --port COM3     # force a port

Defaults are the known-good ones for this wheel:
  X = steering, Y = throttle, Z = brake, brake inverted, 0.4 Nm, 900 deg.
"""
import argparse
import struct
import sys
import threading
import time

# Windows consoles use cp866/cp1251/cp1252; port descriptions can contain
# characters the console cannot encode. Never crash on a print.
try:
    sys.stdout.reconfigure(errors="replace")
    sys.stderr.reconfigure(errors="replace")
except Exception:
    pass

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("pyserial is not installed. Run:")
    print("    python -m pip install pyserial pyvjoyffb")
    raise SystemExit(1)

try:
    import pyvjoy
except ImportError:
    print("pyvjoy is not installed. Run:")
    print("    python -m pip install pyserial pyvjoyffb")
    raise SystemExit(1)


# ---------------------------------------------------------------------------
# CANSimple over UART, the subset this demo needs.
# Frame: 0xA5 | node | cmd (bit 7 = request) | len | payload | CRC-16/XMODEM LE
# ---------------------------------------------------------------------------

START = 0xA5
CMD = dict(GET_VERSION=0x00, HEARTBEAT=0x01, ESTOP=0x02, GET_ERROR=0x03,
           RXSDO=0x04, TXSDO=0x05, SET_AXIS_STATE=0x07,
           GET_ENCODER_ESTIMATES=0x09, SET_CONTROLLER_MODE=0x0B,
           SET_INPUT_POS=0x0C, SET_INPUT_VEL=0x0D, SET_INPUT_TORQUE=0x0E,
           SET_LIMITS=0x0F, GET_IQ=0x14, GET_TEMPERATURE=0x15,
           REBOOT=0x16, GET_BUS_VOLTAGE_CURRENT=0x17, CLEAR_ERRORS=0x18,
           SET_ABSOLUTE_POSITION=0x19, GET_TORQUES=0x1C, GET_POWERS=0x1D)

AXIS_STATE = dict(IDLE=1, CLOSED_LOOP_CONTROL=8)
CONTROL_MODE = dict(VOLTAGE_CONTROL=0, TORQUE_CONTROL=1,
                    VELOCITY_CONTROL=2, POSITION_CONTROL=3)
INPUT_MODE = dict(INACTIVE=0, PASSTHROUGH=1, VEL_RAMP=2, POS_FILTER=3,
                  TRAP_TRAJ=5, TORQUE_RAMP=6)

ERRORS = {
    0x100: "DC_BUS_OVER_VOLTAGE", 0x200: "DC_BUS_UNDER_VOLTAGE",
    0x400: "DC_BUS_OVER_CURRENT", 0x8: "MISSING_ESTIMATE",
    0x20: "DRV_FAULT", 0x800: "DC_BUS_OVER_REGEN_CURRENT",
    0x1000: "CURRENT_LIMIT_VIOLATION", 0x4000: "INVERTER_OVER_TEMP",
    0x8000: "VELOCITY_LIMIT_VIOLATION", 0x1000000: "WATCHDOG_TIMER_EXPIRED",
    0x2000000: "ESTOP_REQUESTED", 0x4000000: "SPINOUT_DETECTED",
}


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(node, cmd, payload=b"", request=False):
    body = bytes([node, cmd | (0x80 if request else 0), len(payload)]) + payload
    return bytes([START]) + body + struct.pack("<H", crc16(body))


def parse(buf):
    out = []
    i = 0
    while i < len(buf):
        if buf[i] != START:
            i += 1
            continue
        if i + 4 > len(buf):
            break
        n = buf[i + 3]
        if n > 8:
            i += 1
            continue
        if i + 6 + n > len(buf):
            break
        body = buf[i + 1:i + 4 + n]
        if struct.unpack("<H", buf[i + 4 + n:i + 6 + n])[0] == crc16(body):
            out.append((body[0], body[1] & 0x7F, bytes(body[3:])))
            i += 6 + n
        else:
            i += 1
    return out, buf[i:]


class Bus:
    def __init__(self, port, baud=115200, timeout=0.05):
        self.s = serial.Serial(port, baud, timeout=0.002)
        self.timeout = timeout
        self.rx = b""

    def send(self, node, cmd, payload=b""):
        self.s.write(frame(node, CMD[cmd] if isinstance(cmd, str) else cmd, payload))

    def request(self, node, cmd, payload=b"", rtr=True):
        c = CMD[cmd] if isinstance(cmd, str) else cmd
        want = CMD["TXSDO"] if c == CMD["RXSDO"] else c
        self.s.reset_input_buffer()
        self.rx = b""
        self.s.write(frame(node, c, payload, request=rtr))
        t_end = time.time() + self.timeout
        while time.time() < t_end:
            self.rx += self.s.read(64)
            frames, self.rx = parse(self.rx)
            for got_node, got_cmd, data in frames:
                if got_node == node and got_cmd == want:
                    return data
        return None

    def heartbeat(self, node):
        d = self.request(node, "HEARTBEAT")
        if d is None:
            return None
        err, state, proc, done, charger = struct.unpack("<IBBBB", d[:8])
        return dict(errors=err,
                    error_names=[v for k, v in ERRORS.items() if err & k],
                    state=state, procedure_result=proc, trajectory_done=done,
                    charger_connected=charger & 1,
                    foot_sensors=(charger >> 1) & 3)

    def _ff(self, node, cmd):
        d = self.request(node, cmd)
        return None if d is None else struct.unpack("<ff", d)

    def get_encoder_estimates(self, node):
        return self._ff(node, "GET_ENCODER_ESTIMATES")

    def get_iq(self, node):
        return self._ff(node, "GET_IQ")

    def get_bus_voltage_current(self, node):
        return self._ff(node, "GET_BUS_VOLTAGE_CURRENT")

    def set_axis_state(self, node, state):
        self.send(node, "SET_AXIS_STATE", struct.pack("<I", state))

    def set_controller_mode(self, node, control, inp=1):
        self.send(node, "SET_CONTROLLER_MODE", struct.pack("<II", control, inp))

    def set_input_torque(self, node, torque):
        self.send(node, "SET_INPUT_TORQUE", struct.pack("<f", torque))


# ---------------------------------------------------------------------------
# Pedal frames from the ESP32: 0x5A 0x01 thr_lo thr_hi brk_lo brk_hi xor
# ---------------------------------------------------------------------------

PEDAL_START = 0x5A
PEDAL_TYPE = 0x01
PEDAL_RAW_MAX = 4095.0
AXES = {"X": 0x30, "Y": 0x31, "Z": 0x32, "RX": 0x33, "RY": 0x34, "RZ": 0x35}
AXIS_MAX = 32767
AXIS_MID = 16384
MAG_MAX = 10000.0


def clip(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def pedal_axis(raw, invert):
    v = clip(raw / PEDAL_RAW_MAX, 0.0, 1.0)
    if invert:
        v = 1.0 - v
    return int(round(v * AXIS_MAX))


class PedalBus(Bus):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pedals = (0, 0)
        self._pbuf = b""
        self.pedal_packets = 0

    def _feed(self, chunk):
        buf = self._pbuf + chunk
        i = 0
        n = len(buf)
        while i + 7 <= n:
            if buf[i] != PEDAL_START or buf[i + 1] != PEDAL_TYPE:
                i += 1
                continue
            body = buf[i:i + 6]
            chk = 0
            for b in body:
                chk ^= b
            if chk != buf[i + 6]:
                i += 1
                continue
            self.pedals = (body[2] | (body[3] << 8), body[4] | (body[5] << 8))
            self.pedal_packets += 1
            i += 7
        self._pbuf = buf[i:]

    def request(self, node, cmd, payload=b"", rtr=True):
        c = CMD[cmd] if isinstance(cmd, str) else cmd
        want = CMD["TXSDO"] if c == CMD["RXSDO"] else c
        self.s.reset_input_buffer()
        self.rx = b""
        self.s.write(frame(node, c, payload, request=rtr))
        t_end = time.time() + self.timeout
        while time.time() < t_end:
            chunk = self.s.read(64)
            if chunk:
                self._feed(chunk)
                self.rx += chunk
            frames, self.rx = parse(self.rx)
            for got_node, got_cmd, data in frames:
                if got_node == node and got_cmd == want:
                    return data
        return None

    def poll_pedals(self):
        n = self.s.in_waiting
        if n:
            self._feed(self.s.read(n))
        return self.pedals


class FFBState:
    def __init__(self, deadzone):
        self.lock = threading.Lock()
        self.mags = {}
        self.gain = 255
        self.deadzone = deadzone
        self.packets = 0
        self.last_type = None

    def callback(self, data, reptype):
        try:
            packetdict, ebi = pyvjoy.FFB_Effect_Manager.ffb_packet_to_dict(data, reptype)
        except Exception:
            return
        with self.lock:
            self.packets += 1
            self.last_type = reptype
            if reptype == 5:                       # set constant force
                c = packetdict.get("const")
                if c is not None:
                    self.mags[ebi] = int(c.get("Magnitude", 0))
            elif reptype == 10:                    # effect operation
                op = packetdict.get("effop", {}).get("EffectOp")
                if op == 3:                        # EFF_STOP
                    self.mags.pop(ebi, None)
            elif reptype == 11:                    # block free
                freed = packetdict.get("blkfree")
                if freed:
                    self.mags.pop(int(freed), None)
            elif reptype == 12:                    # device control
                ctrl = packetdict.get("ctrl")
                if ctrl in (2, 3, 4, 5):           # disable, stop all, reset, pause
                    self.mags.clear()
            elif reptype == 13:                    # device gain
                self.gain = int(packetdict.get("gain", 255))

    def raw(self):
        with self.lock:
            v = float(sum(self.mags.values())) * self.gain / 255.0
        return clip(v, -MAG_MAX, MAG_MAX)

    def normalized(self):
        m = self.raw()
        dz = self.deadzone
        if abs(m) <= dz:
            return 0.0
        s = (abs(m) - dz) / (MAG_MAX - dz)
        return -s if m < 0 else s


# ---------------------------------------------------------------------------
# Port picker: prefer the ESP32 native CDC or the CH343 converter.
# ---------------------------------------------------------------------------

def _port_score(p):
    text = ("%s %s" % (p.description or "", p.hwid or "")).upper()
    if "BTHENUM" in text or "BLUETOOTH" in text:
        return -1                                # never auto-pick Bluetooth
    if p.vid == 0x1A86 and p.pid == 0x55D3:      # CH343
        return 100
    if p.vid == 0x303A:                          # Espressif native USB
        return 90
    if "CH343" in text or "CH340" in text:
        return 80
    if "CP210" in text:
        return 70
    if "USB SERIAL" in text or "USB JTAG" in text:
        return 60
    return 0


def pick_port():
    ports = [p for p in list_ports.comports() if _port_score(p) >= 0]
    if not ports:
        print("No COM ports found. Connect the ESP32 and try again.")
        return None
    ports.sort(key=_port_score, reverse=True)
    if _port_score(ports[0]) >= 60:
        print("auto port: %s (%s)" % (ports[0].device, ports[0].description or ""))
        return ports[0].device
    print("Could not recognise the ESP32 automatically. COM ports:")
    for i, p in enumerate(ports, 1):
        print("  %d. %-8s %s" % (i, p.device, p.description or ""))
    try:
        return ports[int(input("Choose port number: ")) - 1].device
    except Exception:
        print("No port chosen.")
        return None


def main():
    ap = argparse.ArgumentParser(description="Wheel demo: vJoy X/Y/Z + FFB torque")
    ap.add_argument("--port", default="auto",
                    help="COMx or 'auto' (default: auto-detect ESP32)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--node", type=int, default=0)
    ap.add_argument("--boot-delay", type=float, default=4.0,
                    help="ESP32 restarts when the port is opened")
    ap.add_argument("--timeout", type=float, default=1.0)
    ap.add_argument("--device", type=int, default=1, help="vJoy device id")
    ap.add_argument("--axis", choices=sorted(AXES), default="X")
    ap.add_argument("--range-deg", type=float, default=900.0)
    ap.add_argument("--max-torque", type=float, default=0.4,
                    help="Nm at full magnitude")
    ap.add_argument("--ffb-deadzone", type=float, default=150.0)
    ap.add_argument("--ffb-smoothing", type=float, default=0.3)
    ap.add_argument("--invert-axis", action="store_true")
    ap.add_argument("--invert-torque", action="store_true")
    ap.add_argument("--throttle-axis", choices=sorted(AXES), default="Y")
    ap.add_argument("--brake-axis", choices=sorted(AXES), default="Z")
    ap.add_argument("--invert-throttle", action="store_true")
    ap.add_argument("--invert-brake", dest="invert_brake",
                    action="store_true", default=True,
                    help="this wheel's brake pot is wired backwards (default)")
    ap.add_argument("--no-invert-brake", dest="invert_brake",
                    action="store_false")
    ap.add_argument("--no-pedals", action="store_true")
    ap.add_argument("--max-bus-a", type=float, default=3.0)
    ap.add_argument("--max-iq-a", type=float, default=3.0)
    ap.add_argument("--dry-run", action="store_true",
                    help="do not arm or drive; print position and FFB")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="stop after this many seconds (0 = until Ctrl+C)")
    a = ap.parse_args()

    if a.range_deg <= 0:
        ap.error("--range-deg must be positive")
    if a.max_torque < 0:
        ap.error("--max-torque must be >= 0")

    if not hasattr(pyvjoy, "FFB_Effect_Manager"):
        print("Wrong pyvjoy package: no FFB support.")
        print("Run: python -m pip uninstall -y pyvjoy")
        print("     python -m pip install pyvjoyffb")
        return 1

    if a.port == "auto":
        a.port = pick_port()
        if not a.port:
            return 1

    try:
        joy = pyvjoy.VJoyDevice(a.device)
    except Exception as e:
        print("Cannot acquire vJoy device %d: %s" % (a.device, e))
        print("Close other scripts using vJoy and check vJoyConf.")
        return 1

    if not joy.ffb_supported():
        print("vJoy device %d has no FFB. Enable FFB in vJoyConf." % a.device)
        return 1

    ffb = FFBState(a.ffb_deadzone)
    joy.ffb_register_callback(ffb.callback)

    print("=== wheel demo ===")
    print("port %s, vJoy device %d, max torque %.2f Nm" %
          (a.port, a.device, a.max_torque))
    print("steering %s, throttle %s, brake %s%s" %
          (a.axis, a.throttle_axis, a.brake_axis,
           " (inverted)" if a.invert_brake else ""))
    print("Ctrl+C to stop. Start the game AFTER this script.")
    print("")

    try:
        bus = PedalBus(a.port, a.baud, timeout=a.timeout)
    except Exception as e:
        print("Cannot open %s: %s" % (a.port, e))
        others = [p for p in list_ports.comports() if _port_score(p) >= 0]
        if others:
            print("Ports that look like serial devices:")
            for p in others:
                print("  %-8s %s" % (p.device, p.description or ""))
        else:
            print("No COM ports found: is the ESP32 plugged in?")
        print("Then run: python vjoy_ffb_demo.py --port COMx")
        return 1

    bus.node = a.node
    armed = False
    smooth = 0.0
    axis_warned = False
    try:
        if a.boot_delay > 0:
            time.sleep(a.boot_delay)
        hb = bus.heartbeat(a.node)
        if hb is None:
            print("no answer: check wiring, power (E-stop), port and baud")
            return 1
        if hb["errors"]:
            print("board errors: %s" % hb["error_names"])
            return 1
        if hb["state"] == AXIS_STATE["CLOSED_LOOP_CONTROL"]:
            print("board is already armed: disarm first")
            return 1

        enc = bus.get_encoder_estimates(a.node)
        if enc is None:
            print("no encoder estimate")
            return 1
        centre = enc[0]
        half = a.range_deg / 720.0

        if not a.dry_run:
            bus.set_controller_mode(a.node, CONTROL_MODE["TORQUE_CONTROL"],
                                    INPUT_MODE["PASSTHROUGH"])
            time.sleep(0.15)
            bus.set_axis_state(a.node, AXIS_STATE["CLOSED_LOOP_CONTROL"])
            armed = True
            time.sleep(0.2)
            hb = bus.heartbeat(a.node)
            if hb is None or hb["errors"]:
                print("arm failed: %s" % (hb and hb["error_names"]))
                return 1
            print("armed, max torque %.2f Nm" % a.max_torque)

        print("centre %+.4f turns, range %.0f deg, dry-run %s" %
              (centre, a.range_deg, a.dry_run))
        print("pedals: %s" % ("off" if a.no_pedals else "on"))

        t0 = time.time()
        t_print = t0
        frames = 0
        thr_axis = brk_axis = 0
        while True:
            enc = bus.get_encoder_estimates(a.node)
            if enc is None:
                print("lost the board")
                break
            pos = enc[0]
            frac = (pos - centre) / half
            if a.invert_axis:
                frac = -frac
            axis = int(round(AXIS_MID + clip(frac, -1.0, 1.0) * AXIS_MID))
            joy.set_axis(AXES[a.axis], axis)

            if not a.no_pedals:
                thr_raw, brk_raw = bus.poll_pedals()
                thr_axis = pedal_axis(thr_raw, a.invert_throttle)
                brk_axis = pedal_axis(brk_raw, a.invert_brake)
                try:
                    joy.set_axis(AXES[a.throttle_axis], thr_axis)
                    joy.set_axis(AXES[a.brake_axis], brk_axis)
                except Exception:
                    if not axis_warned:
                        print("vJoy did not take axes %s/%s: enable them in vJoyConf"
                              % (a.throttle_axis, a.brake_axis))
                        axis_warned = True

            target = ffb.normalized()
            smooth += a.ffb_smoothing * (target - smooth)
            torque = smooth * a.max_torque
            if a.invert_torque:
                torque = -torque
            if armed:
                bus.set_input_torque(a.node, torque)
            frames += 1

            now = time.time()
            if now - t_print >= 1.0:
                iq = bus.get_iq(a.node)
                vc = bus.get_bus_voltage_current(a.node)
                hb = bus.heartbeat(a.node)
                print("pos %+.4f  axis %5d  thr %5d brk %5d  ffb %+6.3f  "
                      "tq %+.3f Nm  iq %s  bus %s  %.1f Hz"
                      % (pos, axis, thr_axis, brk_axis, smooth, torque,
                         "%.2f" % iq[1] if iq else "?",
                         "%.2f/%.2f" % vc if vc else "?",
                         frames / (now - t_print)))
                frames = 0
                t_print = now
                if hb is None:
                    print("lost the board")
                    break
                if hb["errors"]:
                    print("ABORT, errors: %s" % hb["error_names"])
                    break
                if iq and abs(iq[1]) > a.max_iq_a:
                    print("ABORT, |Iq| %.2f A" % iq[1])
                    break
                if vc and abs(vc[1]) > a.max_bus_a:
                    print("ABORT, bus %.2f A" % vc[1])
                    break

            if a.seconds and now - t0 >= a.seconds:
                break
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if armed:
            try:
                bus.set_input_torque(a.node, 0.0)
                time.sleep(0.05)
                bus.set_axis_state(a.node, AXIS_STATE["IDLE"])
            except Exception:
                pass
        try:
            joy.reset()
        except Exception:
            pass
        try:
            bus.s.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
