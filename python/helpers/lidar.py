"""Reads a 2D lidar of Slamtec's RPLIDAR family (A1, A2, A3, C1, S1, S2)
through its USB serial adapter, and sends Robo-Sim one laser scan per turn.

    python lidar.py --list
    python lidar.py --port /dev/ttyUSB0 --model auto

It speaks the lidar's own serial protocol, with its standard scan, so it
needs only pyserial (pip install pyserial).

On its output, each message is one line of JSON with a "kind":
    ports  the serial ports of this computer, for --list
    info   what it found, and how the lidar turns, in plain words
    scan   one turn: angle_min, angle_increment, range_min and range_max
           in radians and metres, and ranges, counter-clockwise seen from
           above, where null was not measured
What goes wrong goes to the error output. A line {"stop": true} on its
input, or the input ending, stops it.
"""

import argparse
import json
import math
import sys
import threading
import time

SYNC = 0xA5
STOP = 0x25
RESET = 0x40
SCAN = 0x20
GET_INFO = 0x50
GET_HEALTH = 0x52
MOTOR_PWM = 0xF0
NODE = 5
# Rays per turn: one every half degree.
BINS = 720
# The lidar's chip on the USB adapter: Silicon Labs CP210x, or WCH CH340.
ADAPTERS = {0x10C4, 0x1A86}

# The speed each model talks at, and how far it sees, in metres.
MODELS = {
    "a1": (115200, 12.0),
    "a2": (115200, 16.0),
    "a3": (256000, 25.0),
    "c1": (460800, 12.0),
    "s1": (256000, 40.0),
    "s2": (1000000, 30.0),
}
# The model, by the upper half of the model number that the lidar tells.
FAMILIES = {1: "a1", 2: "a2", 3: "a3", 4: "c1", 6: "s1", 7: "s2"}

lock = threading.Lock()
stopping = threading.Event()


def send(message):
    with lock:
        sys.stdout.write(json.dumps(message) + "\n")
        sys.stdout.flush()


def fail(text):
    print(text, file=sys.stderr, flush=True)
    sys.exit(1)


def listen_for_stop():
    """Stops when asked, or when the app goes away."""
    for line in sys.stdin:
        try:
            if json.loads(line).get("stop"):
                break
        except (ValueError, AttributeError):
            continue
    stopping.set()


def list_ports():
    from serial.tools import list_ports as ports

    found = []
    for p in ports.comports():
        likely = p.vid in ADAPTERS
        about = p.description or ""
        if p.description == "n/a":
            about = ""
        found.append({"device": p.device, "about": about, "likely": likely})
    found.sort(key=lambda p: (not p["likely"], p["device"]))
    send({"kind": "ports", "ports": found})


def command(port, cmd, payload=b""):
    if payload:
        body = bytes([SYNC, cmd, len(payload)]) + payload
        check = 0
        for b in body:
            check ^= b
        port.write(body + bytes([check]))
    else:
        port.write(bytes([SYNC, cmd]))
    port.flush()


def descriptor(port, wait):
    """The answer's descriptor: how long the answer is, and its type. None
    if none came in `wait` seconds."""
    deadline = time.monotonic() + wait
    while time.monotonic() < deadline:
        if port.read(1) != b"\xa5":
            continue
        rest = port.read(6)
        if len(rest) == 6 and rest[0] == 0x5A:
            size = int.from_bytes(rest[1:5], "little") & 0x3FFFFFFF
            return size, rest[5]
    return None


def quiet(port):
    """Stops a scan that may still run, and forgets what it sent."""
    command(port, STOP)
    time.sleep(0.05)
    port.reset_input_buffer()


def ask_info(port):
    """The model number and firmware, or None if nothing answers."""
    quiet(port)
    command(port, GET_INFO)
    head = descriptor(port, 1.0)
    if head is None or head[1] != 0x04:
        return None
    info = port.read(20)
    if len(info) < 20:
        return None
    return info[0], "%d.%02d" % (info[2], info[1])


def health(port):
    """0 is good, 1 a warning and 2 an error. None if it did not answer."""
    quiet(port)
    command(port, GET_HEALTH)
    head = descriptor(port, 1.0)
    if head is None or head[1] != 0x06:
        return None
    answer = port.read(3)
    return answer[0] if len(answer) == 3 else None


def parse_nodes(buffer):
    """The measurements in `buffer`, and the bytes left over. Each is
    (starts a new turn, quality, angle in degrees, distance in mm). Bytes
    that do not fit a measurement are skipped, to find the next one."""
    nodes = []
    i = 0
    while len(buffer) - i >= NODE:
        b0, b1, b2, b3, b4 = buffer[i : i + NODE]
        start = b0 & 1
        not_start = (b0 >> 1) & 1
        if start == not_start or not (b1 & 1):
            i += 1
            continue
        angle = ((b1 >> 1) | (b2 << 7)) / 64.0
        distance = (b3 | (b4 << 8)) / 4.0
        nodes.append((bool(start), b0 >> 2, angle, distance))
        i += NODE
    return nodes, buffer[i:]


class Turn:
    """Puts the measurements of one turn into rays every half degree."""

    def __init__(self):
        self.ranges = [None] * BINS
        self.count = 0

    def add(self, angle, distance):
        if distance <= 0:
            return
        # The lidar counts clockwise; ROS and Robo-Sim count the other way.
        theta = -math.radians(angle)
        step = 2 * math.pi / BINS
        # The nearest ray: int() would round half of them the other way.
        i = math.floor((theta + math.pi) / step + 0.5) % BINS
        metres = distance / 1000.0
        old = self.ranges[i]
        if old is None or metres < old:
            self.ranges[i] = metres
        self.count += 1


def scan_message(turn, t, range_max, period):
    ranges = [None if r is None else round(r, 3) for r in turn.ranges]
    return {
        "kind": "scan",
        "t": t,
        "angle_min": -math.pi,
        "angle_increment": 2 * math.pi / BINS,
        "range_min": 0.15,
        "range_max": range_max,
        "scan_time": period,
        "ranges": ranges,
    }


def open_port(device, baud):
    import serial

    port = serial.Serial()
    port.port = device
    port.baudrate = baud
    port.timeout = 0.2
    # Many adapters turn the motor of an A1 off while DTR is set.
    port.dtr = False
    port.open()
    port.dtr = False
    return port


def find(device, model):
    """Opens the lidar at its speed: the model's, or each one in turn.
    Returns the port, the model's name and its firmware."""
    import serial

    if model in MODELS:
        bauds = [MODELS[model][0]]
    else:
        bauds = sorted({b for b, _ in MODELS.values()})
    for baud in bauds:
        try:
            port = open_port(device, baud)
        except serial.SerialException as e:
            fail(
                "Cannot open %s: %s. Is the lidar plugged in, and is no other "
                "program using it? On Linux, your user may need to be in the "
                "dialout group." % (device, e)
            )
        try:
            info = ask_info(port)
        except serial.SerialException as e:
            port.close()
            fail("The lidar on %s stopped answering: %s" % (device, e))
        if info is not None:
            number, firmware = info
            name = FAMILIES.get(number >> 4, model if model in MODELS else "a1")
            return port, name, firmware, baud
        port.close()
    fail(
        "No RPLIDAR answered on %s. Check the cable, choose the lidar's model, "
        "or try another port." % device
    )


def start_motor(port, name):
    port.dtr = False
    if name in ("a2", "a3"):
        command(port, MOTOR_PWM, (660).to_bytes(2, "little"))
    # The motor needs a moment to reach its speed.
    time.sleep(1.0)


def stop_motor(port, name):
    try:
        command(port, STOP)
        if name in ("a2", "a3"):
            command(port, MOTOR_PWM, (0).to_bytes(2, "little"))
        port.dtr = True
    except Exception:
        pass


def run(device, model):
    import serial

    port, name, firmware, baud = find(device, model)
    range_max = MODELS[name][1]
    state = health(port)
    if state == 2:
        command(port, RESET)
        time.sleep(2.0)
        port.reset_input_buffer()
    start_motor(port, name)
    quiet(port)
    command(port, SCAN)
    head = descriptor(port, 2.0)
    if head is None or head[1] != 0x81:
        stop_motor(port, name)
        fail("The lidar did not start to scan. Unplug it, plug it in again, and retry.")
    send({
        "kind": "info",
        "text": "Found an RPLIDAR %s, firmware %s, on %s at %d baud. It starts to measure."
        % (name.upper(), firmware, device, baud),
    })
    t0 = time.monotonic()
    turn = Turn()
    buffer = b""
    last_turn = None
    told = t0
    turns = 0
    try:
        while not stopping.is_set():
            data = port.read(NODE * 100)
            if not data:
                continue
            nodes, buffer = parse_nodes(buffer + data)
            for start, quality, angle, distance in nodes:
                if start and turn.count > 0:
                    now = time.monotonic()
                    period = 0.0 if last_turn is None else now - last_turn
                    # The first turn is cut off, and a turn of a few points
                    # is noise.
                    if last_turn is not None and turn.count >= 30:
                        send(scan_message(turn, now - t0, range_max, period))
                        turns += 1
                    last_turn = now
                    turn = Turn()
                if quality > 0:
                    turn.add(angle, distance)
                else:
                    turn.count += 1
            now = time.monotonic()
            if now - told >= 3.0 and turns:
                rate = turns / (now - told)
                send({
                    "kind": "info",
                    "text": "RPLIDAR %s: %.1f turns per second." % (name.upper(), rate),
                })
                told, turns = now, 0
    except serial.SerialException as e:
        fail("The lidar stopped answering: %s. Is it still plugged in?" % e)
    finally:
        stop_motor(port, name)
        port.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--list", action="store_true", help="list the serial ports")
    parser.add_argument("--port", help="such as /dev/ttyUSB0 or COM3")
    parser.add_argument("--model", default="auto", help="a1, a2, a3, c1, s1, s2 or auto")
    args = parser.parse_args()
    try:
        import serial  # noqa: F401
    except ImportError:
        fail("pyserial is missing: install it with: pip install pyserial")
    if args.list:
        list_ports()
        return
    if not args.port:
        fail("Choose the lidar's port first.")
    threading.Thread(target=listen_for_stop, daemon=True).start()
    run(args.port, args.model.lower())


if __name__ == "__main__":
    main()
