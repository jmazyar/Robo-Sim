"""Switches a Universal Robots controller on, or reads where its tool is."""
import socket
import struct
import sys
import time


def power_on():
    for _ in range(60):
        try:
            s = socket.create_connection(("localhost", 29999), 5)
            break
        except OSError:
            time.sleep(2)
    f = s.makefile("rw")
    f.readline()

    def ask(command):
        f.write(command + "\n")
        f.flush()
        return f.readline().strip()

    for _ in range(60):
        mode = ask("robotmode")
        if mode.endswith("RUNNING"):
            return
        ask("brake release" if mode.endswith("IDLE") else "power on")
        time.sleep(2)
    sys.exit(f"the controller does not start: {mode}")


def tool():
    """The tool position that the controller computes, in metres."""
    s = socket.create_connection(("localhost", 30004), 5)

    def ask(kind, data):
        s.sendall(struct.pack(">HB", len(data) + 3, kind) + data)

    def read(kind):
        while True:
            head = s.recv(3, socket.MSG_WAITALL)
            size, got = struct.unpack(">HB", head)
            data = s.recv(size - 3, socket.MSG_WAITALL) if size > 3 else b""
            if got == kind:
                return data

    ask(ord("V"), struct.pack(">H", 2))
    read(ord("V"))
    ask(ord("O"), struct.pack(">d", 10) + b"actual_TCP_pose")
    read(ord("O"))
    ask(ord("S"), b"")
    return struct.unpack(">3d", read(ord("U"))[1:25])


if sys.argv[1] == "on":
    power_on()
else:
    want = [float(v) for v in sys.argv[2].split(",")]
    x, y, z = tool()
    # The controller's x and y axes point the other way than the model's.
    at = (-x, -y, z)
    off = sum((a - b) ** 2 for a, b in zip(at, want)) ** 0.5
    print(f"The controller says the tool is at {at[0]:.4f} {at[1]:.4f} {at[2]:.4f}, {off * 1000:.1f} mm off")
    sys.exit(off > 0.005)
