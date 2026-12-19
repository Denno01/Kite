#!/usr/bin/env python3
"""
Kite AI-side example client (Python 3, standard library only).

It plays the role of the AI service on the field laptop:
  * sends a heartbeat at 5 Hz (as "ai"),
  * optionally requests takeoff and Shot mode with separate operator credentials,
  * streams an ORBIT objective around a point at 10 Hz (as "ai"),
  * prints telemetry, verdicts and events coming back from the drone.

Run the 3D sandbox with the external-AI bridge first:
    dotnet run --project src/Kite.Sandbox -- --external-ai
then take off in the sandbox (T), select SHOT (3) and request external objectives (F5).
Finally:
    python tools/python/kite_client.py --orbit-centre 60 40 --radius 20 --height 15

Protocol: docs/PROTOCOL.md. Frames: NED metres relative to home (x north, y east, z DOWN), radians.
"""
import argparse
import base64
import hashlib
import hmac
import json
import math
import socket
import time


class KiteLink:
    def __init__(self, drone_host="127.0.0.1", drone_port=14550, local_port=14551, key_hex=None, operator_key_hex=None):
        self.addr = (socket.gethostbyname(drone_host), drone_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1" if self.addr[0].startswith("127.") else "0.0.0.0", local_port))
        self.sock.setblocking(False)
        self.key = bytes.fromhex(key_hex) if key_hex else None
        self.operator_key = bytes.fromhex(operator_key_hex) if operator_key_hex else None
        if self.operator_key and (not self.key or self.operator_key == self.key):
            raise ValueError("use distinct AI and operator keys")
        if not self.key and not self.addr[0].startswith("127."):
            raise ValueError("remote simulation requires --key")
        self.seq = {"operator": 0, "ai": 0}
        self.t0 = time.monotonic()

    def _send(self, msg_type, src, body, ttl):
        self.seq[src] += 1
        envelope = {"v": 1, "type": msg_type, "src": src, "seq": self.seq[src],
                    "t": round(time.monotonic() - self.t0, 4), "ttl": ttl, "body": body}
        data = json.dumps(envelope, separators=(",", ":"), allow_nan=False).encode("utf-8")
        key = self.operator_key if src == "operator" else self.key
        if src == "operator" and not key:
            raise ValueError("operator commands require --operator-key")
        if key:
            mac = hmac.new(key, data, hashlib.sha256).digest()
            data = data + b"\n" + base64.b64encode(mac)
        self.sock.sendto(data, self.addr)

    def heartbeat(self):
        self._send("heartbeat", "ai", {}, 1.0)

    def command(self, command_type, param=0.0, src="operator"):
        self._send("command", src, {"type": command_type, "param": param}, 1.0)

    def objective(self, body, ttl=0.5):
        self._send("objective", "ai", body, ttl)

    def receive(self):
        """Returns a list of decoded messages from the drone (telemetry / verdict / event)."""
        out = []
        while True:
            try:
                data, peer = self.sock.recvfrom(65535)
                if peer != self.addr:
                    continue
            except BlockingIOError:
                return out
            except ConnectionResetError:
                continue
            if self.key:
                payload, _, mac_b64 = data.rpartition(b"\n")
                expected = hmac.new(self.key, payload, hashlib.sha256).digest()
                if not hmac.compare_digest(base64.b64encode(expected), mac_b64):
                    print("!! dropped datagram with a bad MAC")
                    continue
                data = payload
            try:
                message = json.loads(data)
            except (ValueError, UnicodeDecodeError):
                continue
            if isinstance(message, dict) and isinstance(message.get("body"), dict):
                out.append(message)


def orbit_objective(centre_n, centre_e, radius, height, angle, angular_speed):
    """Objective for a point on a circle around (centre_n, centre_e), camera aimed at the centre."""
    n = centre_n + radius * math.cos(angle)
    e = centre_e + radius * math.sin(angle)
    vn = -radius * angular_speed * math.sin(angle)
    ve = radius * angular_speed * math.cos(angle)
    centre = [centre_n, centre_e, -1.0]
    return {
        "position": [n, e, -height],          # NED: z is DOWN, so altitude 15 m is z = -15
        "velocity": [vn, ve, 0.0],            # feed-forward of the moving target point
        "heading": {"mode": "LookAt", "lookAt": centre},
        "gimbal": {"mode": "LookAt", "lookAt": centre, "frameOffsetX": 0.0, "frameOffsetY": 0.0},
        "subjectPosition": [centre_n, centre_e, 0.0],
        "speedLimit": 8.0,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=14550)
    ap.add_argument("--local-port", type=int, default=14551)
    ap.add_argument("--key", help="hex HMAC key (must match the drone)")
    ap.add_argument("--operator-key", help="separate hex key for an authorized operator")
    ap.add_argument("--takeoff", action="store_true", help="send a Takeoff command first (vehicle must be armed by the pilot)")
    ap.add_argument("--orbit-centre", nargs=2, type=float, default=[60.0, 40.0], metavar=("N", "E"))
    ap.add_argument("--radius", type=float, default=20.0)
    ap.add_argument("--height", type=float, default=15.0)
    ap.add_argument("--deg-per-s", type=float, default=10.0)
    ap.add_argument("--duration", type=float, default=120.0)
    args = ap.parse_args()

    if args.takeoff and not args.operator_key:
        ap.error("--takeoff requires --key and --operator-key")
    link = KiteLink(args.drone, args.port, args.local_port, args.key, args.operator_key)
    w = math.radians(args.deg_per_s)
    angle = 0.0
    started_shot = False
    last_hb = last_obj = 0.0
    t_start = time.monotonic()
    mode = "?"  # enum values arrive in camelCase on the wire ("hold", "shot"); compare case-insensitively
    print("Kite client running. Ctrl+C to stop.")
    if args.takeoff:
        link.heartbeat()
        link.command("Takeoff", args.height)
    try:
        while time.monotonic() - t_start < args.duration:
            now = time.monotonic()
            if now - last_hb >= 0.2:
                link.heartbeat()
                last_hb = now
            if link.operator_key and mode.lower() == "hold" and not started_shot:
                link.command("StartShot")
                started_shot = True
            if mode.lower() == "shot" and now - last_obj >= 0.1:
                angle += w * (now - last_obj if last_obj else 0.1)
                link.objective(orbit_objective(*args.orbit_centre, args.radius, args.height, angle, w))
                last_obj = now
            for m in link.receive():
                body = m.get("body", {})
                if m["type"] == "telemetry":
                    mode = body.get("mode", mode)
                    p = body.get("position", [0, 0, 0])
                    print(f"\rT+{m['t']:7.1f}s {mode:<14} N {p[0]:7.1f} E {p[1]:7.1f} alt {-p[2]:5.1f} m  "
                          f"batt {100 * body.get('batteryRemaining', 0):3.0f}%  failsafes {body.get('failsafes', 'None')}   ", end="")
                elif m["type"] == "verdict" and str(body.get("kind")).lower() != "accepted":
                    print(f"\n  verdict #{body.get('sequence')}: {body.get('kind')} {body.get('constraints', '')} {body.get('reject', '')} {body.get('detail') or ''}")
                elif m["type"] == "event":
                    print(f"\n  [{body.get('severity')}] {body.get('category')}: {body.get('message')}")
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    print("\nStopping shot.")
    link.command("StopShot", src="ai")


if __name__ == "__main__":
    main()
