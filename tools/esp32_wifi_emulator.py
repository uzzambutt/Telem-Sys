#!/usr/bin/env python3
"""
ESP32 UAV Telemetry Wi-Fi Emulator (BMP280 + DHT11 + MPU6050)
-------------------------------------------------------------
Emulates the exact UDP (4210) and TCP (4211) Wi-Fi telemetry protocol of
firmware/esp32_uav_telemetry/esp32_uav_telemetry.ino so you can test
UAV_GroundStation.exe over real sockets before wiring the ESP32.

Usage:
    python tools/esp32_wifi_emulator.py
    python tools/esp32_wifi_emulator.py --host 127.0.0.1 --udp-port 4210 --tcp-port 4211 --rate 10
"""

import argparse
import json
import math
import random
import socket
import threading
import time


class Esp32TelemetryEmulator:
    def __init__(self, bind_host="127.0.0.1", udp_port=4210, tcp_port=4211, rate_hz=10):
        self.bind_host = bind_host
        self.udp_port = udp_port
        self.tcp_port = tcp_port
        self.rate_hz = max(1, min(25, rate_hz))
        self.qnh_hpa = 1013.25
        self.base_alt_asl = 145.0
        self.tare_offset = 0.0
        self.seq = 0
        self.start_time = time.monotonic()
        self.prev_agl = 0.0
        self.yaw_deg = 0.0
        self.last_dht_time = -10.0
        self.dht_temp = 25.0
        self.dht_hum = 52.0

        self.running = False
        self.lock = threading.Lock()
        self.udp_sock = None
        self.tcp_server = None
        self.udp_target = None
        self.udp_last_hello = 0.0
        self.tcp_clients = []

    def handle_command(self, raw_cmd, reply_fn):
        cmd = raw_cmd.strip()
        if not cmd:
            return
        upper = cmd.upper()

        with self.lock:
            if upper in ("HELLO", "PING"):
                ack = {"ack": "HELLO", "rate": self.rate_hz, "qnh": round(self.qnh_hpa, 2), "ok": 7}
            elif upper == "TARE":
                self.tare_offset += self.prev_agl
                ack = {"ack": "TARE", "base_alt": round(self.base_alt_asl + self.tare_offset, 2), "ok": True}
            elif upper == "CALIB":
                self.yaw_deg = 0.0
                ack = {"ack": "CALIB", "ok": True}
            elif upper.startswith("RATE:"):
                try:
                    new_rate = int(cmd.split(":", 1)[1].strip())
                    self.rate_hz = max(1, min(25, new_rate))
                except ValueError:
                    pass
                ack = {"ack": "RATE", "rate": self.rate_hz}
            elif upper.startswith("QNH:"):
                try:
                    new_qnh = float(cmd.split(":", 1)[1].strip())
                    if 850.0 <= new_qnh <= 1100.0:
                        self.qnh_hpa = new_qnh
                except ValueError:
                    pass
                ack = {"ack": "QNH", "qnh": round(self.qnh_hpa, 2)}
            else:
                return

        reply_fn((json.dumps(ack, separators=(",", ":")) + "\n").encode("utf-8"))

    def build_packet(self):
        with self.lock:
            t = time.monotonic() - self.start_time
            dt = 1.0 / self.rate_hz
            self.seq += 1

            agl = max(-0.2, 25.0 * (0.5 - 0.5 * math.cos(t * 0.35)) - self.tare_offset + random.uniform(-0.05, 0.05))
            vspeed = (agl - self.prev_agl) / dt
            self.prev_agl = agl

            asl = self.base_alt_asl + agl + self.tare_offset
            pres = self.qnh_hpa * ((1.0 - asl / 44330.0) ** (1.0 / 0.1903))
            bmp_t = 25.4 - 0.0065 * agl + random.uniform(-0.03, 0.03)

            if t - self.last_dht_time >= 2.0:
                self.last_dht_time = t
                self.dht_temp = round(25.0 - 0.0065 * agl + random.uniform(-0.2, 0.2))
                self.dht_hum = round(max(20.0, min(95.0, 52.0 + 0.05 * agl + random.uniform(-0.5, 0.5))))

            roll = 18.0 * math.sin(t * 0.7)
            pitch = 8.0 * math.cos(t * 0.5)
            gz = 9.0 * math.sin(t * 0.7)
            self.yaw_deg = ((self.yaw_deg + gz * dt + 180.0) % 360.0) - 180.0

            rr = math.radians(roll)
            pr = math.radians(pitch)
            ax = -math.sin(pr) + random.uniform(-0.01, 0.01)
            ay = math.sin(rr) * math.cos(pr) + random.uniform(-0.01, 0.01)
            az = math.cos(rr) * math.cos(pr) + random.uniform(-0.01, 0.01)
            total_g = math.sqrt(ax * ax + ay * ay + az * az)

            pkt = (
                f'{{"seq":{self.seq},"ms":{int(t * 1000)},'
                f'"bmp_t":{bmp_t:.2f},"pres":{pres:.2f},"alt":{asl:.2f},"agl":{agl:.2f},"vs":{vspeed:.2f},'
                f'"dht_t":{self.dht_temp:.1f},"hum":{self.dht_hum:.1f},'
                f'"ax":{ax:.3f},"ay":{ay:.3f},"az":{az:.3f},'
                f'"gx":{10.0 * math.cos(t * 0.7):.2f},"gy":{-4.0 * math.sin(t * 0.5):.2f},"gz":{gz:.2f},'
                f'"roll":{roll:.2f},"pitch":{pitch:.2f},"yaw":{self.yaw_deg:.2f},'
                f'"g":{total_g:.2f},"imu_t":{30.5 + random.uniform(-0.1, 0.1):.2f},'
                f'"rssi":{int(-48 - 0.3 * abs(agl))},"ok":7,"rate":{self.rate_hz}}}\n'
            )
            return pkt.encode("utf-8"), self.rate_hz

    def _udp_rx_loop(self):
        while self.running:
            try:
                data, addr = self.udp_sock.recvfrom(512)
                if data:
                    with self.lock:
                        self.udp_target = addr
                        self.udp_last_hello = time.monotonic()
                    self.handle_command(
                        data.decode("utf-8", errors="ignore"),
                        lambda payload, a=addr: self.udp_sock.sendto(payload, a),
                    )
            except socket.timeout:
                continue
            except OSError:
                break

    def _tcp_accept_loop(self):
        while self.running:
            try:
                conn, addr = self.tcp_server.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(0.2)
                with self.lock:
                    self.tcp_clients.append(conn)
                threading.Thread(target=self._tcp_client_rx, args=(conn,), daemon=True).start()
            except socket.timeout:
                continue
            except OSError:
                break

    def _tcp_client_rx(self, conn):
        buf = b""
        while self.running:
            try:
                chunk = conn.recv(256)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self.handle_command(
                        line.decode("utf-8", errors="ignore"),
                        lambda payload: conn.sendall(payload),
                    )
            except socket.timeout:
                continue
            except OSError:
                break
        with self.lock:
            if conn in self.tcp_clients:
                self.tcp_clients.remove(conn)
        try:
            conn.close()
        except OSError:
            pass

    def run(self, duration_sec=0.0):
        self.running = True
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_sock.bind((self.bind_host, self.udp_port))
        self.udp_sock.settimeout(0.2)

        self.tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.tcp_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.tcp_server.bind((self.bind_host, self.tcp_port))
        self.tcp_server.listen(4)
        self.tcp_server.settimeout(0.2)

        threading.Thread(target=self._udp_rx_loop, daemon=True).start()
        threading.Thread(target=self._tcp_accept_loop, daemon=True).start()

        print(f"[EMU] ESP32 UAV Telemetry Emulator listening on {self.bind_host} UDP:{self.udp_port} / TCP:{self.tcp_port} ({self.rate_hz} Hz)", flush=True)

        end_time = time.monotonic() + duration_sec if duration_sec > 0 else 0.0
        try:
            while self.running:
                if end_time and time.monotonic() >= end_time:
                    break
                payload, hz = self.build_packet()
                with self.lock:
                    target = self.udp_target
                    last_hello = self.udp_last_hello
                    clients = list(self.tcp_clients)

                if target and (time.monotonic() - last_hello) < 15.0:
                    try:
                        self.udp_sock.sendto(payload, target)
                    except OSError:
                        pass

                dead = []
                for c in clients:
                    try:
                        c.sendall(payload)
                    except OSError:
                        dead.append(c)
                if dead:
                    with self.lock:
                        for c in dead:
                            if c in self.tcp_clients:
                                self.tcp_clients.remove(c)
                            try:
                                c.close()
                            except OSError:
                                pass

                time.sleep(1.0 / max(1, hz))
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def stop(self):
        self.running = False
        for s in (self.udp_sock, self.tcp_server):
            if s:
                try:
                    s.close()
                except OSError:
                    pass
        with self.lock:
            for c in self.tcp_clients:
                try:
                    c.close()
                except OSError:
                    pass
            self.tcp_clients.clear()


def main():
    parser = argparse.ArgumentParser(description="ESP32 UAV Telemetry Wi-Fi Emulator")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--udp-port", type=int, default=4210, help="UDP port (default: 4210)")
    parser.add_argument("--tcp-port", type=int, default=4211, help="TCP port (default: 4211)")
    parser.add_argument("--rate", type=int, default=10, help="Initial telemetry rate Hz (default: 10)")
    parser.add_argument("--duration", type=float, default=0.0, help="Auto-stop after N seconds (0 = infinite)")
    args = parser.parse_args()

    emu = Esp32TelemetryEmulator(args.host, args.udp_port, args.tcp_port, args.rate)
    emu.run(duration_sec=args.duration)


if __name__ == "__main__":
    main()
