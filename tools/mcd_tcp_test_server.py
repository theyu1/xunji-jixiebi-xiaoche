#!/usr/bin/env python3
"""
NX MCD TCP 数字孪生本地联调服务端（零第三方依赖）
监听 0.0.0.0:5000，实时接收 ESP32-S3 推送的 28 字节小端报文 (<7i)：
  [Base, Big, Small, Grip, X, Y, Theta]
用法：
  python tools/mcd_tcp_test_server.py [--host 0.0.0.0] [--port 5000]
"""
import argparse
import socket
import struct
import time

PACKET_FMT = "<7i"
PACKET_SIZE = struct.calcsize(PACKET_FMT)  # 28 bytes


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


def run_server(host: str, port: int) -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(2)
    print(f"[MCD-TEST] Listening on {host}:{port} (expecting {PACKET_SIZE}B little-endian <7i) ...")

    try:
        while True:
            conn, addr = srv.accept()
            print(f"[MCD-TEST] Client connected: {addr[0]}:{addr[1]}")
            frame_cnt = 0
            t0 = time.monotonic()
            try:
                with conn:
                    while True:
                        raw = recv_exact(conn, PACKET_SIZE)
                        if not raw:
                            print(f"[MCD-TEST] Client disconnected: {addr[0]}:{addr[1]} (frames={frame_cnt})")
                            break
                        base_deg, big_deg, small_deg, grip, x_mm, y_mm, theta_deg = struct.unpack(PACKET_FMT, raw)
                        frame_cnt += 1
                        elapsed = time.monotonic() - t0
                        hz = frame_cnt / elapsed if elapsed > 0.2 else 0.0
                        print(
                            f"[{frame_cnt:05d} | {hz:4.1f}Hz] "
                            f"Base={base_deg:+4d}  Big={big_deg:+4d}  Small={small_deg:+4d}  Grip={grip} | "
                            f"X={x_mm:+5d}  Y={y_mm:+5d}  Theta={theta_deg:+4d}"
                        )
            except (ConnectionResetError, OSError) as exc:
                print(f"[MCD-TEST] Connection error: {exc}")
    except KeyboardInterrupt:
        print("\n[MCD-TEST] Stopped by user.")
    finally:
        srv.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="NX MCD 28B TCP test server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5000, help="Bind port (default: 5000)")
    args = parser.parse_args()
    run_server(args.host, args.port)


if __name__ == "__main__":
    main()
