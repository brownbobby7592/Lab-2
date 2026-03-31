import argparse
import socket
import struct
import time

PACKET_SIZE = 33
HEADER = b"\xAA\xAA\xAA"


def parse_packet(packet: bytes):
    if len(packet) != PACKET_SIZE:
        raise ValueError(f"Expected {PACKET_SIZE} bytes, got {len(packet)}")
    if packet[0:3] != HEADER:
        raise ValueError("Invalid header")

    counter = struct.unpack_from("<I", packet, 3)[0]
    timestamp_us = struct.unpack_from("<Q", packet, 7)[0]
    ax, ay, az = struct.unpack_from("<hhh", packet, 15)
    gx, gy, gz = struct.unpack_from("<hhh", packet, 21)
    qx_h, qy_h, qz_h = struct.unpack_from("<HHH", packet, 27)

    return {
        "counter": counter,
        "timestamp_us": timestamp_us,
        "accel_raw": (ax, ay, az),
        "gyro_raw": (gx, gy, gz),
        "quat_half": (qx_h, qy_h, qz_h),
    }


def print_packet(prefix: str, pkt: dict):
    print(
        f"{prefix} cnt={pkt['counter']} ts_us={pkt['timestamp_us']} "
        f"accel_raw={pkt['accel_raw']} gyro_raw={pkt['gyro_raw']} quat_half={pkt['quat_half']}"
    )


def run_udp(port: int):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    print(f"[UDP] Listening on 0.0.0.0:{port}")

    while True:
        data, addr = sock.recvfrom(2048)
        if len(data) < PACKET_SIZE:
            continue

        if len(data) == PACKET_SIZE:
            candidates = [data]
        else:
            candidates = [data[i:i + PACKET_SIZE] for i in range(0, len(data) - PACKET_SIZE + 1)]

        for chunk in candidates:
            if chunk[0:3] != HEADER:
                continue
            try:
                pkt = parse_packet(chunk)
                print_packet(f"[UDP {addr[0]}:{addr[1]}]", pkt)
            except ValueError:
                pass


def run_tcp(host: str, port: int):
    while True:
        try:
            print(f"[TCP] Connecting to {host}:{port} ...")
            sock = socket.create_connection((host, port), timeout=5)
            sock.settimeout(5)
            print("[TCP] Connected")

            buffer = b""
            while True:
                chunk = sock.recv(1024)
                if not chunk:
                    print("[TCP] Server closed connection")
                    break
                buffer += chunk

                while len(buffer) >= PACKET_SIZE:
                    start = buffer.find(HEADER)
                    if start == -1:
                        buffer = buffer[-2:]
                        break
                    if len(buffer) < start + PACKET_SIZE:
                        buffer = buffer[start:]
                        break

                    packet = buffer[start:start + PACKET_SIZE]
                    buffer = buffer[start + PACKET_SIZE:]
                    try:
                        pkt = parse_packet(packet)
                        print_packet("[TCP]", pkt)
                    except ValueError:
                        pass

        except (socket.timeout, OSError) as err:
            print(f"[TCP] Connection error: {err}")
        finally:
            try:
                sock.close()
            except Exception:
                pass

        time.sleep(1.0)


def main():
    parser = argparse.ArgumentParser(description="Receive IMU packets from ESP32 over UDP or TCP")
    parser.add_argument("--mode", choices=["udp", "tcp"], required=True)
    parser.add_argument("--udp-port", type=int, default=3333)
    parser.add_argument("--tcp-host", default="192.168.4.1")
    parser.add_argument("--tcp-port", type=int, default=3334)
    args = parser.parse_args()

    if args.mode == "udp":
        run_udp(args.udp_port)
    else:
        run_tcp(args.tcp_host, args.tcp_port)


if __name__ == "__main__":
    main()
