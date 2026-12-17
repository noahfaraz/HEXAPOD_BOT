#!/usr/bin/env python3
"""Send test UDP packets to the ESP32 and optionally wait for ACK replies."""

import argparse
import socket
import time


SAFE_MASTER_PACKETS = (
    "HCAL1,1,0\n",
    "HST1,2,0\n",
    "HXT1,3,0,0,0\n",
    "HXW1,4,0\n",
    "HXS1,5,10\n",
    "HXP1,6,0,0,0,1,0\n",
)


def send_packet(sock, host, port, packet, wait_ack):
    print(f"TX -> {host}:{port}: {packet.strip()}")
    sock.sendto(packet.encode("ascii"), (host, port))
    if not wait_ack:
        return

    try:
        data, address = sock.recvfrom(512)
    except socket.timeout:
        print("  no ACK received")
        return

    print(f"  RX <- {address[0]}:{address[1]}: {data.decode('ascii', errors='replace').strip()}")


def main():
    parser = argparse.ArgumentParser(description="Test UDP path from WSL to ESP32.")
    parser.add_argument("host", help="ESP IP, e.g. 192.168.137.14")
    parser.add_argument("--port", type=int, default=4210)
    parser.add_argument(
        "--mode",
        choices=("echo", "master-safe"),
        default="echo",
        help="echo waits for ACK from a generic UDP echo receiver; master-safe sends harmless stop/home packets",
    )
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--interval", type=float, default=0.25)
    parser.add_argument("--timeout", type=float, default=1.0)
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(args.timeout)

    try:
      if args.mode == "master-safe":
          for packet in SAFE_MASTER_PACKETS:
              send_packet(sock, args.host, args.port, packet, wait_ack=False)
              time.sleep(args.interval)
          print("Sent safe master calibration/sit/tilt/wave off plus stop/home packet set.")
          return

      for seq in range(1, args.count + 1):
          packet = f"PING,{seq},{time.time():.3f}\n"
          send_packet(sock, args.host, args.port, packet, wait_ack=True)
          time.sleep(args.interval)
    finally:
      sock.close()


if __name__ == "__main__":
    main()
