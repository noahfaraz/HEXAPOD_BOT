#!/usr/bin/env python3
"""Find likely ESP32 IPs on the local WiFi/hotspot network.

This is a best-effort helper for WSL/Linux. It scans small local IPv4 subnets,
refreshes the ARP/neighbor table with ping, and highlights MAC addresses that
look like Espressif devices. It does not require ROS or third-party packages.
"""

import argparse
import concurrent.futures
import ipaddress
import re
import socket
import subprocess
from dataclasses import dataclass


ESPRESSIF_OUIS = {
    "24:0a:c4",
    "30:ae:a4",
    "3c:61:05",
    "7c:9e:bd",
    "7c:df:a1",
    "84:0d:8e",
    "84:f3:eb",
    "a4:cf:12",
    "ac:67:b2",
    "b4:e6:2d",
    "c4:4f:33",
    "c8:2e:18",
    "c8:f0:9e",
    "cc:50:e3",
    "d8:3b:da",
    "dc:4f:22",
    "e8:31:cd",
    "e8:6b:ea",
    "ec:94:cb",
    "f0:08:d1",
    "fc:f5:c4",
}

COMMON_HOTSPOT_NETWORKS = (
    "192.168.137.0/24",  # Windows mobile hotspot default
    "192.168.4.0/24",    # ESP fallback AP default
)


@dataclass(frozen=True)
class Candidate:
    ip: str
    mac: str = ""
    dev: str = ""
    state: str = ""

    @property
    def is_espressif(self):
        return self.mac.lower()[:8] in ESPRESSIF_OUIS


def run(command, timeout=3):
    try:
        return subprocess.run(
            command,
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout,
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return None


def local_networks():
    networks = set()
    result = run(["ip", "-o", "-4", "addr", "show"], timeout=2)
    if result and result.returncode == 0:
        for line in result.stdout.splitlines():
            match = re.search(r"\binet\s+(\d+\.\d+\.\d+\.\d+/\d+)", line)
            if not match:
                continue
            iface = ipaddress.ip_interface(match.group(1))
            if iface.ip.is_loopback:
                continue
            network = iface.network
            if network.prefixlen >= 24:
                networks.add(network)
            else:
                # Keep scans bounded. For a /20 etc, scan only the local /24.
                networks.add(ipaddress.ip_network(f"{iface.ip}/24", strict=False))

    for cidr in COMMON_HOTSPOT_NETWORKS:
        networks.add(ipaddress.ip_network(cidr))

    return sorted(networks, key=lambda net: (int(net.network_address), net.prefixlen))


def ping(ip):
    result = run(["ping", "-c", "1", "-W", "1", str(ip)], timeout=2)
    return bool(result and result.returncode == 0)


def scan_network(network, workers=64):
    hosts = list(network.hosts())
    if len(hosts) > 254:
        hosts = hosts[:254]
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as executor:
        for ip, alive in zip(hosts, executor.map(ping, hosts)):
            if alive:
                yield str(ip)


def read_neighbors():
    candidates = {}
    result = run(["ip", "neigh", "show"], timeout=2)
    if not result or result.returncode != 0:
        return candidates

    for line in result.stdout.splitlines():
        parts = line.split()
        if not parts:
            continue
        ip = parts[0]
        dev = ""
        mac = ""
        state = ""
        if "dev" in parts:
            dev = parts[parts.index("dev") + 1]
        if "lladdr" in parts:
            mac = parts[parts.index("lladdr") + 1].lower()
        if parts[-1].isupper():
            state = parts[-1]
        candidates[ip] = Candidate(ip=ip, mac=mac, dev=dev, state=state)
    return candidates


def send_stop_packet(ip, port):
    message = b"HXP1,0,0,0,0,0,0\n"
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.settimeout(0.2)
        sock.sendto(message, (ip, port))
    finally:
        sock.close()


def main():
    parser = argparse.ArgumentParser(description="Find likely ESP32 IPs.")
    parser.add_argument("--network", action="append", help="CIDR to scan, e.g. 192.168.137.0/24")
    parser.add_argument("--port", type=int, default=4210, help="ESP UDP control port")
    parser.add_argument("--send-stop", action="store_true", help="Send a harmless HXP1 stop packet to each result")
    args = parser.parse_args()

    networks = [ipaddress.ip_network(net, strict=False) for net in args.network] if args.network else local_networks()
    print("Scanning networks:")
    for network in networks:
        print(f"  {network}")

    alive_ips = set()
    for network in networks:
        for ip in scan_network(network):
            alive_ips.add(ip)

    neighbors = read_neighbors()
    candidates = [neighbors.get(ip, Candidate(ip=ip)) for ip in sorted(alive_ips, key=ipaddress.ip_address)]
    candidates.sort(key=lambda candidate: (not candidate.is_espressif, ipaddress.ip_address(candidate.ip)))

    print()
    if not candidates:
        print("No responsive hosts found. Make sure the laptop hotspot is on and the ESP has booted.")
        return

    print("Responsive hosts:")
    for candidate in candidates:
        marker = "ESPRESSIF?" if candidate.is_espressif else "candidate"
        mac = candidate.mac or "mac unknown"
        dev = f" dev={candidate.dev}" if candidate.dev else ""
        state = f" state={candidate.state}" if candidate.state else ""
        print(f"  {candidate.ip:15} {marker:10} {mac}{dev}{state}")
        if args.send_stop:
            send_stop_packet(candidate.ip, args.port)

    print()
    print("Use the ESP-looking IP with:")
    print("  ros2 launch hexapod_description display.launch.py start_joy:=true send_hardware:=true esp_host:=<IP>")


if __name__ == "__main__":
    main()
