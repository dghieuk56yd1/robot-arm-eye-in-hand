#!/usr/bin/env python3
"""ESP32 qua WiFi: có trả lời không, mạng có tốt không?   (start.sh tự gọi)
   python3 tools/wifi_link.py 192.168.4.1 [đợi tối đa bao nhiêu giây]"""
import socket
import statistics
import sys
import time

UDP_PORT = 4210  # WIFI_PORT in the firmware's config.h


class WifiLink:
    """Used like serial.Serial: the same lines, in UDP packets."""

    def __init__(self, address, timeout=0.1):
        self.esp = (address, UDP_PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)

    def write(self, data):
        try:
            self.sock.sendto(data, self.esp)
        except OSError:
            pass  # no network at the moment

    def read(self, size=2048):
        try:
            return self.sock.recv(size)
        except OSError:
            return b""


def ask(link, patience=0.3):
    """One ping -> {first letter: value} of the lines that came back until the answer K; without K: no answer."""
    got, end = {}, time.time() + patience
    link.write(b"P\n")
    while "K" not in got and time.time() < end:
        for line in link.read().decode(errors="ignore").splitlines():
            got[line[:1]] = line[2:]
    return got


def main():
    link = WifiLink(sys.argv[1], timeout=0.05)
    end = time.time() + (float(sys.argv[2]) if len(sys.argv) > 2 else 3.0)
    got = {}
    while "K" not in got:
        if time.time() > end:
            sys.exit(1)
        got.update(ask(link))
    if got.get("B") == "9":
        print("!! ESP32 vừa tự khởi động lại vì SỤT ÁP: cho ESP32 lấy điện từ củ sạc hoặc pin dự phòng riêng")
    times, lost = [], 0
    for _ in range(60):
        t = time.time()
        if "K" in ask(link):
            times.append(1000 * (time.time() - t))
        else:
            lost += 1
        time.sleep(max(0.0, t + 0.02 - time.time()))
    if not times:
        sys.exit(1)
    print(f"ESP32 trả lời qua WiFi: firmware {got['K']}, thường {statistics.median(times):.0f} ms, "
          f"chậm nhất {max(times):.0f} ms, mất {lost}/60 gói")
    if lost > 3 or max(times) > 200:
        print("!! WiFi yếu hoặc bị nhiễu, tay có thể khựng: để laptop (hoặc Pi) gần tay robot hơn, hoặc đổi WIFI_CHANNEL "
              "(1, 6, 11) trong config.h rồi ./scripts/flash.sh")


if __name__ == "__main__":
    main()
