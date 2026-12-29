#pragma once
#include "WiFi.h"
#include <string>
struct WiFiUDP {   // like NetworkUdp.cpp of Arduino core 4.0.0
  int fd = -1; std::string rx, tx; size_t at = 0; bool full = false; IPAddress ip; uint16_t port = 0;
  uint8_t begin(uint16_t p); int parsePacket(); int available() { return full ? rx.size() - at : 0; }
  int read() { if (!full) return -1; int c = (unsigned char)rx[at++]; if (at >= rx.size()) full = false; return c; }
  int read(char *b, size_t n) { if (!full) return 0; size_t k = std::min(n, rx.size() - at); memcpy(b, rx.data() + at, k); at += k; if (at >= rx.size()) full = false; return k; }
  IPAddress remoteIP() { return ip; } uint16_t remotePort() { return port; }
  int beginPacket(IPAddress i, uint16_t p) { ip = i; port = p; tx.clear(); return 1; } size_t write(const uint8_t *b, size_t n) { tx.append((const char *)b, n); return n; } int endPacket();
};
