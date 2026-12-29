#pragma once
#include "Arduino.h"
struct IPAddress { uint32_t a = 0; IPAddress(uint32_t x = 0) : a(x) {} bool operator==(const IPAddress &o) const { return a == o.a; } bool operator!=(const IPAddress &o) const { return a != o.a; } };
enum wifi_power_t { WIFI_POWER_11dBm = 44 };
struct WiFiClass { void persistent(bool) {} bool softAP(const char *ssid, const char *pass, int channel = 1); bool setTxPower(wifi_power_t) { return true; } };
extern WiFiClass WiFi;
