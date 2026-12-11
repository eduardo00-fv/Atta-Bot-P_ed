// WiFi falso: la prueba fija el estado del enlace (WiFi.estado) y cuenta lo que
// el modulo le pidio a la radio.

#ifndef WIFI_STUB_H
#define WIFI_STUB_H

#include "IPAddress.h"

// Mismos valores que wl_status_t del core.
enum : uint8_t {
	WL_IDLE_STATUS = 0,
	WL_NO_SSID_AVAIL = 1,
	WL_SCAN_COMPLETED = 2,
	WL_CONNECTED = 3,
	WL_CONNECT_FAILED = 4,
	WL_CONNECTION_LOST = 5,
	WL_DISCONNECTED = 6
};

enum wifi_mode_t { WIFI_OFF = 0, WIFI_STA = 1 };

struct WiFiFalso {
	uint8_t estado = WL_DISCONNECTED;
	wifi_mode_t modo = WIFI_OFF;
	int begins = 0;
	int disconnects = 0;
	int apagados = 0;
	String host;

	uint8_t status() { return estado; }
	bool mode(wifi_mode_t m) {
		modo = m;
		if (m == WIFI_OFF) {
			apagados++;
		}
		return true;
	}
	bool setHostname(const char *h) {
		host = h;
		return true;
	}
	void begin(const char *, const char *) { begins++; }
	bool disconnect() {
		disconnects++;
		return true;
	}
	String macAddress() { return "A1:B2:C3:D4"; }
	const char *getHostname() { return host.c_str(); }
	IPAddress localIP() { return IPAddress(192, 168, 0, 101); }
	IPAddress gatewayIP() { return IPAddress(192, 168, 0, 1); }
	IPAddress subnetMask() { return IPAddress(255, 255, 255, 0); }
	IPAddress dnsIP() { return IPAddress(192, 168, 0, 1); }
	int RSSI() { return -50; }
};
inline WiFiFalso WiFi;

#endif // WIFI_STUB_H
