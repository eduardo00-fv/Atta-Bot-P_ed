// WiFiUDP falso: guarda lo enviado y entrega el datagrama que la prueba deja en
// entrante.

#ifndef WIFIUDP_STUB_H
#define WIFIUDP_STUB_H

#include "IPAddress.h"

#include <vector>

struct UdpFalso {
	unsigned int puerto = 0;
	std::vector<std::string> enviados;
	std::string entrante;
	IPAddress origen;
};
inline UdpFalso udpFalso;

class WiFiUDP {
public:
	uint8_t begin(uint16_t p) {
		udpFalso.puerto = p;
		return 1;
	}
	int beginPacket(IPAddress, uint16_t) {
		actual.clear();
		return 1;
	}
	size_t write(const uint8_t *d, size_t n) {
		actual.append(reinterpret_cast<const char *>(d), n);
		return n;
	}
	int endPacket() {
		udpFalso.enviados.push_back(actual);
		return 1;
	}
	int parsePacket() {
		pendiente = udpFalso.entrante;
		udpFalso.entrante.clear();
		return (int)pendiente.size();
	}
	int read(char *b, size_t n) {
		size_t k = pendiente.size() < n ? pendiente.size() : n;
		std::memcpy(b, pendiente.data(), k);
		return (int)k;
	}
	IPAddress remoteIP() { return udpFalso.origen; }

private:
	std::string actual;
	std::string pendiente;
};

#endif // WIFIUDP_STUB_H
