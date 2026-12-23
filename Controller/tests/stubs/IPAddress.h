// IPAddress falso: guarda los cuatro octetos y los imprime.

#ifndef IPADDRESS_STUB_H
#define IPADDRESS_STUB_H

#include "Arduino.h"

class IPAddress {
public:
	IPAddress() = default;
	IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : o{a, b, c, d} {}

	String toString() const {
		char s[16];
		std::snprintf(s, sizeof(s), "%u.%u.%u.%u", o[0], o[1], o[2], o[3]);
		return String(s);
	}

	bool fromString(const String &s) {
		unsigned a, b, c, d;
		if (std::sscanf(s.c_str(), "%u.%u.%u.%u", &a, &b, &c, &d) != 4) {
			return false;
		}
		*this = IPAddress(a, b, c, d);
		return true;
	}

	bool operator==(const IPAddress &x) const { return std::memcmp(o, x.o, 4) == 0; }
	bool operator!=(const IPAddress &x) const { return !(*this == x); }

private:
	uint8_t o[4] = {0, 0, 0, 0};
};

#endif // IPADDRESS_STUB_H
