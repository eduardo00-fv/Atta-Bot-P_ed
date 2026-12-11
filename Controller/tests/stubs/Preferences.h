// Preferences falso para probar en la PC la lectura y escritura de la NVS.
//
// Guarda todo en un mapa por espacio de nombres (nvsFalsa), asi la prueba puede
// mirar que claves quedaron escritas. Como en el ESP32, una clave que no existe
// devuelve el valor por defecto, y escribir con el espacio abierto en solo
// lectura no hace nada.

#ifndef PREFERENCES_STUB_H
#define PREFERENCES_STUB_H

#include <cstdint>
#include <map>
#include <string>

inline std::map<std::string, std::map<std::string, double>> nvsFalsa;
inline int nvsAbiertas = 0;

class Preferences {
public:
	bool begin(const char *nombre, bool soloLectura) {
		espacio = nombre;
		lectura = soloLectura;
		abierto = true;
		nvsAbiertas++;
		return true;
	}

	void end() {
		abierto = false;
		nvsAbiertas--;
	}

	float getFloat(const char *k, float def) { return Leer(k, def); }
	int32_t getInt(const char *k, int32_t def) { return Leer(k, def); }
	uint16_t getUShort(const char *k, uint16_t def) { return Leer(k, def); }

	size_t putFloat(const char *k, float v) { return Escribir(k, v); }
	size_t putInt(const char *k, int32_t v) { return Escribir(k, v); }
	size_t putUShort(const char *k, uint16_t v) { return Escribir(k, v); }

private:
	std::string espacio;
	bool lectura = false;
	bool abierto = false;

	double Leer(const char *k, double def) {
		if (!abierto) {
			return def;
		}
		auto &m = nvsFalsa[espacio];
		auto it = m.find(k);
		return it == m.end() ? def : it->second;
	}

	size_t Escribir(const char *k, double v) {
		if (!abierto || lectura) {
			return 0;
		}
		nvsFalsa[espacio][k] = v;
		return 1;
	}
};

#endif // PREFERENCES_STUB_H
