// ArduinoOTA falso: solo cuenta las llamadas.

#ifndef ARDUINOOTA_STUB_H
#define ARDUINOOTA_STUB_H

struct OtaFalso {
	int atendidos = 0;
	bool iniciado = false;
	void setHostname(const char *) {}
	void begin() { iniciado = true; }
	void handle() { atendidos++; }
};
inline OtaFalso ArduinoOTA;

#endif // ARDUINOOTA_STUB_H
