// Lo que el sketch entero usa del core y de las bibliotecas del robot, falso.
//
// Lo incluye solo firmware_test.cpp, antes que los .ino. Los .h de al lado
// (FastLED.h, ICM_20948.h...) existen para que los #include del sketch
// encuentren algo y traen todo de aca.

#ifndef SKETCH_STUB_H
#define SKETCH_STUB_H

#include "../pines.h"
#include "../IPAddress.h"

#include <algorithm>
#include <array>
#include <deque>
#include <map>

using std::max;
using std::min;
using byte = uint8_t;

#define LOW 0
#define HIGH 1
#define OUTPUT 3
#define FALLING 2
#define LEDC_USE_APB_CLK 1

inline bool ledcSetClockSource(int) { return true; }
inline void digitalWrite(int pin, int v) { nivelPin[pin] = v; }
inline unsigned long micros() { return relojFalso * 1000UL; }
inline void delayMicroseconds(unsigned) {}

// Generador propio, para que dos versiones del firmware sorteen lo mismo.
inline uint32_t semillaFalsa = 1;
inline long random(long n) {
	semillaFalsa = semillaFalsa * 1103515245u + 12345u;
	return n > 0 ? (long)((semillaFalsa >> 8) % (uint32_t)n) : 0;
}
inline long random(long a, long b) { return a + random(b - a); }

// ---------------------------------------------------------------- LED
struct CRGB {
	uint8_t r = 0, g = 0, b = 0;
	CRGB() = default;
	CRGB(int x, int y, int z) : r(x), g(y), b(z) {}
};
enum { WS2812, GRB };
struct FastLedFalso {
	uint8_t brillo = 0;
	template <int, int, int> void addLeds(CRGB *, int) {}
	void setBrightness(uint8_t b) { brillo = b; }
	void setMaxRefreshRate(int) {}
	void show() {}
};
inline FastLedFalso FastLED;

// ---------------------------------------------------------------- I2C
struct WireFalso {
	void begin() {}
	void setClock(uint32_t) {}
	void beginTransmission(uint8_t) {}
	uint8_t endTransmission() { return 1; }
};
inline WireFalso Wire;

// ---------------------------------------------------------------- APDS9960
enum apds9960AGain_t { APDS9960_AGAIN_1X, APDS9960_AGAIN_4X, APDS9960_AGAIN_16X, APDS9960_AGAIN_64X };
inline uint8_t proximidadFalsa = 0;
inline std::array<uint16_t, 4> colorFalso = {0, 0, 0, 0};
struct Adafruit_APDS9960 {
	bool begin() { return true; }
	void enableProximity(bool) {}
	void enableColor(bool) {}
	uint8_t readProximity() { return proximidadFalsa; }
	bool colorDataReady() { return true; }
	void getColorData(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c) {
		*r = colorFalso[0];
		*g = colorFalso[1];
		*b = colorFalso[2];
		*c = colorFalso[3];
	}
	void setADCGain(apds9960AGain_t) {}
	void setADCIntegrationTime(uint16_t) {}
};

// ---------------------------------------------------------------- ICM-20948
// El DMP entrega un cuaternion por lectura con el rumbo que fija la prueba.
enum { ICM_20948_Stat_Ok, ICM_20948_Stat_FIFONoDataAvail, ICM_20948_Stat_FIFOMoreDataAvail };
enum { INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR, INV_ICM20948_SENSOR_ACCELEROMETER,
       INV_ICM20948_SENSOR_GYROSCOPE_UNCALIBRATED };
enum { DMP_ODR_Reg_Quat6, DMP_ODR_Reg_Accel, DMP_ODR_Reg_Gyro };
enum { DMP_header_bitmap_Quat6 = 1, DMP_header_bitmap_Accel = 2, DMP_header_bitmap_Gyro = 4 };
struct icm_20948_DMP_data_t {
	int header;
	struct { struct { int32_t Q1, Q2, Q3; } Data; } Quat6;
	struct { struct { int16_t X, Y, Z; } Data; } Raw_Accel;
	struct { struct { int16_t X, Y, Z, BiasX, BiasY, BiasZ; } Data; } Raw_Gyro;
};
inline double rumboFalso = 0;     // grados, antihorario
inline bool imuFalsaPresente = true;
struct ICM_20948_I2C {
	int status = ICM_20948_Stat_Ok;
	void begin(WireFalso &, int) { status = imuFalsaPresente ? ICM_20948_Stat_Ok : 99; }
	int initializeDMP() { return 0; }
	int enableDMPSensor(int) { return 0; }
	int setDMPODRrate(int, int) { return 0; }
	int enableFIFO() { return 0; }
	int enableDMP() { return 0; }
	int resetDMP() { return 0; }
	int resetFIFO() { return 0; }
	int setBiasGyroX(int32_t) { return 0; }
	int setBiasGyroY(int32_t) { return 0; }
	int setBiasGyroZ(int32_t) { return 0; }
	int setBiasAccelX(int32_t) { return 0; }
	int setBiasAccelY(int32_t) { return 0; }
	int setBiasAccelZ(int32_t) { return 0; }
	int setBiasCPassX(int32_t) { return 0; }
	int setBiasCPassY(int32_t) { return 0; }
	int setBiasCPassZ(int32_t) { return 0; }
	void readDMPdataFromFIFO(icm_20948_DMP_data_t *d) {
		*d = {};
		double medio = -std::remainder(rumboFalso, 360.0) * DEG_TO_RAD / 2;
		d->header = DMP_header_bitmap_Quat6;
		d->Quat6.Data.Q3 = (int32_t)(std::sin(medio) * 1073741824.0);
		status = ICM_20948_Stat_Ok;
	}
};

#endif // SKETCH_STUB_H
