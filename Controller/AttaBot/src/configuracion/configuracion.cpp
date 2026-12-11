// Lectura y escritura de la calibracion en la NVS. Ver configuracion.h.

#include "configuracion.h"

#include <Preferences.h>

namespace configuracion {

namespace {

const char *const espacio = "attabot-config";
Preferences preferences;

}  // namespace

Calibracion cargar(float pprPorDefecto, int umbralIRPorDefecto, float colorKPorDefecto) {
	Calibracion c;
	preferences.begin(espacio, false);

	float storedPPR = preferences.getFloat("ppr", 0);
	c.pprNuevo = (storedPPR == 0);
	if (c.pprNuevo) {
		preferences.putFloat("ppr", pprPorDefecto);
		c.ppr = pprPorDefecto;
	} else {
		c.ppr = storedPPR;
	}

	c.yawScale = preferences.getFloat("yaw_scale", 1.0f);
	c.balanceRuedas = preferences.getFloat("wheel_bal", 0.0f);
	c.umbralIRCentral = preferences.getInt("ir_cen_thr", umbralIRPorDefecto);
	c.wbR = preferences.getUShort("cwb_r", 0);
	c.wbG = preferences.getUShort("cwb_g", 0);
	c.wbB = preferences.getUShort("cwb_b", 0);
	c.colorK = preferences.getFloat("color_k", colorKPorDefecto);

	preferences.end();
	return c;
}

EstadoPID cargarPID(int resolucion, float &kp, float &ki, float &kd, int &resolucionGuardada) {
	const int nvsMissingInt = -1;
	const float nvsMissingFloat = -1.0f;
	preferences.begin(espacio, false);
	resolucionGuardada = preferences.getInt  ("pid_res", nvsMissingInt);
	kp                 = preferences.getFloat("pid_kp",  nvsMissingFloat);
	ki                 = preferences.getFloat("pid_ki",  nvsMissingFloat);
	kd                 = preferences.getFloat("pid_kd",  nvsMissingFloat);
	preferences.end();

	if (kp > 0.0f && resolucionGuardada == resolucion) {
		return EstadoPID::Valido;
	}
	if (kp > 0.0f) {
		return EstadoPID::OtraResolucion;
	}
	return EstadoPID::NoHay;
}

void guardarPPR(float ppr) {
	preferences.begin(espacio, false);
	preferences.putFloat("ppr", ppr);
	preferences.end();
}

void guardarPID(int resolucion, float kp, float ki, float kd) {
	preferences.begin(espacio, false);
	preferences.putInt  ("pid_res", resolucion);
	preferences.putFloat("pid_kp",  kp);
	preferences.putFloat("pid_ki",  ki);
	preferences.putFloat("pid_kd",  kd);
	preferences.end();
}

void guardarBalanceBlancos(uint16_t r, uint16_t g, uint16_t b) {
	preferences.begin(espacio, false);
	preferences.putUShort("cwb_r", r);
	preferences.putUShort("cwb_g", g);
	preferences.putUShort("cwb_b", b);
	preferences.end();
}

void guardarYawScale(float escala) {
	preferences.begin(espacio, false);
	preferences.putFloat("yaw_scale", escala);
	preferences.end();
}

void guardarBalanceRuedas(float balance) {
	preferences.begin(espacio, false);
	preferences.putFloat("wheel_bal", balance);
	preferences.end();
}

void guardarUmbralIRCentral(int umbral) {
	preferences.begin(espacio, false);
	preferences.putInt("ir_cen_thr", umbral);
	preferences.end();
}

void guardarColorK(float k) {
	preferences.begin(espacio, false);
	preferences.putFloat("color_k", k);
	preferences.end();
}

void guardarBiasIMU(const BiasStore &bias) {
	preferences.begin(espacio, false);
	preferences.putInt("bias_gx", bias.biasGyroX);
	preferences.putInt("bias_gy", bias.biasGyroY);
	preferences.putInt("bias_gz", bias.biasGyroZ);
	preferences.putInt("bias_ax", bias.biasAccelX);
	preferences.putInt("bias_ay", bias.biasAccelY);
	preferences.putInt("bias_az", bias.biasAccelZ);
	preferences.putInt("bias_cx", bias.biasCPassX);
	preferences.putInt("bias_cy", bias.biasCPassY);
	preferences.putInt("bias_cz", bias.biasCPassZ);
	preferences.end();
}

BiasStore cargarBiasIMU() {
	BiasStore bias;
	preferences.begin(espacio, true);
	bias.biasGyroX  = preferences.getInt("bias_gx", 0);
	bias.biasGyroY  = preferences.getInt("bias_gy", 0);
	bias.biasGyroZ  = preferences.getInt("bias_gz", 0);
	bias.biasAccelX = preferences.getInt("bias_ax", 0);
	bias.biasAccelY = preferences.getInt("bias_ay", 0);
	bias.biasAccelZ = preferences.getInt("bias_az", 0);
	bias.biasCPassX = preferences.getInt("bias_cx", 0);
	bias.biasCPassY = preferences.getInt("bias_cy", 0);
	bias.biasCPassZ = preferences.getInt("bias_cz", 0);
	preferences.end();
	return bias;
}

}  // namespace configuracion
