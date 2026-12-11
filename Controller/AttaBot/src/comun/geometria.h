// Geometria del plano de la arena que usan varios modulos: la pose de un robot,
// la distancia entre dos puntos y la normalizacion de angulos en grados.
//
// No toca hardware: se compila y se prueba en la PC (Controller/tests).

#ifndef COMUN_GEOMETRIA_H
#define COMUN_GEOMETRIA_H

#include <Arduino.h>

//******************************************************************************
// Pose de un robot en el plano de la arena: posicion en mm y rumbo en grados.
//******************************************************************************
struct Pose {
	float x, y, angle;

	Pose(float x, float y, float angle) : x(x), y(y), angle(angle) {}
};


//******************************************************************************
// Calcula la distancia euclidiana entre dos puntos.
//
// @param x1 Coordenada x del primer punto.
// @param y1 Coordenada y del primer punto.
// @param x2 Coordenada x del segundo punto.
// @param y2 Coordenada y del segundo punto.
//
// @return La distancia, en las mismas unidades.
//******************************************************************************
inline float CalculateDistance(float x1, float y1, float x2, float y2) {
	float dx = x2 - x1;
	float dy = y2 - y1;
	return sqrt(dx * dx + dy * dy);
}


//******************************************************************************
// Lleva un angulo al rango [-180, 180].
//
// @param angle Angulo en grados.
//
// @return El mismo angulo, dentro del rango.
//******************************************************************************
inline float NormalizeAngle(float angle) {
	while (angle > 180) {
		angle -= 360;
	}
	while (angle < -180) {
		angle += 360;
	}
	return angle;
}

#endif // COMUN_GEOMETRIA_H
