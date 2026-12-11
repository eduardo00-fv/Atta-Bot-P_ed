// Mini marco de pruebas: CHECK anota el fallo y sigue; FIN imprime el resumen y
// devuelve 1 si algo fallo, para que correr.sh (y un ciclo de mutacion) lo vea.

#ifndef PRUEBA_H
#define PRUEBA_H

#include <cmath>
#include <cstdio>

inline int fallos = 0;
inline int chequeos = 0;

#define CHECK(cond) do { \
	chequeos++; \
	if (!(cond)) { \
		fallos++; \
		std::printf("  FALLA %s:%d  %s\n", __FILE__, __LINE__, #cond); \
	} \
} while (0)

#define CERCA(a, b, tol) CHECK(std::fabs((double)(a) - (double)(b)) <= (tol))

#define FIN(nombre) do { \
	std::printf("%-12s %3d chequeos, %d fallos\n", nombre, chequeos, fallos); \
	return fallos ? 1 : 0; \
} while (0)

#endif // PRUEBA_H
