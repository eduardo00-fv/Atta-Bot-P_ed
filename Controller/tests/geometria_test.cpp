#include "AttaBot/src/comun/geometria.h"
#include "prueba.h"

int main() {
	CERCA(CalculateDistance(0, 0, 3, 4), 5, 1e-6);
	CERCA(CalculateDistance(-10, 7, -10, 7), 0, 1e-6);

	CERCA(NormalizeAngle(190), -170, 1e-4);
	CERCA(NormalizeAngle(-190), 170, 1e-4);
	CERCA(NormalizeAngle(180), 180, 1e-4);
	CERCA(NormalizeAngle(-180), -180, 1e-4);
	CERCA(NormalizeAngle(725), 5, 1e-3);
	CERCA(NormalizeAngle(-725), -5, 1e-3);

	Pose p(1, 2, 3);
	CHECK(p.x == 1 && p.y == 2 && p.angle == 3);

	FIN("geometria");
}
