// Estado de la navegacion del enjambre: congregacion, formaciones y MEET, la
// dispersion con su lista de vecinos, y el navegador reactivo hacia un objetivo.
//
// No toca hardware: se compila y se prueba en la PC (Controller/tests).

#ifndef ENJAMBRE_REACTIVA_H
#define ENJAMBRE_REACTIVA_H

#include <Arduino.h>
#include "../comun/geometria.h"

//******************************************************************************
// Estado de la congregacion, la formacion y MEET.
//
// El pedido de pose a la Base se da por perdido tras requestTimeout: la
// respuesta llega en unos 30 ms o no llega, y esperar mas solo deja al robot
// quieto. El slot (slotX, slotY) es la etapa final; antes se pasa por un
// waypoint de aproximacion (stagingDone indica que ya se llego a el). El angulo
// del slot se fija una sola vez (slotAngleSet) para que no salte de lado en
// camino, y con un solo seguidor solo cuando hay una pose propia posterior al
// comando (poseFresh), porque sale del rumbo lider→robot. formationShape vacia
// o "circulo" es la congregacion en anillo; "linea" y "cuna" son formaciones, y
// formationAxis gira la fila.
//******************************************************************************
struct CongregationState {
	String leaderID = "-1";
	bool isLeader = false;
	bool positionReceived = false;
	bool hasGlobalTarget = false;
	float globalTargetX = 0;
	float globalTargetY = 0;
	unsigned long lastRequestTime = 0;
	bool waitingForResponse = false;
	const unsigned long requestTimeout = 1500;
	int followerIndex = 0;
	int totalFollowers = 1;
	float parkingDist = 300;
	float slotX = 0, slotY = 0;
	bool stagingDone = false;
	float slotAngle = 0;
	float slotRadius = 300;
	bool slotAngleSet = false;
	bool poseFresh = false;
	String formationShape = "";
	float  formationAxis  = 0;

	//**************************************************************************
	// Termina la congregacion y vuelve todo a su valor inicial.
	//**************************************************************************
	void Reset() {
		leaderID = "-1";
		isLeader = false;
		positionReceived = false;
		hasGlobalTarget = false;
		globalTargetX = 0;
		globalTargetY = 0;
		lastRequestTime = 0;
		waitingForResponse = false;
		followerIndex = 0;
		totalFollowers = 1;
		slotX = 0;
		slotY = 0;
		stagingDone = false;
		slotAngle = 0;
		slotRadius = 300;
		slotAngleSet = false;
		poseFresh = false;
		formationShape = "";
		formationAxis  = 0;
	}

	//**************************************************************************
	// @return true si hay una congregacion en curso.
	//**************************************************************************
	bool IsActive() {
		return leaderID != "-1";
	}

	//**************************************************************************
	// @return true si se espera una pose y ya paso requestTimeout.
	//**************************************************************************
	bool HasTimedOut() {
		return waitingForResponse && (millis() - lastRequestTime > requestTimeout);
	}

	//**************************************************************************
	// Anota que se pidio una pose a la Base.
	//**************************************************************************
	void StartRequest() {
		lastRequestTime = millis();
		waitingForResponse = true;
	}

	//**************************************************************************
	// Da por cerrado el pedido de pose en curso.
	//**************************************************************************
	void CompleteRequest() {
		waitingForResponse = false;
		lastRequestTime = 0;
	}
};


//******************************************************************************
// Estado de la dispersion del enjambre (DISPERSE|mm) y lista de vecinos.
//
// Cada robot se aleja de sus vecinos hasta tener al mas cercano a target mm
// (target 0 = inactivo); ver MaybeDisperseHop. La distancia al vecino mas
// cercano se filtra con la mediana de las ultimas dminWindow lecturas, para que
// el temblor de la camara no confirme ni cancele la llegada. La lista de vecinos
// del ultimo NEIGHBOR_POSITIONS la usa tambien MEET; la pose propia de ese mismo
// mensaje se guarda aparte (selfX, selfY) porque el reparto de slots tiene que
// correrse sobre el MISMO barrido en todos los robots.
//
// maxNeighbors = 11 admite enjambres de hasta 12 robots. Si el enjambre es mas
// grande, cada robot conserva vecinos distintos y el reparto de MEET deja de
// coincidir entre ellos, sin ningun aviso.
//******************************************************************************
struct DisperseState {
	static const int maxNeighbors = 11;
	static const int dminWindow = 3;
	float target  = 0;
	bool  settled = false;
	int   blocked = 0;
	float dminHist[dminWindow] = {0, 0, 0};
	int   dminIdx = 0;
	int   dminCount = 0;
	String nId[maxNeighbors];
	float  nX[maxNeighbors];
	float  nY[maxNeighbors];
	int    nCount = 0;
	float  selfX = 0, selfY = 0;
	bool   selfSeen = false;

	//**************************************************************************
	// @return true si hay una dispersion en curso.
	//**************************************************************************
	bool IsActive() {
		return target > 0;
	}

	//**************************************************************************
	// Termina la dispersion y olvida vecinos y lecturas.
	//**************************************************************************
	void Reset() {
		target = 0;
		settled = false;
		blocked = 0;
		dminIdx = 0;
		dminCount = 0;
		nCount = 0;
		selfSeen = false;
	}

	//**************************************************************************
	// Agrega una lectura de distancia al vecino mas cercano y devuelve la
	// mediana de las ultimas dminWindow.
	//
	// Con menos lecturas devuelve la unica o, con dos, la mayor, igual que la
	// replica de la simulacion.
	//
	// @param dmin Distancia al vecino mas cercano, en mm.
	//
	// @return La distancia filtrada, en mm.
	//**************************************************************************
	float SmoothDmin(float dmin) {
		dminHist[dminIdx] = dmin;
		dminIdx = (dminIdx + 1) % dminWindow;
		if (dminCount < dminWindow) {
			dminCount++;
		}
		float v[dminWindow] = { dminHist[0], dminHist[1], dminHist[2] };
		for (int i = 1; i < dminCount; i++) {
			float key = v[i];
			int j = i - 1;
			while (j >= 0 && v[j] > key) {
				v[j + 1] = v[j];
				j--;
			}
			v[j + 1] = key;
		}
		return v[dminCount / 2];
	}
};


//******************************************************************************
// Estado del navegador reactivo, que sirve a GT, a la congregacion y a las
// formaciones.
//
// En cada paso (ReactiveNavStep) apunta al objetivo, lo sesga si los IR ven un
// obstaculo, encola TURN+WAIT+MOVE+WAIT+REQUEST_POSITION y espera la pose nueva
// para repetir. El objetivo puede ser fijo (GT) o moverse (el slot de una
// congregacion con el lider en movimiento). pendingInit marca el tiempo entre el
// comando y la primera pose. Los parametros se ajustan con NAV_CONFIG:
// realignThreshold tiene que quedar por encima del ruido angular del ArUco
// (sigma de unos 4 grados), o el robot gira por ruido; goalDeadband evita
// re-apuntar cada vez que el ruido de la pose del lider corre el goal unos mm.
// Pasado maxNavTime la navegacion se abandona.
//******************************************************************************
struct ReactiveNav {
	bool  isActive    = false;
	bool  pendingInit = false;
	float goalX = 0, goalY = 0;

	float arrivalThreshold  = 50;
	float segmentDistance   = 250;
	float avoidSegment      = 120;
	float avoidFrontAngle   = 90.0f;
	float avoidSideAngle    = 35.0f;
	float realignThreshold  = 12.0f;
	float goalDeadband      = 40.0f;

	unsigned long startTime = 0;
	const unsigned long maxNavTime = 180000;

	//**************************************************************************
	// Arranca la navegacion hacia un objetivo.
	//
	// @param gx Coordenada x del objetivo, en mm.
	// @param gy Coordenada y del objetivo, en mm.
	//**************************************************************************
	void Start(float gx, float gy) {
		goalX = gx;
		goalY = gy;
		isActive    = true;
		pendingInit = false;
		startTime   = millis();
	}

	//**************************************************************************
	// Termina la navegacion.
	//**************************************************************************
	void Reset() {
		isActive    = false;
		pendingInit = false;
		goalX = 0;
		goalY = 0;
	}

	//**************************************************************************
	// @param x Posicion x actual, en mm.
	// @param y Posicion y actual, en mm.
	//
	// @return true si el robot esta a menos de arrivalThreshold del objetivo.
	//**************************************************************************
	bool HasReached(float x, float y) const {
		return CalculateDistance(x, y, goalX, goalY) < arrivalThreshold;
	}

	//**************************************************************************
	// @return true si la navegacion lleva mas de maxNavTime.
	//**************************************************************************
	bool HasTimedOut() const {
		return (millis() - startTime) > maxNavTime;
	}
};

#endif // ENJAMBRE_REACTIVA_H
