# Etapa 0 del paso a módulos: lista de pruebas en el lab

Las pruebas de PC (`correr.sh`) cubren la lógica, la NVS y la red contra stubs.
Lo que no cubren es el robot de verdad: radio, OTA, motores, sensores, IMU y la
Base. Esta lista se corre en **un** robot calibrado con dos firmwares y se
comparan los resultados:

- **A**: `d42f176`, el último commit antes de los módulos.
- **B**: la rama `modulos-enjambre`, con las etapas 1 y 2 y el arreglo del WiFi.

Si A y B dan lo mismo (salvo la prueba 12, que B tiene que arreglar), se puede
seguir con la etapa 3, que es la primera que cambia el código por dentro.

## Antes de ir

1. `Controller/tests/correr.sh` en verde.
2. `secretos.h` en la máquina del lab (`cp secretos.ejemplo.h secretos.h` y
   completarlo). Sin él, B no compila.
3. Compilar los dos **sin subir** y anotar el tamaño (`Sketch uses ...`). Cada
   uno queda en su carpeta `build/`, que es donde lo busca `OTA.py`:

   ```sh
   FQBN=esp32:esp32:esp32:PartitionScheme=min_spiffs
   git worktree add --detach ../Atta-Bot-A d42f176    # junto al repo; se borra con git worktree remove
   cd ../Atta-Bot-A/Controller/AttaBot && arduino-cli compile --fqbn $FQBN --build-path build .   # A
   cd <repo>/Controller/AttaBot && arduino-cli compile --fqbn $FQBN --build-path build .           # B
   ```

   A todavía tiene la red dentro del código, así que compila sin `secretos.h`.
   En el lab se sube lo ya compilado con `python3 OTA.py <n>` desde la carpeta
   de A o de B; `<n>` es el último número de la IP del robot (101 = .101). Si
   el robot no tiene A al llegar, subirlo primero.
4. Elegir el robot: uno con la calibración al día (PPR, yaw, color) y la tapa
   de 76 mm. Anotar su id y su IP.

## La lista

Correr todo con A, flashear B por OTA y correr todo con B. Al final quedarse
con B (o volver a A si algo falló). `<id>` es el id del robot en la Base.

| # | Qué | Cómo | Qué anotar | A | B |
|---|---|---|---|---|---|
| 1 | Arranque | USB, monitor serie a 115200, `RESET` | Que estén los pasos [1] a [11] y `=== SETUP COMPLETO ===`. Copiar las líneas de PPR, yaw scale, umbral IR, color k, balance de blancos, PID y bias de la IMU | | |
| 2 | Calibración cargada | comparar las líneas de la prueba 1 entre A y B | Tienen que ser **idénticas**: si no, `configuracion` lee distinto la NVS | | |
| 3 | OTA | flashear B **desde** A por `OTA.py`; al final, volver a A desde B y otra vez a B | Que suba las tres veces | | |
| 4 | Registro y UDP | `<id>.CONFIG\|SAVE\|<id>`, después `<id>.GET_STATUS` | Que la Base registre al robot y llegue el estado completo | | |
| 5 | Consola serie | por USB: `GET_STATUS` | Que conteste por serie **y** a la Base (contesta a la IP que fijó `CONFIG\|START` al registrar; tras un `RESET` hay que registrarlo otra vez) | | |
| 6 | Motores | `<id>.SELFTEST` | Pulsos por rueda y sentido; tienen que parecerse entre A y B | | |
| 7 | Movimiento | `<id>.MOVE\|500`, `<id>.TURN\|90` cuatro veces, `<id>.MOVE\|-500` | Pose antes y después con `BASE.STATUS`; error de distancia y de ángulo | | |
| 8 | Guardar en NVS | `<id>.GET_STATUS` para ver los valores vigentes; después, **con esos mismos valores**: `<id>.NAV_CONFIG\|YAW_SCALE\|<v>\|SAVE`, `<id>.SENSOR_THRESHOLD\|C\|<v>\|SAVE`, `<id>.COLOR_K\|<k>\|SAVE`, `<id>.SETPPR\|<ppr>\|SAVE`; `RESET` y repetir la prueba 1 | Que los valores sobrevivan al reinicio y no cambien. Con los mismos valores no se toca la calibración | | |
| 9 | Sensores | `<id>.COLOR_READ` sobre el patrón blanco; acercar la mano a cada IR | RGBC y que dispare cada IR | | |
| 10 | Navegación + EKF | `<id>.GT\|<x>\|<y>` a un punto con un obstáculo en el camino | Que llegue y evada; después `analyze_logs.py --session <tag> --ekf` | | |
| 11 | Caminata | `<id>.RANDOMW\|120` | Que camine 2 min evadiendo sin trabarse; `analyze_logs.py --session <tag> --vis` | | |
| 12 | **Caída del WiFi** | durante `<id>.RANDOMW\|120`, apagar el AP unos 20 s y volver a prenderlo | **B**: frena y parpadea en cian, reconecta, apaga el LED y vuelve a contestar `GET_STATUS`. **A**: el bug, sigue andando con el último PWM. Con A, hacerlo **con las ruedas en el aire** | | |
| 13 | Enjambre (opcional) | 3 robots con B: `BROADCAST.MEET\|<x>\|<y>` | Que congreguen; `analyze_logs.py --session <tag> --congregation --target <x>,<y>` | | |

## Si algo da distinto

Anotar en qué prueba, con el log de serie y la sesión de la Base, y **no**
seguir con la etapa 3 hasta entenderlo. Lo que cambió en B está en los commits
`c563fc7` a `87c7131`; las pruebas 1-5 y 8 tocan lo que movió la etapa 2
(`configuracion` y `red`), y el resto debería salir igual porque el ensamblador
de esas partes no cambió.
