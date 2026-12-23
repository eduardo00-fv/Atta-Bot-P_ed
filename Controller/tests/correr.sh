#!/bin/bash
# Compila y corre en la PC las pruebas del firmware: los modulos de
# src/<modulo>/ por separado y, en firmware_test, el sketch entero con hardware
# falso.
# Uso: Controller/tests/correr.sh   (desde cualquier carpeta)
#
# -Wno-reorder: PidController inicializa sus miembros en otro orden que el
# declarado; es benigno.
set -u
T=$(cd "$(dirname "$0")" && pwd)
C=$(dirname "$T")
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT

una() {
	local n avisos
	n=$(basename "$1" .cpp)
	avisos="-Wall -Wextra -Werror -Wno-reorder"
	# El sketch entero trae avisos ya conocidos y necesita las bibliotecas falsas,
	# que los modulos sueltos no tienen que ver.
	if [ "$n" = firmware_test ]; then
		avisos="-w -I$T/stubs/firmware"
	fi
	if ! g++ -std=c++17 $avisos -I"$T/stubs" -I"$C" -I"$T" "$1" -o "$OUT/$n" 2> "$OUT/$n.err"; then
		cat "$OUT/$n.err"
		echo "$n: NO COMPILA"
		return 1
	fi
	timeout 60 "$OUT/$n"
}

pids=()
for f in "$T"/*_test.cpp; do
	una "$f" > "$OUT/$(basename "$f").log" 2>&1 &
	pids+=($!)
done
fallo=0
for p in "${pids[@]}"; do
	wait "$p" || fallo=1
done
cat "$OUT"/*.log
exit $fallo
