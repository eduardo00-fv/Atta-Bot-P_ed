#!/bin/bash
# Compila y corre en la PC las pruebas de la logica sin hardware (src/<modulo>/*.h).
# Uso: Controller/tests/correr.sh   (desde cualquier carpeta)
#
# -Wno-reorder: PidController inicializa sus miembros en otro orden que el
# declarado; es benigno y se arregla cuando movimiento tenga su .cpp.
set -u
T=$(cd "$(dirname "$0")" && pwd)
C=$(dirname "$T")
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
fallo=0
for f in "$T"/*_test.cpp; do
	n=$(basename "$f" .cpp)
	if ! g++ -std=c++17 -Wall -Wextra -Werror -Wno-reorder -I"$T/stubs" -I"$C" -I"$T" "$f" -o "$OUT/$n"; then
		echo "$n: NO COMPILA"
		fallo=1
		continue
	fi
	"$OUT/$n" || fallo=1
done
exit $fallo
