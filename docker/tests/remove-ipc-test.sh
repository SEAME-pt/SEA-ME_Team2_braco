#!/usr/bin/env bash
# Tests the RemoveIPC part of make setup and make doctor (make lint): the Jetson's logind must not delete the
# containers' shared memory when the last SSH session closes. The value logind uses and sudo are replaced through
# make variables (sudo only prints the command), so nothing on this machine changes.
set -uo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
fails=0

# run GET TARGET: make TARGET as the Jetson, where the command GET gives logind's RemoveIPC
run() {
    COMPOSE_PROFILES=jetson "${MAKE:-make}" -s --no-print-directory -C "$ROOT" FORCE=1 \
        REMOVE_IPC_GET="$1" SUDO="echo sudo" "$2" 2>&1
}
check() {    # check NAME STATUS
    if [ "$2" -eq 0 ]; then echo "  [ ok ] $1"; else echo "  [FAIL] $1"; fails=1; fi
}
has() { grep -q -- "$2" <<<"$1"; }

grep -qx 'RemoveIPC=no' "$ROOT/docker/systemd/logind-braco.conf";    check "the file turns RemoveIPC off" $?

out=$(run 'echo b true' _logind)
has "$out" 'sudo install .*docker/systemd/logind-braco.conf /etc/systemd/logind.conf.d/braco.conf'
check "setup, RemoveIPC on: installs the file" $?
has "$out" 'sudo systemctl kill -s HUP systemd-logind';              check "setup, RemoveIPC on: logind reads it again" $?
out=$(run 'echo b false' _logind)
! has "$out" .;                                                      check "setup, RemoveIPC off: changes nothing" $?

# The other checks of doctor depend on this machine: only the RemoveIPC line matters here
out=$(run 'echo b false' doctor)
has "$out" '\[ ok \] RemoveIPC is off';                              check "doctor, RemoveIPC off: ok" $?
out=$(run 'echo b true' doctor)
has "$out" '\[warn\] RemoveIPC is on.*make setup';                   check "doctor, RemoveIPC on: warns" $?
out=$(run false doctor)
has "$out" '\[warn\] could not read RemoveIPC';                      check "doctor, value not readable: warns" $?

[ "$fails" -eq 0 ] && echo "  RemoveIPC: all tests pass"
exit "$fails"
