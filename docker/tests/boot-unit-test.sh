#!/usr/bin/env bash
# Tests the braco.service that make boot-on installs (make lint): rendered by `make _unit` for the Jetson and the
# Pi, without sudo or systemd. The Jetson starts `real` with compose.yml alone and parks before it stops; the Pi
# starts `mission` with compose/rasp.yml (ROS 2 only over the cable) and never parks (no arm_driver there).
set -uo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
fails=0

# The unit without its header comment (it names the @...@ fields and the park)
render() { COMPOSE_PROFILES=$1 "${MAKE:-make}" -s --no-print-directory -C "$ROOT" _unit 2>&1 | grep -v '^#'; }
check() {    # check NAME: the exit status of the command before it
    if [ "$2" -eq 0 ]; then echo "  [ ok ] $1"; else echo "  [FAIL] $1"; fails=1; fi
}
has() { grep -qxE "$2" <<<"$1"; }

unit=$(render jetson)
has "$unit" 'ExecStart=.* compose up -d real';                                     check "jetson: starts real" $?
has "$unit" 'ExecStop=-.* compose exec -T real .* ros2 run braco_bringup park';    check "jetson: parks before it stops" $?
has "$unit" 'ExecStop=.* compose stop real';                                       check "jetson: stops real" $?
! grep -q '@[A-Z]*@' <<<"$unit";                                                   check "jetson: every @...@ filled" $?

unit=$(render rasp)
files='-f compose.yml -f compose/rasp.yml'
has "$unit" "ExecStart=.* compose $files up -d mission";                           check "rasp: starts mission over the cable" $?
has "$unit" "ExecStop=.* compose $files stop mission";                             check "rasp: stops mission" $?
has "$unit" "ExecStop=.* compose $files rm --force mission";                       check "rasp: removes mission" $?
! grep -q 'park' <<<"$unit";                                                       check "rasp: no park" $?
! grep -q '@[A-Z]*@' <<<"$unit";                                                   check "rasp: every @...@ filled" $?
dir=$(sed -n 's/^WorkingDirectory=//p' <<<"$unit")
[ -f "$dir/compose.yml" ] && [ -f "$dir/compose/rasp.yml" ];                       check "rasp: its compose files exist" $?

[ "$fails" -eq 0 ] && echo "  braco.service: all tests pass"
exit "$fails"
