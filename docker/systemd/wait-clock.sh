#!/bin/sh
# Waits until chrony has set this board's clock from real time. No time limit: braco.service runs it under `timeout`.
#
# waitsync alone is not enough on the Pi: with no internet the Jetson still serves its own clock (`local stratum 10`),
# even one that was never set, and the Pi counts as synced to it. So the stratum must also be below 10: about 3 on the
# Jetson and 4 on the Pi when the time comes from the internet, 11 on the Pi when it is only the Jetson's own clock.

synced() {
    chronyc waitsync 1 0.1 0 1 >/dev/null 2>&1 || return 1    # 1 try, less than 0.1 s left to correct
    stratum=$(chronyc -c tracking 2>/dev/null | cut -d, -f3)
    [ "${stratum:-10}" -lt 10 ]
}

until synced; do sleep 1; done
