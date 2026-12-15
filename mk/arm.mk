# mk/arm.mk - the real arm, through the running `real` container (Jetson): idle zero park rest resume temps bench fault.
#
# These run inside the system container (ROS sourced, workspace mounted), so nothing has to be stopped and the
# serial port keeps its single owner, arm_driver.

.PHONY: idle zero park rest resume temps bench fault _system_up

##@ Arm (Jetson, with the system up)

idle: _jetson _system_up ## Start: leave rest mode and move the arm to the idle pose (zero, joint 5 at 40 deg)
	$(SYS_EXEC) ros2 run braco_bringup idle

zero: _jetson _system_up ## Leave rest mode and move the arm to the zero pose (all joints at 0)
	$(SYS_EXEC) ros2 run braco_bringup zero

park: _jetson _system_up ## Fold the arm, release the joints and enter rest mode (temperatures keep being read)
	$(SYS_EXEC) ros2 run braco_bringup park

rest: _jetson _system_up ## Rest mode on: motion refused, temperatures keep being published
	$(SYS_EXEC) ros2 service call /arm/set_read_only std_srvs/srv/SetBool "{data: true}"

resume: _jetson _system_up ## Release a STOP (3 s after it) and leave rest mode; nothing moves (joints stay free until idle or power_on)
	@out=$$($(SYS_EXEC) ros2 service call /arm/release_stop std_srvs/srv/Trigger); echo "$$out"; \
	  case "$$out" in *success=True*) ;; *) echo "resume: STOP still latched, rest mode left on" >&2; exit 1 ;; esac
	$(SYS_EXEC) ros2 service call /arm/set_read_only std_srvs/srv/SetBool "{data: false}"

temps: _jetson _system_up ## Print the servo temperatures once (works in rest mode)
	$(SYS_EXEC) ros2 topic echo --once /arm/servo_temperatures

bench: _jetson _system_up ## Bench test of control and auto-rest (scripts/bench.sh; asks before moving the arm)
	BENCH_EXEC="env $(SYS_EXEC)" scripts/bench.sh

# The fault rehearsal, faults injected one by one; the results table goes to ros2_ws/bags/fault/results.md (safety.md §10)
# Always exec -T: fault.sh reads the answers itself and gives docker exec /dev/null, which fails with a TTY asked for
fault: _jetson _system_up ## Fault rehearsal: kill nodes, cut the network, bad data, STOP during each (scripts/fault.sh; asks before moving; ONLY="7": those sections)
	FAULT_EXEC="env $(COMPOSE) exec -T $(SYSTEM) ros_entrypoint.sh" FAULT_WEB_PORT=$(WEB_PORT) FAULT_ONLY="$(ONLY)" \
	  FAULT_WEB_RESTART="$(if $(WEB_CONTAINER),env $(COMPOSE) exec -T -e ARM_SOURCE=$(WEB_SOURCE) $(WEB_CONTAINER) ros_entrypoint.sh bash /opt/braco/web/restart.sh)" \
	  scripts/fault.sh

_system_up: _role
	@[ -n "$$($(COMPOSE) ps -q --status running $(SYSTEM) 2>/dev/null)" ] || { echo "the system is not running: make up" >&2; exit 1; }
