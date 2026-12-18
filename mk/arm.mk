# mk/arm.mk - the real arm, through the running `real` container (Jetson): zero park release lock rest resume temps bench fault.
#
# These run inside the system container (ROS sourced, workspace mounted), so nothing has to be stopped and the
# serial port keeps its single owner, arm_driver.

.PHONY: zero park release lock rest resume temps bench fault _system_up

##@ Arm (Jetson, with the system up)

zero: _jetson _system_up ## Leave rest mode and move the arm to the zero pose
	$(SYS_EXEC) ros2 run braco_bringup zero

park: _jetson _system_up ## Fold the arm, release the joints and enter rest mode (temperatures keep being read)
	$(SYS_EXEC) ros2 run braco_bringup park

# Nothing moves and rest mode stays off: the arm is held by hand. J given but empty (`make release J=`) is an error, not
# "all": it would drop the whole arm. `ros2 service call` ends with 0 on a refusal too, so the answer is read.
ifeq ($(origin J),undefined)
RELEASE_ASK  = All six joints go loose and the arm falls. Is someone holding it?
RELEASE_CALL = /arm/release_servos std_srvs/srv/Trigger
else
RELEASE_ASK  = Joint $(J) goes loose and what it carries falls. Is someone holding it?
RELEASE_CALL = /arm/release_joint braco_interfaces/srv/ReleaseJoint "{joint: $(J), release: true}"
endif
release: _jetson _system_up ## Free the joints to move them by hand, without parking: all, or one with J=4. Asks first: hold the arm (make lock holds it again)
	@case '$(origin J):$(J)' in undefined:|*:[1-6]) ;; *) echo "release: J is one joint, 1 to 6 (got '$(J)')" >&2; exit 1 ;; esac
	$(call confirm,$(RELEASE_ASK))
	@out=$$($(SYS_EXEC) ros2 service call $(RELEASE_CALL)); echo "$$out"; \
	  case "$$out" in *success=True*) ;; *) echo "release: refused, the reason is above" >&2; exit 1 ;; esac

lock: _jetson _system_up ## Lock every joint where it is now, after make release; nothing moves
	@out=$$($(SYS_EXEC) ros2 service call /arm/power_on std_srvs/srv/Trigger); echo "$$out"; \
	  case "$$out" in *success=True*) ;; *) echo "lock: refused, keep holding the arm; the reason is above" >&2; exit 1 ;; esac

rest: _jetson _system_up ## Rest mode on: motion refused, temperatures keep being published
	$(SYS_EXEC) ros2 service call /arm/set_read_only std_srvs/srv/SetBool "{data: true}"

resume: _jetson _system_up ## Release a STOP (3 s after it) and leave rest mode; nothing moves (joints stay free until zero or power_on)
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
