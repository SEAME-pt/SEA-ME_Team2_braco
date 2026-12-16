# mk/dev.mk - working on the code, in the `dev` container: shell run build test sim-gui gaze-gui rviz-gui camera-gui
# camera-calibrate moveit urdf, plus clean.
#
# `dev` is the same image as the system, with the workspace mounted at /ws, so a build here is what the system runs
# after `make restart`. PC: started by `make up` or by these commands, and kept up. Jetson: a throw-away container
# per command (`run --rm`), gone when the command ends.

.PHONY: shell run build test sim-gui gaze-gui rviz-gui camera-gui camera-calibrate moveit urdf clean

##@ Development (in the dev container)

shell: _image _dev_up ## Open a shell in dev (ROS and the workspace sourced; one per terminal)
	$(DEV_SHELL)

run: _image _dev_up ## Run CMD in dev: make run CMD='ros2 topic list'
	@test -n "$$BRACO_CMD" || { echo "usage: make run CMD='ros2 topic list'" >&2; exit 2; }
	$(call dev_cmd) bash -c "$$BRACO_CMD"

build: _image _dev_up ## colcon build of ros2_ws/src (COLCON_ARGS=...; make restart to run it)
	$(call dev_cmd,$(BUILD_ENV)) $(COLCON)
	@touch $(BUILD_STAMP) $(REBUILT)

test: _image _dev_up ## colcon test, then the results (unit tests and ament lint checks; PC only)
	@[ "$(ROLE)" != jetson ] || { echo "the Jetson builds without tests (BUILD_TESTING=OFF): run make test on the PC, or make ci-ros" >&2; exit 1; }
	$(call dev_cmd) bash -c 'colcon test --base-paths $(WS_BASE_PATHS) && colcon test-result --verbose'

# Windows on the simulation the `sim` container already runs (its GZ_PARTITION), not a second simulation: a second
# gazebo.launch.py on the same ROS domain fights it for /clock and /controller_manager. In the background: make returns
# at once, closing a window ends its process, closing them leaves the simulation running. Each one opens only once.
# Their output goes to ~/.ros/log in dev.
SIM_GZ_ENV := -e GZ_PARTITION=braco-sim \
              -e GZ_SIM_RESOURCE_PATH=/ws/install/braco_description/share:/ws/install/braco_simulation/share/braco_simulation/models
GAZE_GUI := ros2 launch braco_simulation gazebo_gui.launch.py
RVIZ_GUI := ros2 launch braco_moveit_config rviz.launch.py
define gui_checks
	@[ "$(ROLE)" = pc ] || { echo "$@: the simulation runs on the PC" >&2; exit 1; }
	@[ -n "$$($(COMPOSE) ps -q --status running sim)" ] || { echo "sim is not running: make up SIM=1 first" >&2; exit 1; }
endef
# $(1): the command, $(2): extra options of exec
define gui_start
	@if $(COMPOSE) exec -T $(DEV) pgrep -f '$(1)' >/dev/null; then echo "$@: already open"; \
	else $(COMPOSE) exec -d $(2) $(DEV) ros_entrypoint.sh $(1) && echo "$@: opening in the background (close the window to end it)"; fi
endef

gaze-gui: _image _dev_up ## PC: open the Gazebo window on the running simulation, in the background
	$(gui_checks)
	$(call gui_start,$(GAZE_GUI),$(SIM_GZ_ENV))

rviz-gui: _image _dev_up ## PC: open RViz + MoveIt on the running simulation, in the background (needs SIM_MOVEIT=true)
	$(gui_checks)
	@$(COMPOSE) exec -T sim pgrep -f moveit_ros_move_group/move_group >/dev/null || { \
	  echo "move_group is not running: set SIM_MOVEIT=true in docker/.env, then make restart SIM=1" >&2; exit 1; }
	$(call gui_start,$(RVIZ_GUI))

sim-gui: gaze-gui rviz-gui ## PC: open both windows on the running simulation, in the background (make up SIM=1 first)

# View only: the real arm's domain, or SIM=1 the simulation's (simulated time)
CAMERA_RVIZ := /ws/install/braco_camera/share/braco_camera/rviz/camera.rviz
CAMERA_GUI   = rviz2 -d $(CAMERA_RVIZ) --ros-args -p use_sim_time:=$(if $(filter 1,$(SIM)),true,false)
camera-gui: _image _dev_up ## PC: RViz with the camera image and frames on the arm model, in the background (SIM=1: the simulation)
ifeq ($(SIM),1)
	$(gui_checks)
	$(call gui_start,$(CAMERA_GUI))
else
	@[ "$(ROLE)" = pc ] || { echo "$@: RViz runs on the PC" >&2; exit 1; }
	$(call gui_start,$(CAMERA_GUI),-e ROS_DOMAIN_ID=$(ARM_ROS_DOMAIN_ID))
endif

# The real camera only, on the arm's domain. In the foreground: Esc in the window ends it. SIZE/SQUARE: the board
# (defaults in braco_camera's calibrate script).
camera-calibrate: _image _dev_up ## PC: calibrate the real camera with a chessboard (SIZE=7x7 SQUARE=0.025), into ros2_ws/log/camera_calibration
	@[ "$(ROLE)" = pc ] || { echo "$@: the calibrator runs on the PC" >&2; exit 1; }
	$(call dev_cmd,-e ROS_DOMAIN_ID=$(ARM_ROS_DOMAIN_ID) $(if $(SIZE),-e SIZE=$(SIZE)) $(if $(SQUARE),-e SQUARE=$(SQUARE))) \
	  ros2 run braco_camera calibrate

# MoveIt on the real arm runs only on the Pi, in `mission` (ADR-0007, #166): a second move_group on the arm's domain
# (a PC's) could send goals to arm_controller too, which drops the running goal for the newest. The PCs never see
# the Pi's nodes (cable only), so no domain check could catch it. The target stays to say where MoveIt went.
moveit: ## Refuses: MoveIt on the real arm runs in the Pi's mission (make up there); a PC's, on make up SIM=1
	@echo "$@: MoveIt on the real arm runs only on the Pi, in the mission container: make up there, make web for the page." >&2
	@echo "$@: on a PC, MoveIt runs on the simulation: make up SIM=1 (SIM_MOVEIT=true), then make rviz-gui." >&2
	@exit 1

# The web page's 3D arm reads a plain URDF: a browser cannot run xacro. The file is tracked, so the page needs no ROS;
# test_urdf.py fails when it is older than the xacro. With the gripper's linkage: the page moves the fingers. Through a temporary file: a failed xacro leaves the old one.
WEB_URDF := $(WS_DIR)/src/braco_description/urdf/braco.urdf

urdf: _image _dev_up ## Regenerate braco.urdf (the web page's 3D arm) from the xacro, after a change to the model
	@$(call dev_cmd) xacro /ws/src/braco_description/urdf/braco.urdf.xacro gripper_actuated:=true > $(WEB_URDF).tmp \
	  && mv $(WEB_URDF).tmp $(WEB_URDF) || { rm -f $(WEB_URDF).tmp; exit 1; }
	@echo "wrote $(WEB_URDF)"

clean: _role ## Delete colcon's build/ install/ log/ and the ROS logs (~/.ros/log, here and in the containers)
	rm -rf $(WS_DIR)/build $(WS_DIR)/install $(WS_DIR)/log $(HOME)/.ros/log
	@if docker image inspect $(IMAGE) >/dev/null 2>&1; then \
	  $(COMPOSE) run --rm --no-deps -T $(DEV) bash -c 'rm -rf "$$HOME/.ros/log"' && echo "cleared ~/.ros/log in the containers"; fi

# ---- host venv for the page's tests (mk/ci.mk) -----------------------------------------------
# The page and its tests only need web/requirements*.txt (no arm library, no ROS), so they also work where
# requirements-dev.txt (pymycobot, numpy) cannot be installed.
$(VENV)/bin/python:
	$(PYTHON) -m venv $(VENV)
	$(PIP) install --upgrade pip

$(VENV)/.web-installed: $(VENV)/bin/python web/requirements.txt
	$(PIP) install -r web/requirements.txt
	touch $@

$(VENV)/.web-test-installed: $(VENV)/.web-installed web/requirements-test.txt
	$(PIP) install -r web/requirements-test.txt
	touch $@
