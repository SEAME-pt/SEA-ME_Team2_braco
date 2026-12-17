# mk/ci.mk - what .github/workflows/ci.yml runs, reproducible here: ci ci-ros lint format format-check.
#
#   host job   make ci       format check, lint, web page tests (in CI one step each: make format-check, make lint,
#                            make web-test)
#   ros job    make ci-ros   rosdep, colcon build and colcon test of ros2_ws/src (make ci-image builds its image)
#              make cppcheck cppcheck on the C++ packages (same image)
#              make tidy     clang-tidy on the C++ packages, from the ci-ros build (same image)
#   coverage   make coverage the GoogleTests (built with --coverage, gcovr) and pytests (pytest-cov) only, with an
#                            80% floor on the C++ and on the ROS Python, launch files included (same image)
#
# No robot and no display needed.

# The `ros` job builds the workspace in a throw-away container from the Dockerfile's `ci` stage: `base` (everything
# the packages depend on, without the GUI/Gazebo layers of the PC image) plus clang-tidy, gcovr, pytest-cov and
# MoveIt 2 (braco_moveit_config's launch test). The image's user gets your UID/GID so the bind-mounted ros2_ws stays
# writable (GitHub runners are UID 1001).
# ci.yml builds the same image with docker/build-push-action (layer cache): keep its target and build-args in step.
# CI caches ros2_ws/build, where test results live: delete the old ones first, or a removed test would still count.
# colcon test exits 0 even when tests fail; colcon test-result is what fails the job.
CI_TARGET ?= ci
CI_IMAGE  ?= $(IMAGE_PREFIX)/ci:$(IMAGE_TAG)
CI_ROS_SH := set -e; rosdep update --rosdistro "$$ROS_DISTRO" >/dev/null 2>&1 || echo "rosdep update failed - using the rosdep cache from the image"; \
             sudo apt-get update -qq; rosdep install --from-paths $(WS_BASE_PATHS) --ignore-src -y; \
             $(COLCON); \
             colcon test-result --delete-yes >/dev/null 2>&1 || true; \
             colcon test --base-paths $(WS_BASE_PATHS); colcon test-result --verbose
CI_RUN_OPTS := --rm -e CCACHE_DIR=/ws/.ccache -e CCACHE_MAXSIZE=500M -v $(CURDIR)/$(WS_DIR):/ws
CI_RUN = docker run $(CI_RUN_OPTS) $(CI_IMAGE)

# coverage: a Debug build with --coverage in its own tree, ros2_ws/coverage/ - not in build/, where it would replace
# ci-ros's cached build and colcon test-result would count its tests twice. --cmake-args replaces the cmake-args of
# colcon-defaults.yaml, so the ccache launchers are repeated. gcov adds to the .gcda counters of the last run: they
# are deleted first. A .gcno whose object the build no longer compiles (a source moved or removed since the last
# local run) would count as uncovered lines: it is deleted when compile_commands.json does not list that object.
# Only the gtest and pytest labels run (no linters); a failing test stops before the report. The
# table is cut before gcovr's Missing column (every uncovered line number): the HTML report has them.
# Python: AMENT_CMAKE_PYTEST_WITH_COVERAGE makes ament_add_pytest_test run pytest-cov over the package's source dir,
# one .coverage file per test under build/<pkg>/pytest_cov/; they are combined into one report (tests left out),
# HTML in coverage/html/python. They are deleted first, with the .gcda: a test removed or renamed since the last
# local run would leave its file behind, and combine would count it (CI starts clean). script/, scripts/ and test/
# directories are not measured (C++ or Python).
# In scope: every .py of ros2_ws/src that git tracks outside them (COV_PY_FILES, listed on the host, where git is),
# launch files included. pytest-cov only records the files a test imported, so scripts/coverage_touch.py (mounted on
# /scripts for this run only) adds the others at 0%: a launch file without a test lowers the total. A launch test
# loads the file from src/, not the installed copy, which is outside --cov. A corrupt data file is only a warning to
# combine, which would drop that test's lines and pass: -W error::Warning:coverage.data makes the warnings of
# coverage's data module errors, and only those (a plain -W error also fails on an unrelated DeprecationWarning;
# -W cannot name CoverageWarning, nor match its message here: it has a ' in it). With files in scope, no data fails the
# target; only an empty COV_PY_FILES skips the Python floor. braco_camera stays listed, so its pytest still runs.
# The helper's own pytest (scripts/test_coverage_touch.py) runs here too, on the coverage.py it uses; a failure fails
# the target but the report is still written. /scripts is read-only: -B and no pytest cache.
# Coverage floors: 80% for every component, the project's minimum. Do not lower them to make a PR pass: add tests.
# C++ is gated on the line total of every package (gcovr); branches are only reported (gcc counts exception paths).
# pytest-cov and coverage.py compare the total of statements and branches together, not the line percentage.
# Below a floor, every report and the HTML are still written; the target fails at the end.
COV_MIN_CXX   := 80
COV_MIN_PY    := 80
COV_MIN_WEB   := 80
# The totals also go to the GitHub Actions job summary (scripts/coverage_summary.py, from the JSON reports), on the
# host: the container does not see $GITHUB_STEP_SUMMARY. Outside Actions the table is dropped. Written on failure too.
STEP_SUMMARY  := "$${GITHUB_STEP_SUMMARY:-/dev/null}"
COVERAGE_PKGS := mycobot_cpp braco_driver braco_hardware braco_teleop braco_bringup braco_camera braco_simulation \
                 braco_moveit_config braco_mission
COV_DIRS      := --build-base coverage/build --install-base coverage/install
COV_FLAGS     := -DCMAKE_BUILD_TYPE=Debug -DCMAKE_C_FLAGS=--coverage -DCMAKE_CXX_FLAGS=--coverage \
                 -DCMAKE_EXE_LINKER_FLAGS=--coverage -DCMAKE_SHARED_LINKER_FLAGS=--coverage \
                 -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
                 -DAMENT_CMAKE_PYTEST_WITH_COVERAGE=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
COV_PY    := --data-file=coverage/.coverage --omit="*/test/*,*/script/*,*/scripts/*"
COV_PY_FILES = $(shell git -C $(WS_SRC) ls-files '*.py' ':!:*/test/*' ':!:*/script/*' ':!:*/scripts/*')
CI_COV_SH := set -eo pipefail; sudo apt-get update -qq; \
             rosdep install --from-paths $(WS_BASE_PATHS) --ignore-src -y >/dev/null; \
             colcon --log-base coverage/log build --base-paths $(WS_BASE_PATHS) --packages-up-to $(COVERAGE_PKGS) \
                 $(COV_DIRS) --cmake-args $(COV_FLAGS); \
             find coverage/build -type f \( -name "*.gcda" -o -path "*/pytest_cov/*/.coverage" \) -delete; \
             find coverage/build -type f -name "*.gcno" | while read -r g; do \
                 p=$$(echo "$$g" | cut -d/ -f1-3); o=$$(echo "$$g" | cut -d/ -f4-); o="$${o%.gcno}.o"; \
                 if [ -f "$$p/compile_commands.json" ] && ! grep -qF "$$o\"" "$$p/compile_commands.json"; then rm -f "$$g"; fi; \
             done; \
             colcon test-result --test-result-base coverage/build --delete-yes >/dev/null 2>&1 || true; \
             colcon --log-base coverage/log test --base-paths $(WS_BASE_PATHS) --packages-select $(COVERAGE_PKGS) \
                 $(COV_DIRS) --ctest-args -L "gtest|pytest"; \
             colcon test-result --test-result-base coverage/build --verbose; \
             mkdir -p coverage/html; rm -f coverage/cxx.json coverage/python.json; st=0; \
             gcovr -r /ws/src coverage/build --exclude ".*/test/.*" --exclude ".*/script/.*" --exclude ".*/scripts/.*" \
                 --txt --print-summary \
                 --html-details coverage/html/index.html --json-summary coverage/cxx.json \
                 --fail-under-line $(COV_MIN_CXX) | cut -c1-64 || st=1; \
             python3 -B -m pytest -q -p no:cacheprovider /scripts/test_coverage_touch.py || st=1; \
             if [ -z "$$COV_PY_FILES" ]; then \
                 echo "ROS Python: nothing to measure outside script/, scripts/ and test/"; \
             elif python3 -W error::Warning:coverage.data -m coverage combine --keep --data-file=coverage/.coverage \
                     coverage/build/*/pytest_cov/*/.coverage >/dev/null && \
                 python3 /scripts/coverage_touch.py --data-file coverage/.coverage --root /ws/src $$COV_PY_FILES; then \
                 python3 -m coverage report $(COV_PY) --fail-under=$(COV_MIN_PY) || st=1; \
                 python3 -m coverage html $(COV_PY) -q -d coverage/html/python || st=1; \
                 python3 -m coverage json $(COV_PY) -q -o coverage/python.json || st=1; \
             else echo "ROS Python: no usable coverage data (combine or coverage_touch.py failed)" >&2; st=1; fi; \
             exit $$st

# cppcheck: run directly, because ament_cppcheck skips every file ("performance issues" with cppcheck >= 2.0, it
# feeds it the ROS headers too). Here only the packages' own include dirs are given, so it takes a second. All of
# $(WS_SRC) is checked, mycobot_cpp included (it has no ament linters). Findings fail the target; a false positive
# gets an inline `// cppcheck-suppress <id>` with the reason. Off, as matters of taste rather than defects:
# useStlAlgorithm (a std::transform in place of a two-line loop) and useInitializationList (the nodes declare their
# parameters, then create publishers, clients and the serial port in the constructor body, as rclcpp code does; the
# check flags whichever assignments come first, so moving them only exposes the next ones).
CPPCHECK_INCLUDES := $(patsubst $(WS_DIR)/%,-I %,$(wildcard $(WS_SRC)/*/include $(WS_SRC)/*/includes))
CPPCHECK_FLAGS    := --enable=warning,style,performance,portability --std=c++17 --language=c++ --inline-suppr \
                     --error-exitcode=1 --quiet --suppress=missingIncludeSystem --suppress=useStlAlgorithm \
                     --suppress=useInitializationList
CI_CPPCHECK_SH    := cppcheck $(CPPCHECK_FLAGS) -j"$$(nproc)" $(CPPCHECK_INCLUDES) $(WS_BASE_PATHS) && echo "cppcheck: clean"

# tidy: clang-tidy (checks in ros2_ws/.clang-tidy) on the sources of ros2_ws/src, from the compile_commands.json that
# ci-ros's build leaves in build/<pkg> (colcon-defaults.yaml exports it): run make ci-ros first. Generated code
# (braco_interfaces) lives in build/, not src/, and is skipped. Only the packages colcon finds in src/ are checked:
# build/ is restored from CI's cache, and colcon never deletes the build of a removed or renamed package, whose
# compile_commands.json still lists sources that are gone. Their databases are merged into build/.tidy, so a single
# run-clang-tidy keeps every core busy (one run per package left cores idle while a small package finished).
# Through ctcache (clang-tidy-cache, in the ci image) when the image has it: a file that passed before with the same
# preprocessed source, comments included (CTCACHE_KEEP_COMMENTS, so removing a NOLINT re-checks it), config and
# arguments is not analysed again. The cache is ros2_ws/.ctcache, next to .ccache; a failure is never cached.
# One clang-tidy on a MoveIt or ros2_control source peaks at about 1.4 GB, so the jobs are capped by the free memory
# (TIDY_JOB_KB each) as well as by the cores: 16 jobs on a 16-core, 14 GB laptop ran it out of memory.
CTCACHE_PY  := /usr/local/lib/ctcache/clang_tidy_cache.py
TIDY_JOB_KB := 1600000
CI_TIDY_SH := dbs=""; for pkg in $$(colcon list --base-paths $(WS_BASE_PATHS) -n); do \
                [ -f "build/$$pkg/compile_commands.json" ] && dbs="$$dbs build/$$pkg/compile_commands.json"; \
              done; \
              [ -n "$$dbs" ] || { echo "no build of $(WS_DIR)/src in $(WS_DIR)/build: run make ci-ros first" >&2; exit 1; }; \
              mkdir -p build/.tidy && python3 -c "import json, sys; \
                json.dump([e for f in sys.argv[2:] for e in json.load(open(f))], open(sys.argv[1], \"w\"))" \
                build/.tidy/compile_commands.json $$dbs || exit 1; \
              tidy=clang-tidy; if command -v clang-tidy-cache >/dev/null; then \
                tidy=clang-tidy-cache; export CTCACHE_DIR=/ws/.ctcache CTCACHE_KEEP_COMMENTS=1; \
                python3 $(CTCACHE_PY) --zero-stats >/dev/null; \
              fi; \
              jobs=$$(awk -v n="$$(nproc)" '\''/^MemAvailable:/ { j = int($$2 / $(TIDY_JOB_KB)); \
                print (j < 1 ? 1 : (j > n ? n : j)) }'\'' /proc/meminfo); \
              rc=0; run-clang-tidy -quiet -clang-tidy-binary "$$(command -v $$tidy)" -p build/.tidy -j "$$jobs" \
                "^/ws/src/" 2>/dev/null || rc=1; \
              [ "$$tidy" = clang-tidy ] || python3 $(CTCACHE_PY) --show-stats | grep -F "(local)"; exit $$rc

BUILDX_MISSING := docker buildx not found: the Dockerfile needs BuildKit (apt install docker-buildx, or docker-buildx-plugin from Docker's repo)

# shellcheck and hadolint: a local binary if installed, else the pinned image through docker, so no check is ever
# skipped (lint needs docker anyway, for the compose files).
SHELLCHECK_IMAGE := koalaman/shellcheck:v0.10.0
# SC1091: scripts source /etc/os-release and ROS setup files that exist only in the image (and not at all in the
# scratch-based shellcheck image), so following them would make the result depend on where lint runs.
SHELLCHECK_FLAGS := -x -e SC1091
# Every shell script git tracks, so a new one is checked without editing this line; the hooks have no extension.
SHELLCHECK_FILES = $(shell git ls-files '*.sh') $(addprefix .githooks/,commit-msg pre-push)
HADOLINT_IMAGE   := hadolint/hadolint:v2.12.0
HADOLINT_FLAGS   := $(addprefix --ignore ,DL3008 DL3013 DL3059 DL3006 DL3042 DL3045 SC1091 SC2086 SC2016)
# No issue or PR numbers in the tracked .md files (docs/guides/docs-rules.md, section 3): prints file:line per hit.
DOC_REFS_CHECK   := scripts/check-doc-refs.sh

# format / format-check: clang-format (C++) and ruff (Python, .ruff.toml) on the files git tracks. The ROS 2
# packages in $(WS_SRC) are left to ament_uncrustify and ament_flake8 (make test), except $(CPP_PKG), which has no
# ament linters. format-check is the pre-push hook.
CPP_GLOBS = '*.cpp' '*.hpp' '*.h' '*.cc'
CPP_FILES = $(shell git ls-files -- $(CPP_GLOBS) ':!$(WS_SRC)') $(shell git ls-files -- $(addprefix $(CPP_PKG)/,$(CPP_GLOBS)))
PY_FILES  = $(shell git ls-files '*.py')
# Use the venv's pinned ruff and clang-format (make setup) even when the venv is not activated.
format format-check: export PATH := $(CURDIR)/$(VENV)/bin:$(PATH)

.PHONY: ci web-test timing-test ci-image ci-ros coverage cppcheck tidy lint format format-check

##@ CI (.github/workflows/ci.yml)

ci: format-check lint web-test timing-test ## The `host` CI job: format check, lint, web page and timing script tests

# The web tests measure the coverage of web/server (lines and branches); the table lists the lines no test runs,
# and the job fails below COV_MIN_WEB.
web-test: $(VENV)/.web-test-installed ## Web page tests (pytest web/tests) with the coverage of web/server
	@rm -f coverage.json
	$(VENV)/bin/python -m pytest web/tests -q --cov=web/server --cov-branch --cov-report=term-missing:skip-covered \
		--cov-fail-under=$(COV_MIN_WEB); st=$$?; \
	$(VENV)/bin/python -m coverage json -q -o coverage.json || true; \
	$(VENV)/bin/python scripts/coverage_summary.py --coverage-py "Web (web/server)" coverage.json $(COV_MIN_WEB) \
		>> $(STEP_SUMMARY); exit $$st

# The pure parts of the bench scripts (scripts/timing, #90): reply framing and statistics. No serial port, no ROS.
timing-test: $(VENV)/.web-test-installed ## Unit tests of the timing scripts (pytest scripts/timing)
	cd scripts/timing && $(abspath $(VENV))/bin/python -m pytest -q -p no:cacheprovider test_timing.py

ci-image: ## Build the `ros` CI job's image (Dockerfile stage CI_TARGET=ci) as CI_IMAGE, for your UID/GID
	@docker buildx version >/dev/null 2>&1 || { echo "$(BUILDX_MISSING)" >&2; exit 1; }
	docker buildx build --load --target $(CI_TARGET) --build-arg USER_UID=$$(id -u) --build-arg USER_GID=$$(id -g) -t $(CI_IMAGE) $(DOCKER_DIR)

ci-ros: ## The `ros` CI job: rosdep + colcon build + colcon test in a throw-away container (CI_IMAGE built if missing)
	@docker image inspect $(CI_IMAGE) >/dev/null 2>&1 || $(MAKE) --no-print-directory ci-image
	$(CI_RUN) bash -c '$(CI_ROS_SH)'

coverage: ## GoogleTests and pytests of ros2_ws with coverage (gcovr, pytest-cov); report in ros2_ws/coverage/html
	@docker image inspect $(CI_IMAGE) >/dev/null 2>&1 || $(MAKE) --no-print-directory ci-image
	docker run $(CI_RUN_OPTS) -e COV_PY_FILES="$(COV_PY_FILES)" -v $(CURDIR)/scripts:/scripts:ro $(CI_IMAGE) \
		bash -c '$(CI_COV_SH)'; st=$$?; \
	python3 scripts/coverage_summary.py --gcovr "C++ (ros2_ws)" $(WS_DIR)/coverage/cxx.json $(COV_MIN_CXX) \
		--coverage-py "ROS Python (ros2_ws)" $(WS_DIR)/coverage/python.json $(COV_MIN_PY) >> $(STEP_SUMMARY); exit $$st

cppcheck: ## cppcheck on every C++ package of ros2_ws/src (ament_cppcheck skips them all), in the ci-ros image
	@docker image inspect $(CI_IMAGE) >/dev/null 2>&1 || $(MAKE) --no-print-directory ci-image
	$(CI_RUN) bash -c '$(CI_CPPCHECK_SH)'

tidy: ## clang-tidy on the C++ packages of ros2_ws/src (ros2_ws/.clang-tidy), from the build of make ci-ros
	@docker image inspect $(CI_IMAGE) >/dev/null 2>&1 || $(MAKE) --no-print-directory ci-image
	$(CI_RUN) bash -c '$(CI_TIDY_SH)'

lint: $(ENV_FILE) $(VENV)/.installed ## Compose files, the boot unit, RemoveIPC, the team's ROS domains, ruff check, issue refs in the docs, shellcheck and hadolint (binaries or their docker images)
	@echo "== compose =="
	@for r in pc jetson rasp; do COMPOSE_PROFILES=$$r $(DC) config -q && echo "  $(COMPOSE_BASE) ($$r): ok"; done
	@COMPOSE_PROFILES=jetson I2C_GID= INPUT_GID= $(DC) config -q && echo "  $(COMPOSE_BASE) (jetson): ok without i2c/input groups"
	@for g in nvidia dri; do COMPOSE_PROFILES=pc docker compose --project-directory $(DOCKER_DIR) -f $(COMPOSE_BASE) -f $(COMPOSE_DIR)/$$g.yml config -q && echo "  $(COMPOSE_DIR)/$$g.yml: ok"; done
	@COMPOSE_PROFILES=rasp docker compose --project-directory $(DOCKER_DIR) -f $(COMPOSE_BASE) -f $(COMPOSE_DIR)/rasp.yml config -q && echo "  $(COMPOSE_DIR)/rasp.yml: ok"
	@echo "== boot unit =="
	@bash $(TESTS_DIR)/boot-unit-test.sh
	@echo "== RemoveIPC (Jetson) =="
	@bash $(TESTS_DIR)/remove-ipc-test.sh
	@echo "== ROS domains =="
	@bash $(TEAM_DOMAIN) check
	@bash $(TESTS_DIR)/team-domain-test.sh
	@echo "== Python =="
	@$(VENV)/bin/ruff check -q $(PY_FILES) && echo "  ruff check: clean"
	@echo "== docs =="
	@bash $(DOC_REFS_CHECK) && echo "  issue/PR references: none"
	@echo "== shell scripts =="
	@if command -v shellcheck >/dev/null 2>&1; then shellcheck $(SHELLCHECK_FLAGS) $(SHELLCHECK_FILES) && echo "  shellcheck: clean"; \
	else \
	  { docker image inspect $(SHELLCHECK_IMAGE) >/dev/null 2>&1 || docker pull -q $(SHELLCHECK_IMAGE) >/dev/null; } && \
	  docker run --rm -v "$(CURDIR)":/mnt:ro -w /mnt $(SHELLCHECK_IMAGE) $(SHELLCHECK_FLAGS) $(SHELLCHECK_FILES) && \
	  echo "  shellcheck ($(SHELLCHECK_IMAGE)): clean"; fi
	@echo "== Dockerfile =="
	@if command -v hadolint >/dev/null 2>&1; then hadolint $(HADOLINT_FLAGS) $(DOCKERFILE) && echo "  hadolint: clean"; \
	else \
	  { docker image inspect $(HADOLINT_IMAGE) >/dev/null 2>&1 || docker pull -q $(HADOLINT_IMAGE) >/dev/null; } && \
	  docker run --rm -i $(HADOLINT_IMAGE) hadolint $(HADOLINT_FLAGS) - < $(DOCKERFILE) && echo "  hadolint ($(HADOLINT_IMAGE)): clean"; fi

format: $(VENV)/.installed ## Fix the formatting of all C++ (clang-format) and Python (ruff) files
	@clang-format -i $(CPP_FILES)
	@ruff format -q $(PY_FILES)
	@printf '\033[0;32mOK:\033[0m all files formatted\n'

format-check: $(VENV)/.installed ## Check the formatting without changing files (used by the pre-push hook)
	@clang-format --dry-run --Werror $(CPP_FILES)
	@ruff format --check -q $(PY_FILES)
	@printf '\033[0;32mOK:\033[0m formatting is correct\n'

# The dev tools on the host (requirements-dev.txt): the formatters, and the container's arm libraries for the editor.
$(VENV)/.installed: $(VENV)/bin/python requirements-dev.txt
	$(PIP) install -r requirements-dev.txt
	touch $@
