# All paths are relative to benchmarks/tasks/<task>.
ROOT := ../../..
CPP := $(ROOT)/python/cpp
CORE := ../../envs/core
T := ../../envs/tasks/$(ENV)
MODE ?= lidar
VARIANT ?= perf
SUITE ?= dev
LIMIT ?= 1
OUT ?= results
JOBS ?= 1
B := build
EGO := ../../baselines/obstacle_avoidance/ego_planner
policy_static_avoidance = obstacle_avoidance/hl_$(MODE)
policy_dynamic_avoidance = dynamic_oa/hl_dyn_$(MODE)
policy_target_tracking = target_tracking/hl_tracking
policy_drone_racing = procedural_racing/hl_racing
policy_exploration = autonomous_exploration/hl_exp_$(MODE)
POLICY_HEADER ?= $(CPP)/$(policy_$(TASK))_$(VARIANT).hpp
EVADER := $(CPP)/obstacle_avoidance/hl_lidar_perf.hpp
ifeq ($(filter $(MODE),lidar depth),)
$(error MODE must be lidar or depth)
endif
CPPFLAGS += -I$(B) -I$(T) -I$(CORE) -I$(CORE)/sensors -I$(CORE)/world -isystem $(CPP)/eigen \
 -DTREE_FILE='"$(abspath $(CPP)/tree.ply)"' -DEIGEN_DONT_VECTORIZE -DEIGEN_MPL2_ONLY -DHL_CANDIDATE -DMODE_$(if $(filter lidar,$(MODE)),LIDAR,DEPTH)
CXXFLAGS += -std=c++17 -O3 -ffp-contract=off -pthread -MMD -MP -fPIC
LDLIBS += -pthread
COMMON := $(patsubst $(CORE)/%.cpp,$(B)/core/%.o,$(wildcard $(CORE)/physics/*.cpp $(CORE)/world/*.cpp))
RAYS := $(B)/core/sensors/plan_env/raycast.o
ENGINE := $(COMMON) $(RAYS) $(B)/self_test.o
PROGRAMS := $(B)/sim_runner
ifneq ($(filter $(TASK),static_avoidance dynamic_avoidance),)
ENGINE += $(B)/core/sensors/depth.o $(B)/policies.o
$(B)/policies.o: $(B)/candidate.hpp
ifeq ($(BASELINE),ego)
CPPFLAGS += -DHAVE_EGO -I$(EGO)/shim -I$(EGO)/ego
ENGINE += $(patsubst $(EGO)/ego/%.cpp,$(B)/ego/%.o,$(wildcard $(EGO)/ego/*/*.cpp))
endif
else ifeq ($(TASK),target_tracking)
ifneq ($(shell uname),Darwin)
LDLIBS += -lcrypto
endif
ENGINE += $(addprefix $(B)/,tape.o visibility.o detector.o estimator.o episode.o metrics.o replay.o ipc.o)
PROGRAMS += $(B)/policy_worker $(B)/generate $(B)/hover_worker
$(B)/libtt.a: $(ENGINE)
	ar rcs $@ $^
$(B)/policy_worker.o: $(B)/candidate.hpp
$(B)/policy_worker $(B)/hover_worker: $(B)/%: $(B)/%.o $(ENGINE)
	$(CXX) $^ $(LDLIBS) -o $@
$(B)/generate.o: generate.cpp $(EVADER) Makefile ../common.mk
	@mkdir -p $(B)
	cp $(EVADER) $(B)/evader.hpp
	$(CXX) -I../../envs/tasks/obstacle_avoidance $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
$(B)/generate: $(B)/generate.o $(ENGINE)
	$(CXX) $^ $(LDLIBS) -o $@
else ifeq ($(TASK),drone_racing)
ENGINE :=
$(B)/sim_runner.o: $(B)/candidate.hpp
else ifeq ($(TASK),exploration)
ENGINE := $(COMMON) $(addprefix $(B)/,sensor.o reachability.o self_test.o layouts.o)
PROGRAMS += $(B)/hl_$(MODE)
$(B)/host.o: $(B)/candidate.hpp
$(B)/hl_$(MODE): $(B)/host.o
	$(CXX) $^ $(LDLIBS) -o $@
$(B)/sim_runner.o: $(T)/runner.cpp Makefile ../common.mk
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
endif
.DEFAULT_GOAL := all
.PHONY: all eval_hl clean test FORCE
all: $(PROGRAMS)
test: all
	$(B)/sim_runner --self-test
eval_hl: all
	python3 ../../scripts/evaluate.py $(TASK) $(MODE) $(SUITE) $(LIMIT) "$(OUT)" $(JOBS)
$(B)/candidate.hpp: FORCE
	@mkdir -p $(B)
	@{ echo '// $(MODE) $(BASELINE)'; cat "$(POLICY_HEADER)" || exit 1; } > $@.tmp
	@cmp -s $@.tmp $@ && rm $@.tmp || mv $@.tmp $@
$(B)/sim_runner: $(B)/sim_runner.o $(ENGINE)
	$(CXX) $^ $(LDLIBS) -o $@
$(B)/%.o: $(T)/%.cpp Makefile ../common.mk
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
$(B)/core/%.o: $(CORE)/%.cpp Makefile ../common.mk
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
$(B)/ego/%.o: $(EGO)/ego/%.cpp Makefile ../common.mk
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
-include $(shell find $(B) -name '*.d' 2>/dev/null)
clean:
	rm -rf $(B)
