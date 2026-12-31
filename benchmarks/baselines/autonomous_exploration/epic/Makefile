EIGEN_DIR ?= /usr/include/eigen3
MAKEFLAGS += -r
ROOT := ../../..
T := $(ROOT)/envs/tasks/autonomous_exploration
LKH := $(ROOT)/third_party/EPIC/src/global_planner/utils/lkh_tsp_solver
CPPFLAGS := -I. -Ibuild/src -I$(T) -I$(ROOT)/envs/core -isystem $(EIGEN_DIR)
CXXFLAGS := -O2 -std=c++17 -DNDEBUG -ffp-contract=off -ffunction-sections -fdata-sections -MMD -MP
SOURCES := ikd_Tree lidar_map_interface sim_lio frontier_manager global_planning raycast parallel_bubble_astar historical_odom_graph topo_skeleton_graph bubble_split bubble_astar planner_manager fast_exploration_manager
OBJ := $(addprefix build/,$(addsuffix .o,$(SOURCES)))
all: build/epic
include ../common/solver.mk
objects: $(OBJ) $(LKH_OBJ)
build/prepared: prepare.py ../common/shim.hpp
	python3 prepare.py
	touch $@
build/host.o: $(T)/host.cpp seed_policy.hpp build/prepared
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -DPOLICY_TIMING -c $< -o $@
build/%.o: build/prepared
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c build/src/$*.cpp -o $@
build/epic: $(OBJ) build/host.o $(LKH_OBJ)
	@mkdir -p $(@D)
	$(CXX) -Wl,--gc-sections $^ -lm -lpthread -o $@
-include $(OBJ:.o=.d) build/host.d
