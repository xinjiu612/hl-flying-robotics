EIGEN_DIR ?= /usr/include/eigen3
MAKEFLAGS += -r
ROOT := ../../..
T := $(ROOT)/envs/tasks/autonomous_exploration
U := $(ROOT)/third_party/FUEL/fuel_planner
NLOPT_ROOT ?= /usr
N := $(NLOPT_ROOT)
LKH := $(U)/utils/lkh_tsp_solver
CPPFLAGS := -I. -I../common -Ibuild/src -I$(LKH)/include -I$(N)/include -I$(T) -I$(ROOT)/envs/core -isystem $(EIGEN_DIR)
CXXFLAGS := -O2 -std=c++17 -DNDEBUG -ffunction-sections -fdata-sections -ffp-contract=off -MMD -MP
SOURCES := sdf_map edt_environment raycast frontier_finder graph_node perception_utils astar2 kinodynamic_astar planner_manager non_uniform_bspline bspline_optimizer polynomial_traj fast_exploration_manager
OBJ := $(addprefix build/,$(addsuffix .o,$(SOURCES))) build/host.o
all: build/fuel
include ../common/solver.mk
build/prepared: prepare.py
	python3 prepare.py
	touch $@
build/host.o: $(T)/host.cpp seed_policy.hpp build/prepared
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -DPOLICY_TIMING -c $< -o $@
build/%.o: build/prepared
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c build/src/$*.cpp -o $@
build/fuel: $(OBJ) $(LKH_OBJ)
	@mkdir -p $(@D)
	$(CXX) -Wl,--gc-sections $^ -L$(N)/lib -lnlopt -lm -o $@
-include $(OBJ:.o=.d)
