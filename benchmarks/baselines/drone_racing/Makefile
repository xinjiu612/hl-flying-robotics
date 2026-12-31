EIGEN_DIR ?= /usr/include/eigen3
ROOT := ../..
TASK := $(ROOT)/envs/tasks/drone_racing
FLAGS := -std=c++17 -O3 -Wall -Wextra  -ffp-contract=off -I. -I$(TASK) -I$(ROOT)/envs/core -isystem $(EIGEN_DIR)
COMMON := $(TASK)/sim_runner.cpp $(TASK)/race.hpp $(TASK)/interface.hpp $(ROOT)/envs/core/physics/racing/dynamics.hpp actor.hpp Makefile
all: build/sim_runner
.PHONY: all networks
networks:
	$(MAKE) -C monorace
build/net_runner: $(COMMON) networks
	mkdir -p build
	$(CXX) $(FLAGS) -DPOLICY_HEADER='"actor.hpp"' $< monorace/build/*.o -o $@
build/sim_runner: $(COMMON) build/fast.o
	mkdir -p build
	$(CXX) $(FLAGS) -DPOLICY_HEADER='"actor.hpp"' -DWITH_FAST $< build/fast.o -o $@
UP := $(ROOT)/third_party/Fast-Racing/src/plan_manage/include/se3gcopter
build/se3gcopter/geoutils.hpp: $(wildcard $(UP)/*.hpp) Makefile fast_racing/prepare.py
	python3 fast_racing/prepare.py
build/fast.o: fast_racing/fast.cpp Makefile build/se3gcopter/geoutils.hpp
	mkdir -p build
	$(CXX) $(FLAGS) -isystem build -c $< -o $@
