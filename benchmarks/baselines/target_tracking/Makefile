EIGEN_DIR ?= /usr/include/eigen3
ROOT=../..
T=$(ROOT)/envs/tasks/target_tracking
P=$(ROOT)/third_party/Elastic-Tracker/src/planning
CXXFLAGS=-std=c++17 -O3 -pthread -ffp-contract=off -DEIGEN_DONT_PARALLELIZE -DEIGEN_DONT_VECTORIZE -MMD -MP
CPPFLAGS=-Ielastic -Ibuild -I$(T) -I$(ROOT)/envs/core -I$(ROOT)/envs/core/sensors -isystem $(EIGEN_DIR) -isystem $(P)/DecompROS/decomp_ros_utils/include
all: build/elastic_shared
build/port.stamp: elastic/port.py
	python3 -B $<
	touch $@
build/traj_opt.o: build/port.stamp elastic/config.hpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c build/traj_opt.cc -o $@
build/elastic.o: elastic/elastic.cpp build/port.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
build/elastic_shared: build/elastic.o build/traj_opt.o $(ROOT)/tasks/target_tracking/build/libtt.a
	$(CXX) -pthread $^ -lcrypto -o $@
-include $(wildcard build/*.d)
