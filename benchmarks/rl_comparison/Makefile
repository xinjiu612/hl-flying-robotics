T := ../envs/tasks/drone_racing
CXXFLAGS := -std=c++17 -O3 -ffp-contract=off -fopenmp -I$(T) -I../envs/core -isystem ../../python/cpp/eigen -DEIGEN_DONT_VECTORIZE -fPIC -Wall
.PHONY: all check compare
all: libvec_racing.so ppo_runner public.json
libvec_racing.so: vec.cpp $(T)/race.hpp ../envs/core/physics/racing/dynamics.hpp
	$(CXX) $(CXXFLAGS) -shared $< -o $@
ppo_runner: $(T)/sim_runner.cpp ppo_runtime.hpp $(T)/race.hpp
	$(CXX) $(CXXFLAGS) -I. '-DPOLICY_HEADER="ppo_runtime.hpp"' $< -o $@
public.json: ../tasks/drone_racing/dev.json ../tasks/drone_racing/dev_rot.json
	python3 -c 'import json, sys; print(json.dumps(dict(scenarios=sum([json.load(open(f))["scenarios"] for f in sys.argv[1:]],[]))))' $^ > $@
check: all
	python3 verify.py
compare: all
	$(MAKE) -C ../tasks/drone_racing all
	python3 compare.py
