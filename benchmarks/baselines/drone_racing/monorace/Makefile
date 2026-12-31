EIGEN_DIR ?= /usr/include/eigen3
UP := ../../../assets/monorace
MODELS := M16 M17 M18 M19 M22 M23
build/networks.so: $(MODELS:%=build/%.o)
	$(CC) -shared $^ -lm -o $@
build/%.o: adapter.c common/neural_math.h flight/*.h $(wildcard $(UP)/*/*.c) Makefile
	mkdir -p build
	$(CC) -std=c11 -Wall -Wextra -Werror -O3 -fPIC -I. -DEXPORT_FILE='"$(UP)/$*/$*.c"' -DINFERENCE=$* -c $< -o $@
