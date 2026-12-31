LKH_SRC := $(filter-out $(LKH)/src/LKHmain.c,$(wildcard $(LKH)/src/*.c))
LKH_OBJ := $(patsubst $(LKH)/src/%.c,build/lkh/%.o,$(LKH_SRC)) build/lkh/interface.o
build/lkh/%.o: $(LKH)/src/%.c
	@mkdir -p $(@D)
	$(CC) -O2 -fcommon -I$(LKH)/include -c $< -o $@
build/lkh/interface.o: $(LKH)/src/lkh_interface.cpp
	@mkdir -p $(@D)
	$(CXX) -std=c++17 -O2 -I$(LKH)/include -c $< -o $@
