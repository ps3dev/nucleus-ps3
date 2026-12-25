#---------------------------------------------------------------------------------
# The terrain's tests, on the PC: make -C src/terrain/tests
#   test_terrain   HeightField and Terrain, with stand-ins for vectormath (the physics tests') and
#                  the scene (host/)
#---------------------------------------------------------------------------------
HOSTCXX	?=	g++
OUT		?=	../../../build/terrain_tests
STANDINS =	../../physics/tests/host
FLAGS	=	-O2 -Wall -Wextra -Wshadow -ffp-contract=off -Ihost -I$(STANDINS) -I../../../include
HEADERS	=	$(wildcard host/nucleus/*.hpp $(STANDINS)/nucleus/*.hpp) $(addprefix ../../../include/nucleus/,height_field.hpp terrain.hpp mesh.hpp)

.PHONY: run clean
run: $(OUT)/test_terrain
	@$< $(OUT)/heights.raw

$(OUT)/test_terrain: test_terrain.cpp ../height_field.cpp ../terrain.cpp $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCXX) -std=gnu++17 -fno-exceptions -fno-rtti $(FLAGS) $(SANITIZE) $(filter %.cpp,$^) -o $@ -lm

clean:
	@rm -fr $(OUT)
