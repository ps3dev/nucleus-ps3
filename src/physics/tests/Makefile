#---------------------------------------------------------------------------------
# The physics' tests, on the PC: make -C src/physics/tests
#   test_physics   the core, plain C (src/physics/*.h): the code the PPU and the SPU jobs run
#   test_world     PhysicsWorld, with stand-ins (host/) for vectormath and the scene
#---------------------------------------------------------------------------------
HOSTCC	?=	gcc
HOSTCXX	?=	g++
OUT		?=	../../../build/physics_tests
FLAGS	=	-O2 -Wall -Wextra -Wshadow -ffp-contract=off -I..
TESTS	=	$(OUT)/test_physics $(OUT)/test_world
HEADERS	=	$(wildcard ../*.h) $(wildcard host/*.h host/nucleus/*.hpp ../../../include/nucleus/physics/*.hpp)

.PHONY: run clean
run: $(TESTS)
	@$(OUT)/test_physics
	@$(OUT)/test_world

$(OUT)/test_physics: test_physics.c $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCC) -std=gnu11 $(FLAGS) $(SANITIZE) $< -o $@ -lm

$(OUT)/test_world: test_world.cpp ../physics_world.cpp $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCXX) -std=gnu++17 -fno-exceptions -fno-rtti $(FLAGS) -Ihost -I../../../include $(SANITIZE) $< ../physics_world.cpp -o $@ -lm

clean:
	@rm -fr $(OUT)
