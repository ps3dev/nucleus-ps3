#---------------------------------------------------------------------------------
# The animations' tests, on the PC: make -C src/animation/tests
#   test_animation   Model's poses and AnimationPlayer, on a small model made in the test, with
#                    stand-ins for vectormath (the physics tests') and the scene (host/)
# -fno-access-control: the test fills in the Model's animations itself, without a file.
#---------------------------------------------------------------------------------
HOSTCXX	?=	g++
OUT		?=	../../../build/animation_tests
STANDINS =	../../physics/tests/host
FLAGS	=	-O2 -Wall -Wextra -Wshadow -fno-access-control -Ihost -I$(STANDINS) -I../../../include
HEADERS	=	$(wildcard host/nucleus/*.hpp $(STANDINS)/nucleus/*.hpp) $(addprefix ../../../include/nucleus/,animation.hpp model.hpp)

.PHONY: run clean
run: $(OUT)/test_animation
	@$<

$(OUT)/test_animation: test_animation.cpp ../animation.cpp $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCXX) -std=gnu++17 -fno-exceptions -fno-rtti $(FLAGS) $(SANITIZE) $(filter %.cpp,$^) -o $@ -lm

clean:
	@rm -fr $(OUT)
