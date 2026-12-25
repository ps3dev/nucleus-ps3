#---------------------------------------------------------------------------------
# The game's tests, on the PC: make -j -C samples/lamplighter/tests
#   test_guards   path finding, the guards and whole games played by the autopilot, with the engine's physics on the PPU's
#                 way and the stand-ins of the physics' tests (src/physics/tests/host)
#---------------------------------------------------------------------------------
HOSTCC	?=	gcc
HOSTCXX	?=	g++
NUCLEUS	:=	../../..
PHYSICS	:=	$(NUCLEUS)/src/physics
OUT		?=	$(NUCLEUS)/build/lamplighter_tests
FLAGS	=	-O2 -Wall -Wextra -Wshadow -ffp-contract=off -I$(PHYSICS)
JOBS	=	$(OUT)/job_changes.o $(OUT)/job_pairs.o $(OUT)/job_sleep.o $(OUT)/job_contacts.o $(OUT)/job_solve.o
HEADERS	=	$(wildcard ../source/*.hpp $(PHYSICS)/*.h $(PHYSICS)/tests/host/nucleus/*.hpp $(NUCLEUS)/include/nucleus/physics/*.hpp)

.PHONY: run clean
run: $(OUT)/test_guards
	@$<

$(JOBS): $(OUT)/job_%.o: $(PHYSICS)/spu/physics_%.c $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCC) -std=gnu11 $(FLAGS) -DmarsJobMain=job_$* -I$(PHYSICS)/tests/host -I$(NUCLEUS)/src $(SANITIZE) -c $< -o $@

$(OUT)/test_guards: test_guards.cpp ../source/village.cpp ../source/paths.cpp ../source/guards.cpp ../source/round.cpp ../source/pilot.cpp $(PHYSICS)/physics_world.cpp \
		$(PHYSICS)/character.cpp $(NUCLEUS)/src/terrain/height_field.cpp $(PHYSICS)/tests/host/fake_jobs.cpp $(JOBS) $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCXX) -std=gnu++17 -fno-exceptions -fno-rtti $(FLAGS) -I../source -I$(PHYSICS)/tests/host -I$(NUCLEUS)/include $(SANITIZE) \
		$(filter %.cpp %.o,$^) -o $@ -lm

clean:
	@rm -fr $(OUT)
