#---------------------------------------------------------------------------------
# The physics' tests, on the PC: make -j -C src/physics/tests
#   test_physics   the core, plain C (src/physics/*.h): the code the PPU and the SPU jobs run
#   test_world     PhysicsWorld on the PPU and on the SPU jobs (../spu/*.c), what is made with it
#                  (character, follow camera), with stand-ins (host/) for vectormath, the scene, SPU DMA and the job queue
#---------------------------------------------------------------------------------
HOSTCC	?=	gcc
HOSTCXX	?=	g++
OUT		?=	../../../build/physics_tests
FLAGS	=	-O2 -Wall -Wextra -Wshadow -ffp-contract=off -I..
TESTS	=	$(OUT)/test_physics $(OUT)/test_world
HEADERS	=	$(wildcard ../*.h) $(wildcard ../spu/*.h host/*.h host/mars/*.h host/nucleus/*.hpp ../../../include/nucleus/physics/*.hpp ../../../include/nucleus/follow_camera.hpp)
JOBS	=	$(OUT)/job_changes.o $(OUT)/job_pairs.o $(OUT)/job_sleep.o $(OUT)/job_contacts.o $(OUT)/job_solve.o

.PHONY: run clean $(TESTS:%=run-%)
run: $(TESTS:%=run-%)
$(TESTS:%=run-%): run-%: %
	@$<

$(OUT)/test_physics: test_physics.c $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCC) -std=gnu11 $(FLAGS) $(SANITIZE) $< -o $@ -lm

# each job's marsJobMain under a name of its own
$(JOBS): $(OUT)/job_%.o: ../spu/physics_%.c $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCC) -std=gnu11 $(FLAGS) -DmarsJobMain=job_$* -Ihost -I../.. $(SANITIZE) -c $< -o $@

$(OUT)/test_world: test_world.cpp ../physics_world.cpp ../character.cpp ../../follow_camera.cpp ../../terrain/height_field.cpp host/fake_jobs.cpp $(JOBS) $(HEADERS) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCXX) -std=gnu++17 -fno-exceptions -fno-rtti $(FLAGS) -Ihost -I../../../include $(SANITIZE) \
		$(filter %.cpp %.o,$^) -o $@ -lm

clean:
	@rm -fr $(OUT)
