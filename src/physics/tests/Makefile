#---------------------------------------------------------------------------------
# The physics core's tests, on the PC: make -C src/physics/tests
# The core is plain C (src/physics/*.h), the same code the PPU and the SPU jobs run.
#---------------------------------------------------------------------------------
HOSTCC	?=	gcc
OUT		?=	../../../build/physics_tests
CFLAGS	=	-O2 -std=gnu11 -Wall -Wextra -Wshadow -ffp-contract=off -I..

.PHONY: run clean
run: $(OUT)/test_physics
	@$<

$(OUT)/test_physics: test_physics.c $(wildcard ../*.h) Makefile
	@mkdir -p $(OUT)
	@echo $(notdir $<)
	@$(HOSTCC) $(CFLAGS) $(SANITIZE) $< -o $@ -lm

clean:
	@rm -fr $(OUT)
