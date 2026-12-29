#---------------------------------------------------------------------------------
# nucleus-ps3 SPU jobs: each $(SRCDIR)/<name>.c is one MARS job, linked to $(OUTDIR)/<name>.job
# (from LS address 0, relocations kept: marsJobProgramCreate moves it; never strip it). The
# library Makefile runs this first and embeds every .job with bin2o (symbols <name>_job).
#
# A game builds its own jobs with it too (see samples/spu_demo/Makefile):
#   $(MAKE) -C $(NUCLEUS)/spu SRCDIR=$(CURDIR)/spu OUTDIR=$(CURDIR)/build/spu
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/spu_rules

SRCDIR		?=	$(CURDIR)
OUTDIR		?=	../build/spu
JOBS		:=	$(patsubst $(SRCDIR)/%.c,$(OUTDIR)/%.job,$(wildcard $(SRCDIR)/*.c))

# ../include: the public job parameters shared with the PPU (nucleus/spu/*_job.h); ../src: the
# library-internal ones (light_params.h); this directory: the SPU-only
# helpers (nucleus_sync.h).
# JOB_OPT after spu_rules' JOB_CFLAGS (-Os): jobs are small, their inner loops want speed.
JOB_OPT		?=	-O3
CFLAGS		=	$(JOB_CFLAGS) $(JOB_OPT) -Wall -Wextra $(MACHDEP) $(LIBPSL1GHT_INC) -I$(CURDIR)/../include -I$(CURDIR)/../src -I$(CURDIR)
# PROFILE=1 (passed on by the library Makefile): the jobs' timing and diagnostic counters too.
ifneq ($(strip $(PROFILE)),)
CFLAGS		+=	-DNUCLEUS_PROFILE
endif

.PHONY: all
all: $(JOBS)

# Static pattern rules: they take precedence over spu_rules' %.o and %.job.
$(JOBS:.job=.o): $(OUTDIR)/%.o: $(SRCDIR)/%.c
	@[ -d $(OUTDIR) ] || mkdir -p $(OUTDIR)
	@echo $(notdir $<)
	@$(CC) -MMD -MP $(CFLAGS) -c $< -o $@

$(JOBS): $(OUTDIR)/%.job: $(OUTDIR)/%.o
	@echo linking ... $(notdir $@)
	@$(CC) $^ $(JOB_LDFLAGS) -o $@

-include $(wildcard $(OUTDIR)/*.d)
