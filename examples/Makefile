#---------------------------------------------------------------------------------
# The examples: every <name>.cpp here is a program of its own, <name>.self, linking libnucleus.a.
#
#   make                       all of them (build the library first: make lib in the root)
#   make <name>.self           one
#   make run EXAMPLE=<name>    loads one with ps3load
#   make clean
#
# To start a game from an example, copy its .cpp into a copy of a sample's Makefile and folders
# (samples/physics_demo is a plain one), which also builds packages.
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

# The top Makefile exports its objects as OFILES; the rules' %.elf would want them here too.
OFILES		:=

include $(PSL1GHT)/ppu_rules

BUILD		:=	build

# the repository root: holds include/ and lib/ of the engine (set once, in the first pass)
ifeq ($(strip $(NUCLEUS)),)
export NUCLEUS	:=	$(abspath $(CURDIR)/..)
endif

CFLAGS		=	-O2 -Wall -Wextra -mcpu=cell $(MACHDEP) $(INCLUDE)
CXXFLAGS	=	$(CFLAGS) -std=gnu++17 -fno-exceptions -fno-rtti
# make PROFILE=1 (passed down from the top Makefile too): the engine's profile build, which
# must match the library's (nucleus/profile.hpp).
ifneq ($(strip $(PROFILE)),)
CFLAGS		+=	-DNUCLEUS_PROFILE
endif
LDFLAGS		=	$(MACHDEP) -Wl,-Map,$(notdir $@).map

LIBS		:=	-lnucleus -laudiomix -lspumarsjq -lspumars -laudio -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export EXAMPLES_DIR	:=	$(CURDIR)
# the sources, the data they link in (the samples') and the SPU jobs built below
export VPATH	:=	$(CURDIR) $(NUCLEUS)/samples/texture_demo/data $(NUCLEUS)/samples/model_demo/models $(CURDIR)/$(BUILD)/spu
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)
export LD		:=	$(CXX)
export NAMES	:=	$(basename $(wildcard *.cpp))

export INCLUDE	:=	-I$(NUCLEUS)/include $(LIBPSL1GHT_INC) -I$(CURDIR) -I$(CURDIR)/$(BUILD)
export LIBPATHS	:=	-L$(NUCLEUS)/lib $(LIBPSL1GHT_LIB)

.PHONY: all spujobs clean run

all: spujobs
	@[ -d $(BUILD) ] || mkdir -p $(BUILD)
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

# By name, not as a pattern: ppu_rules' own %.self rule would win once the .elf exists, and an edited
# source would not be noticed.
$(NAMES:=.self): %.self: spujobs
	@[ -d $(BUILD) ] || mkdir -p $(BUILD)
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile $(CURDIR)/$@

# The SPU jobs first: the program embeds them.
spujobs:
	@$(MAKE) --no-print-directory -C $(NUCLEUS)/spu SRCDIR=$(CURDIR)/spu OUTDIR=$(CURDIR)/$(BUILD)/spu

clean:
	@echo clean ...
	@rm -fr $(BUILD) $(foreach n,$(NAMES),$(n).elf $(n).self $(n).fake.self)

run:
	ps3load $(EXAMPLE).self

#---------------------------------------------------------------------------------
else
#---------------------------------------------------------------------------------

DEPENDS		:=	$(NAMES:=.d)
ELFS		:=	$(foreach n,$(NAMES),$(EXAMPLES_DIR)/$(n).elf)

.PHONY: all
all: $(ELFS:.elf=.self)

$(ELFS): $(EXAMPLES_DIR)/%.elf: %.o $(NUCLEUS)/lib/libnucleus.a

# What an example links in besides: made objects, each with a header that its source includes
# (emblem.png gives emblem_png.h declaring emblem_png[] and emblem_png_size).
TEXTURES_DATA	:=	emblem.png.o
MODEL_DATA		:=	windmill.nmdl.o tentacle.nmdl.o
SPU_DATA		:=	scale.job.o

textures.o $(EXAMPLES_DIR)/textures.elf: $(TEXTURES_DATA)
model_animation.o $(EXAMPLES_DIR)/model_animation.elf: $(MODEL_DATA)
spu_job.o $(EXAMPLES_DIR)/spu_job.elf: $(SPU_DATA)

# Converted models stay in the build directory (they are intermediate files otherwise).
.SECONDARY: windmill.nmdl tentacle.nmdl

%.nmdl: %.glb $(NUCLEUS)/tools/nmdlconv.py
	@python3 $(NUCLEUS)/tools/nmdlconv.py $< $@

%.png.o: %.png
	@echo $(notdir $<)
	@$(bin2o)

%.nmdl.o: %.nmdl
	@echo $(notdir $<)
	@$(bin2o)

%.job.o: %.job
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
