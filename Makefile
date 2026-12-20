#---------------------------------------------------------------------------------
# nucleus-ps3: builds lib/libnucleus.a, then the samples.
#
#   make            library + samples
#   make lib        library only
#   make samples    samples only (builds the library first)
#   make clean
#   make DEBUG_RSX=1   library with GPU fault diagnostics (see Renderer::stalled)
#
# Built-in shaders: shaders/*.vcg and *.fcg, compiled offline and linked into the library.
# Built-in SPU jobs: spu/*.c, built by spu/Makefile (spu-gcc) and linked in the same way.
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	libnucleus
BUILD		:=	build
SOURCES		:=	src
SHADERS		:=	shaders
SPUJOBS		:=	spu
INCLUDES	:=	include

SAMPLES		:=	samples/camera_demo samples/texture_demo samples/model_demo samples/spu_demo

#---------------------------------------------------------------------------------
# code generation: C++17, no exceptions, no RTTI
#---------------------------------------------------------------------------------
CFLAGS		=	-O2 -Wall -Wextra -mcpu=cell $(MACHDEP) $(INCLUDE)
CXXFLAGS	=	$(CFLAGS) -std=gnu++17 -fno-exceptions -fno-rtti

# make DEBUG_RSX=1: GPU fault diagnostics (a label after every draw, FIFO dump in the stall log).
# Rebuild the library when switching (make clean).
ifneq ($(strip $(DEBUG_RSX)),)
CFLAGS		+=	-DNUCLEUS_DEBUG_RSX
endif

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/lib/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES) $(SHADERS),$(CURDIR)/$(dir)) $(CURDIR)/$(BUILD)/spu
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
VCGFILES	:=	$(foreach dir,$(SHADERS),$(notdir $(wildcard $(dir)/*.vcg)))
FCGFILES	:=	$(foreach dir,$(SHADERS),$(notdir $(wildcard $(dir)/*.fcg)))
JOBFILES	:=	$(foreach dir,$(SPUJOBS),$(notdir $(wildcard $(dir)/*.c)))

# Built-in shaders are compiled offline (rsx-cgc) and linked in as data: <name>.vpo.o / .fpo.o
# define the symbols <name>_vpo / <name>_fpo, declared in the generated <name>_vpo.h / _fpo.h.
export SHADER_OFILES	:=	$(VCGFILES:.vcg=.vpo.o) $(FCGFILES:.fcg=.fpo.o) $(JOBFILES:.c=.job.o)
export CPP_OFILES		:=	$(CPPFILES:.cpp=.o)
export OFILES			:=	$(SHADER_OFILES) $(CPP_OFILES)

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
					$(LIBPSL1GHT_INC) \
					-I$(CURDIR)/$(BUILD)

.PHONY: all lib samples spujobs $(BUILD) clean $(SAMPLES)

all: samples

lib: $(BUILD)

samples: $(SAMPLES)

$(SAMPLES): lib
	@$(MAKE) --no-print-directory -C $@

# SPU jobs first: the library embeds them.
spujobs:
	@$(MAKE) --no-print-directory -C $(SPUJOBS) OUTDIR=$(CURDIR)/$(BUILD)/spu

$(BUILD): spujobs
	@[ -d $@ ] || mkdir -p $@ lib
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

clean:
	@echo clean ...
	@rm -fr $(BUILD) lib
	@for s in $(SAMPLES); do $(MAKE) --no-print-directory -C $$s clean; done

#---------------------------------------------------------------------------------
else
#---------------------------------------------------------------------------------

DEPENDS	:=	$(OFILES:.o=.d)

$(OUTPUT).a: $(OFILES)

# The sources include the headers bin2o writes next to the shader objects: those must exist
# first (order-only; the .d files track which source includes which).
$(CPP_OFILES): | $(SHADER_OFILES)

%.vpo.o: %.vpo
	@echo $(notdir $<)
	@$(bin2o)

%.fpo.o: %.fpo
	@echo $(notdir $<)
	@$(bin2o)

%.job.o: %.job
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
