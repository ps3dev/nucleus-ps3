#---------------------------------------------------------------------------------
# nucleus-ps3: builds lib/libnucleus.a, then the samples.
#
#   make            library + samples
#   make lib        library only
#   make samples    samples only (builds the library first)
#   make clean
#
# Built-in shaders: shaders/*.vcg and *.fcg, compiled offline and linked into the library.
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
INCLUDES	:=	include

SAMPLES		:=	samples/camera_demo samples/texture_demo samples/model_demo

#---------------------------------------------------------------------------------
# code generation: C++17, no exceptions, no RTTI
#---------------------------------------------------------------------------------
CFLAGS		=	-O2 -Wall -Wextra -mcpu=cell $(MACHDEP) $(INCLUDE)
CXXFLAGS	=	$(CFLAGS) -std=gnu++17 -fno-exceptions -fno-rtti

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/lib/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES) $(SHADERS),$(CURDIR)/$(dir))
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
VCGFILES	:=	$(foreach dir,$(SHADERS),$(notdir $(wildcard $(dir)/*.vcg)))
FCGFILES	:=	$(foreach dir,$(SHADERS),$(notdir $(wildcard $(dir)/*.fcg)))

# Built-in shaders are compiled offline (rsx-cgc) and linked in as data: <name>.vpo.o / .fpo.o
# define the symbols <name>_vpo / <name>_fpo, declared in the generated <name>_vpo.h / _fpo.h.
export SHADER_OFILES	:=	$(VCGFILES:.vcg=.vpo.o) $(FCGFILES:.fcg=.fpo.o)
export CPP_OFILES		:=	$(CPPFILES:.cpp=.o)
export OFILES			:=	$(SHADER_OFILES) $(CPP_OFILES)

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
					$(LIBPSL1GHT_INC) \
					-I$(CURDIR)/$(BUILD)

.PHONY: all lib samples $(BUILD) clean $(SAMPLES)

all: samples

lib: $(BUILD)

samples: $(SAMPLES)

$(SAMPLES): lib
	@$(MAKE) --no-print-directory -C $@

$(BUILD):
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

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
