#---------------------------------------------------------------------------------
# nucleus-ps3: builds lib/libnucleus.a, then the samples.
#
#   make            library + samples
#   make lib        library only
#   make samples    samples only (builds the library first)
#   make clean
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	libnucleus
BUILD		:=	build
SOURCES		:=	src
INCLUDES	:=	include

SAMPLES		:=	samples/camera_demo

#---------------------------------------------------------------------------------
# code generation: C++17, no exceptions, no RTTI
#---------------------------------------------------------------------------------
CFLAGS		=	-O2 -Wall -Wextra -mcpu=cell $(MACHDEP) $(INCLUDE)
CXXFLAGS	=	$(CFLAGS) -std=gnu++17 -fno-exceptions -fno-rtti

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/lib/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir))
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
export OFILES	:=	$(CPPFILES:.cpp=.o)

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

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
