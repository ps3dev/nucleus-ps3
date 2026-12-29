#---------------------------------------------------------------------------------
# camera_demo: sample application linking libnucleus.a. Its SPU job, in spu/, is built with
# nucleus' spu/Makefile and linked in with bin2o (load_job).
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	$(notdir $(CURDIR))
BUILD		:=	build
SOURCES		:=	source
INCLUDES	:=	spu

TITLE		:=	nucleus camera demo
APPID		:=	NUCL00001
CONTENTID	:=	UP0001-$(APPID)_00-0000000000000000

# the repository root: holds include/ and lib/ of the engine (set once, in the first pass)
ifeq ($(strip $(NUCLEUS)),)
export NUCLEUS	:=	$(abspath $(CURDIR)/../..)
endif

CFLAGS		=	-O2 -Wall -Wextra -mcpu=cell $(MACHDEP) $(INCLUDE)
CXXFLAGS	=	$(CFLAGS) -std=gnu++17 -fno-exceptions -fno-rtti
# make PROFILE=1 (passed down from the top Makefile too): the engine's profile build, which
# must match the library's (nucleus/profile.hpp).
ifneq ($(strip $(PROFILE)),)
CFLAGS		+=	-DNUCLEUS_PROFILE
endif
LDFLAGS		=	$(MACHDEP) -Wl,-Map,$(notdir $@).map

LIBS		:=	-lnucleus -laudiomix -lspumarsjq -lspumars -laudio -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lz -lrt -llv2 -lm
LIBDIRS		:=	$(NUCLEUS)

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir)) $(CURDIR)/$(BUILD)/spu
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
export LD		:=	$(CXX)
JOBFILES	:=	$(notdir $(wildcard spu/*.c))
export JOB_OFILES	:=	$(JOBFILES:.c=.job.o)
export CPP_OFILES	:=	$(CPPFILES:.cpp=.o)
export OFILES	:=	$(JOB_OFILES) $(CPP_OFILES)

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
					$(foreach dir,$(LIBDIRS),-I$(dir)/include) \
					$(LIBPSL1GHT_INC) -I$(PORTLIBS)/include \
					-I$(CURDIR)/$(BUILD)

export LIBPATHS	:=	$(foreach dir,$(LIBDIRS),-L$(dir)/lib) \
					$(LIBPSL1GHT_LIB) -L$(PORTLIBS)/lib

.PHONY: $(BUILD) spujobs clean run pkg

$(BUILD): spujobs
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

# The SPU job first: the program embeds it.
spujobs:
	@$(MAKE) --no-print-directory -C $(NUCLEUS)/spu SRCDIR=$(CURDIR)/spu OUTDIR=$(CURDIR)/$(BUILD)/spu

clean:
	@echo clean ...
	@rm -fr $(BUILD) $(OUTPUT).elf $(OUTPUT).self $(OUTPUT).fake.self $(OUTPUT).pkg $(OUTPUT).gnpdrm.pkg

run:
	ps3load $(OUTPUT).self

pkg: $(BUILD) $(OUTPUT).pkg

#---------------------------------------------------------------------------------
else
#---------------------------------------------------------------------------------

DEPENDS	:=	$(OFILES:.o=.d)

$(OUTPUT).self: $(OUTPUT).elf
$(OUTPUT).elf: $(OFILES) $(NUCLEUS)/lib/libnucleus.a

# The sources include the header bin2o writes next to the job object.
$(CPP_OFILES): | $(JOB_OFILES)

%.job.o: %.job
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
