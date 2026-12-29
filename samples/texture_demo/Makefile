#---------------------------------------------------------------------------------
# texture_demo: texture tests (layouts, mip levels, filtering, PNG and JPEG), linking libnucleus.a
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	$(notdir $(CURDIR))
BUILD		:=	build
SOURCES		:=	source
DATA		:=	data
INCLUDES	:=

TITLE		:=	nucleus texture demo
APPID		:=	NUCL00002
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

LIBS		:=	-lnucleus -lspumarsjq -lspumars -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm
LIBDIRS		:=	$(NUCLEUS)

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir)) \
					$(foreach dir,$(DATA),$(CURDIR)/$(dir))
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
BINFILES	:=	$(foreach dir,$(DATA),$(notdir $(wildcard $(dir)/*.png $(dir)/*.jpg $(dir)/*.dds)))
export LD		:=	$(CXX)
# data/*.png, *.jpg, *.dds are linked in with bin2o: emblem.png gives emblem_png.h declaring
# emblem_png[] and emblem_png_size
export BINOFILES	:=	$(addsuffix .o,$(BINFILES))
export SRCOFILES	:=	$(CPPFILES:.cpp=.o)
export OFILES	:=	$(BINOFILES) $(SRCOFILES)

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
					$(foreach dir,$(LIBDIRS),-I$(dir)/include) \
					$(LIBPSL1GHT_INC) \
					-I$(CURDIR)/$(BUILD)

export LIBPATHS	:=	$(foreach dir,$(LIBDIRS),-L$(dir)/lib) \
					$(LIBPSL1GHT_LIB)

.PHONY: $(BUILD) clean run pkg

$(BUILD):
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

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

# the sources include the headers bin2o writes next to the objects
$(SRCOFILES): $(BINOFILES)

%.png.o: %.png
	@echo $(notdir $<)
	@$(bin2o)

%.jpg.o: %.jpg
	@echo $(notdir $<)
	@$(bin2o)

%.dds.o: %.dds
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
