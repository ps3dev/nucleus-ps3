#---------------------------------------------------------------------------------
# model_demo: glTF models converted at build time (tools/nmdlconv.py), linking libnucleus.a
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	$(notdir $(CURDIR))
BUILD		:=	build
SOURCES		:=	source
MODELS		:=	models
INCLUDES	:=

TITLE		:=	nucleus model demo
APPID		:=	NUCL00003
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
					$(foreach dir,$(MODELS),$(CURDIR)/$(dir))
export MODELFILES	:=	$(foreach dir,$(MODELS),$(wildcard $(CURDIR)/$(dir)/*))
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
GLTFFILES	:=	$(foreach dir,$(MODELS),$(notdir $(wildcard $(dir)/*.gltf $(dir)/*.glb)))
export LD		:=	$(CXX)
# models/*.gltf (with their buffers and images) and *.glb are converted to .nmdl in the build
# directory, then linked in with bin2o: house.gltf gives house_nmdl.h declaring house_nmdl[]
# and house_nmdl_size
export NMDLFILES	:=	$(addsuffix .nmdl,$(basename $(GLTFFILES)))
export BINOFILES	:=	$(addsuffix .o,$(NMDLFILES))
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

# Converted models stay in the build directory (they are intermediate files otherwise).
.SECONDARY: $(NMDLFILES)

# Any model file (a .bin or image too) or the converter changes: convert again.
%.nmdl: %.gltf $(MODELFILES) $(NUCLEUS)/tools/nmdlconv.py
	@python3 $(NUCLEUS)/tools/nmdlconv.py $(CONVFLAGS) $< $@

%.nmdl: %.glb $(MODELFILES) $(NUCLEUS)/tools/nmdlconv.py
	@python3 $(NUCLEUS)/tools/nmdlconv.py $(CONVFLAGS) $< $@

# A low limit, so the knot is split into several meshes (tests the splitting).
knot.nmdl: CONVFLAGS := --max-vertices 1500

%.nmdl.o: %.nmdl
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
