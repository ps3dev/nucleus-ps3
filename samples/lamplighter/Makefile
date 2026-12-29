#---------------------------------------------------------------------------------
# lamplighter: a small third-person game: light the lamps of a village, linking libnucleus.a
# and libaudiomix
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	$(notdir $(CURDIR))
BUILD		:=	build
SOURCES		:=	source
INCLUDES	:=	../camera_demo/source

TITLE		:=	nucleus lamplighter
APPID		:=	NUCL00008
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
export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir))
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
export LD		:=	$(CXX)
# models/make_robot.py writes the two robots as .glb in the build directory; they are converted and
# linked in with bin2o: player_nmdl.h declares player_nmdl[] and player_nmdl_size
export ROBOT	:=	$(CURDIR)/models/make_robot.py
export NMDLFILES	:=	player.nmdl guard.nmdl
export BINOFILES	:=	$(addsuffix .o,$(NMDLFILES))
export SRCOFILES	:=	$(CPPFILES:.cpp=.o)
export OFILES	:=	$(BINOFILES) $(SRCOFILES)

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
					$(foreach dir,$(LIBDIRS),-I$(dir)/include) \
					$(LIBPSL1GHT_INC) -I$(PORTLIBS)/include \
					-I$(CURDIR)/$(BUILD)

export LIBPATHS	:=	$(foreach dir,$(LIBDIRS),-L$(dir)/lib) \
					$(LIBPSL1GHT_LIB) -L$(PORTLIBS)/lib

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

.SECONDARY: $(NMDLFILES) $(NMDLFILES:.nmdl=.glb)

%.glb: $(ROBOT)
	@echo $@
	@python3 $< $* $@

%.nmdl: %.glb $(NUCLEUS)/tools/nmdlconv.py
	@python3 $(NUCLEUS)/tools/nmdlconv.py $< $@

%.nmdl.o: %.nmdl
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
