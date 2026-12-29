#---------------------------------------------------------------------------------
# audio_demo: sounds synthesized at build time (sounds/make_sounds.py, tools/vagconv.py),
# linking libnucleus.a and libaudiomix
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	$(notdir $(CURDIR))
BUILD		:=	build
SOURCES		:=	source
INCLUDES	:=

TITLE		:=	nucleus audio demo
APPID		:=	NUCL00005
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

LIBS		:=	-lnucleus -laudiomix -lspumarsjq -lspumars -laudio -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm
LIBDIRS		:=	$(NUCLEUS)

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir))
export SOUNDGEN	:=	$(CURDIR)/sounds/make_sounds.py
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
export LD		:=	$(CXX)
# The sounds are made in the build directory; the short ones are linked in with bin2o
# (chime.wav gives chime_wav.h declaring chime_wav[] and chime_wav_size), the music stays a
# file there, build/music.wav and build/music.vag, which the demo streams.
export BINFILES	:=	chime.wav hum.wav bell.vag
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
# the music: files the demo streams, made with it (order-only: not linked)
$(OUTPUT).elf: $(OFILES) $(NUCLEUS)/lib/libnucleus.a | music.wav music.vag

# the sources include the headers bin2o writes next to the objects
$(SRCOFILES): $(BINOFILES)

# Made sounds stay in the build directory (they are intermediate files otherwise).
.SECONDARY: chime.wav hum.wav bell.wav music.wav bell.vag music.vag

sounds.stamp: $(SOUNDGEN)
	@echo sounds
	@python3 $(SOUNDGEN) .
	@touch $@

chime.wav hum.wav bell.wav music.wav: sounds.stamp

bell.vag: bell.wav $(NUCLEUS)/tools/vagconv.py
	@python3 $(NUCLEUS)/tools/vagconv.py $< $@

music.vag: music.wav $(NUCLEUS)/tools/vagconv.py
	@python3 $(NUCLEUS)/tools/vagconv.py --loop $< $@

%.wav.o: %.wav
	@echo $(notdir $<)
	@$(bin2o)

%.vag.o: %.vag
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
