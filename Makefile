#---------------------------------------------------------------------------------
# nucleus-ps3: builds lib/libnucleus.a, then the samples and examples.
#
#   make            library + samples + examples
#   make lib        library only
#   make samples    samples only (builds the library first)
#   make examples   the short example programs only (builds the library first)
#   make install    lib/libnucleus.a into $(PSL1GHT)/ppu/lib, include/nucleus into
#                   $(PSL1GHT)/ppu/include, the converters (tools/*.py) into $(PSL1GHT)/bin.
#                   INSTALL_DIR=<dir> installs elsewhere. SPU jobs build through
#                   spu/Makefile, which finds their headers in the repository.
#   make doc        the API reference (HTML) from the public headers, into docs/; needs Doxygen
#   make clean
#   make PROFILE=1     profile build: the release build with GPU and PPU timing, stats, dumps
#                      (NUCLEUS_PROFILE, see include/nucleus/profile.hpp)
#   make DEBUG=1       PSL1GHT's build for a debugger; goes with PROFILE=1 too
#   make DEBUG_RSX=1   library with GPU fault diagnostics (see Renderer::stalled)
#
# Built-in shaders: shaders/*.vcg and *.fcg, compiled offline and linked into the library.
# Built-in SPU jobs: spu/*.c, built by spu/Makefile (spu-gcc) and linked in the same way.
# Built-in font: src/fonts/*.nfont, made by tools/fontconv.py, linked in as it is.
#---------------------------------------------------------------------------------
.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Please set PSL1GHT in your environment. export PSL1GHT=<path>")
endif

include $(PSL1GHT)/ppu_rules

TARGET		:=	libnucleus
BUILD		:=	build
SOURCES		:=	src src/animation src/physics src/terrain
SHADERS		:=	shaders
FONTS		:=	src/fonts
SPUJOBS		:=	spu src/physics/spu
INCLUDES	:=	include

SAMPLES		:=	samples/camera_demo samples/texture_demo samples/model_demo samples/spu_demo samples/audio_demo \
				samples/physics_demo samples/crate_game samples/lamplighter

#---------------------------------------------------------------------------------
# code generation: C++17, no exceptions, no RTTI
#---------------------------------------------------------------------------------
CFLAGS		=	-O2 -Wall -Wextra -mcpu=cell $(MACHDEP) $(INCLUDE)
CXXFLAGS	=	$(CFLAGS) -std=gnu++17 -fno-exceptions -fno-rtti

# make PROFILE=1: the profile build (NUCLEUS_PROFILE). The library, its SPU jobs and the samples
# follow it; rebuild everything when switching (make clean).
ifneq ($(strip $(PROFILE)),)
CFLAGS		+=	-DNUCLEUS_PROFILE
endif

# make DEBUG_RSX=1: GPU fault diagnostics (a label after every draw, FIFO dump in the stall log).
# Rebuild the library when switching (make clean).
ifneq ($(strip $(DEBUG_RSX)),)
CFLAGS		+=	-DNUCLEUS_DEBUG_RSX
endif

#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/lib/$(TARGET)
export VPATH	:=	$(foreach dir,$(SOURCES) $(SHADERS) $(FONTS),$(CURDIR)/$(dir)) $(CURDIR)/$(BUILD)/spu
export DEPSDIR	:=	$(CURDIR)/$(BUILD)
export BUILDDIR	:=	$(CURDIR)/$(BUILD)

CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
VCGFILES	:=	$(foreach dir,$(SHADERS),$(notdir $(wildcard $(dir)/*.vcg)))
FCGFILES	:=	$(foreach dir,$(SHADERS),$(notdir $(wildcard $(dir)/*.fcg)))
JOBFILES	:=	$(foreach dir,$(SPUJOBS),$(notdir $(wildcard $(dir)/*.c)))
FONTFILES	:=	$(foreach dir,$(FONTS),$(notdir $(wildcard $(dir)/*.nfont)))

# Built-in shaders are compiled offline (rsx-cgc) and linked in as data: <name>.vpo.o / .fpo.o
# define the symbols <name>_vpo / <name>_fpo, declared in the generated <name>_vpo.h / _fpo.h.
export SHADER_OFILES	:=	$(VCGFILES:.vcg=.vpo.o) $(FCGFILES:.fcg=.fpo.o) $(JOBFILES:.c=.job.o) \
							$(FONTFILES:.nfont=.nfont.o)
export CPP_OFILES		:=	$(CPPFILES:.cpp=.o)
export OFILES			:=	$(SHADER_OFILES) $(CPP_OFILES)

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
					$(LIBPSL1GHT_INC) \
					-I$(CURDIR)/$(BUILD)

.PHONY: all lib samples examples spujobs $(BUILD) install doc clean $(SAMPLES)

all: samples examples

lib: $(BUILD)

samples: $(SAMPLES)

$(SAMPLES): lib
	@$(MAKE) --no-print-directory -C $@

examples: lib
	@$(MAKE) --no-print-directory -C $@

# SPU jobs first: the library embeds them.
spujobs:
	@for d in $(SPUJOBS); do \
		$(MAKE) --no-print-directory -C spu SRCDIR=$(CURDIR)/$$d OUTDIR=$(CURDIR)/$(BUILD)/spu PROFILE=$(PROFILE) || exit 1; \
	done

$(BUILD): spujobs
	@mkdir -p $@ lib
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

# The installed headers replace the previous ones as a whole, so none outlive a rename. A game
# using the installed library builds with PROFILE=1 exactly when the library was (nucleus/profile.hpp).
INSTALL_DIR	?=	$(PSL1GHT)

install: lib
	@echo install ... $(INSTALL_DIR)
	@mkdir -p $(INSTALL_DIR)/ppu/lib $(INSTALL_DIR)/ppu/include $(INSTALL_DIR)/bin
	@cp -fv lib/$(TARGET).a $(INSTALL_DIR)/ppu/lib
	@rm -fr $(INSTALL_DIR)/ppu/include/nucleus
	@cp -frv include/nucleus $(INSTALL_DIR)/ppu/include
	@# together: nmdlconv.py imports ddsconv.py from its own directory
	@for f in tools/*.py; do cp -fv $$f $(INSTALL_DIR)/bin && chmod 755 $(INSTALL_DIR)/bin/$${f#tools/}; done

doc:
	@rm -fr docs
	@doxygen doxygen.conf

clean:
	@echo clean ...
	@rm -fr $(BUILD) lib
	@for s in $(SAMPLES); do $(MAKE) --no-print-directory -C $$s clean; done
	@$(MAKE) --no-print-directory -C examples clean

#---------------------------------------------------------------------------------
else
#---------------------------------------------------------------------------------

DEPENDS	:=	$(OFILES:.o=.d)

$(OUTPUT).a: $(OFILES)

# The sources include the headers bin2o writes next to the shader objects: those must exist
# first (order-only; the .d files track which source includes which).
$(CPP_OFILES): | $(SHADER_OFILES)

# Shared shader code (#include "<name>.cgh", found beside the shader): rsx-cgc writes which
# shader includes what to <name>.vpo.d / .fpo.d, read with the sources' .d files (DEPENDS).
# Set here, in the build pass: $@ must expand per shader.
CGCFLAGS	=	-MD -MF $@.d -MP

%.vpo.o: %.vpo
	@echo $(notdir $<)
	@$(bin2o)

%.fpo.o: %.fpo
	@echo $(notdir $<)
	@$(bin2o)


%.job.o: %.job
	@echo $(notdir $<)
	@$(bin2o)

%.nfont.o: %.nfont
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------
