#---------------------------------------------------------------------------------
.SUFFIXES:
#---------------------------------------------------------------------------------

ifeq ($(strip $(DEVKITARM)),)
$(error "Please set DEVKITARM in your environment. export DEVKITARM=<path to>devkitARM")
endif

TOPDIR ?= $(CURDIR)
include $(DEVKITARM)/3ds_rules

#---------------------------------------------------------------------------------
# TARGET is the name of the output
# BUILD is the directory where object files & intermediate files will be placed
# SOURCES is a list of directories containing source code
# DATA is a list of directories containing data files
# INCLUDES is a list of directories containing header files
#---------------------------------------------------------------------------------
TARGET		:=	telescope3ds
BUILD		:=	build
SOURCES		:=	source codecs
DATA		:=	data
INCLUDES	:=	include codecs

# make CODEC_BENCH=1: telescope3ds-bench.cxi, with the codecs of bench/ to compare them on the console
ifeq ($(CODEC_BENCH),1)
TARGET		:=	telescope3ds-bench
BUILD		:=	build_bench
SOURCES		+=	bench
endif

#---------------------------------------------------------------------------------
# options for code generation
#---------------------------------------------------------------------------------
ARCH	:=	-march=armv6k -mtune=mpcore -mfloat-abi=hard -mtp=soft

DEFINES	:=	-D__3DS__
ifeq ($(CODEC_BENCH),1)
DEFINES	+=	-DCODEC_BENCH
endif

ifeq ($(BUILD_FOR_GDB),1)
	OPTFLAGS := -O0
	LIBS := -lctrud
else
	OPTFLAGS := -O2 -fomit-frame-pointer
	LIBS := -lctru
endif

COMMON_FLAGS =\
		-g \
		-Wall \
		-Wextra \
		-Werror \
		-mword-relocations \
		-ffunction-sections \
		-fdata-sections \
		$(OPTFLAGS) \
		$(ARCH) \
		$(DEFINES) \
		$(INCLUDE)

CFLAGS		:= -std=gnu23 $(COMMON_FLAGS)

CXXFLAGS	:= -fno-rtti -fno-exceptions -std=gnu++17 $(COMMON_FLAGS)

ASFLAGS	:=	-g $(ARCH)
LDFLAGS	=	-specs=3dsx.specs -g $(ARCH) -Wl,-Map,$(notdir $*.map),-wrap,exit,--section-start,.text=0x14000000

LIBS	:=	-lctru

#---------------------------------------------------------------------------------
# list of directories containing libraries, this must be the top level containing
# include and lib
#---------------------------------------------------------------------------------
LIBDIRS	:=	$(CTRULIB)


#---------------------------------------------------------------------------------
# no real need to edit anything past this point unless you need to add additional
# rules for different file extensions
#---------------------------------------------------------------------------------
ifneq ($(BUILD),$(notdir $(CURDIR)))
#---------------------------------------------------------------------------------

export OUTPUT	:=	$(CURDIR)/$(TARGET)
export TOPDIR	:=	$(CURDIR)

export VPATH	:=	$(foreach dir,$(SOURCES),$(CURDIR)/$(dir)) \
			$(foreach dir,$(DATA),$(CURDIR)/$(dir))

export DEPSDIR	:=	$(CURDIR)/$(BUILD)

CFILES		:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.c)))
CPPFILES	:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
SFILES		:=	$(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.s)))
BINFILES	:=	$(foreach dir,$(DATA),$(notdir $(wildcard $(dir)/*.*)))

#---------------------------------------------------------------------------------
# use CXX for linking C++ projects, CC for standard C
#---------------------------------------------------------------------------------
ifeq ($(strip $(CPPFILES)),)
#---------------------------------------------------------------------------------
	export LD	:=	$(CC)
#---------------------------------------------------------------------------------
else
#---------------------------------------------------------------------------------
	export LD	:=	$(CXX)
#---------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------

export OFILES_BIN	:=	$(addsuffix .o,$(BINFILES))
export OFILES_SRC	:=	$(CPPFILES:.cpp=.o) $(CFILES:.c=.o) $(SFILES:.s=.o)
export OFILES 		:=	$(OFILES_BIN) $(OFILES_SRC)
export HFILES_BIN	:=	$(addsuffix .h,$(subst .,_,$(BINFILES)))

export INCLUDE	:=	$(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
			$(foreach dir,$(LIBDIRS),-I$(dir)/include) \
			-I$(CURDIR)/$(BUILD)

export LIBPATHS	:=	$(foreach dir,$(LIBDIRS),-L$(dir)/lib)

.PHONY: $(BUILD) clean all

#---------------------------------------------------------------------------------
all: $(BUILD)

$(BUILD):
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

#---------------------------------------------------------------------------------
clean:
	@echo clean ...
	@rm -fr $(BUILD) $(TARGET).cxi $(TARGET).elf


#---------------------------------------------------------------------------------
else
.PHONY:	all

DEPENDS	:=	$(OFILES:.o=.d)

#---------------------------------------------------------------------------------
# main targets
#---------------------------------------------------------------------------------
all	:	$(OUTPUT).cxi

$(OUTPUT).cxi	:	$(OUTPUT).elf $(TOPDIR)/telescope3ds.rsf
	@# Sections padded to pages (no -nocodepadding, this is not a KIP): stock Luma loads the file as
	@# /luma/sysmodules/0004013000006A02.cxi and copies the code as it is
	@makerom -f ncch -rsf $(word 2,$^) -o $@ -elf $<
	@echo built ... $(notdir $@)

$(OUTPUT).elf	:	$(OFILES)

%.elf: $(OFILES)
	@echo linking $(notdir $@)
	@$(LD) $(LDFLAGS) $(OFILES) $(LIBPATHS) $(LIBS) -o $@
	@$(NM) -CSn $@ > $(notdir $*.lst)

$(OFILES_SRC)	: $(HFILES_BIN)

# Name of this build, shown by the viewers: the version from git and a fingerprint of the sources
# (without changes since a tag: v1.2.0+1a2b3c). The file only changes when the name does
BUILD_ID	:=	$(shell cd $(TOPDIR)/.. && echo "$$(git describe --tags --always 2>/dev/null | sed 's/-g[0-9a-f]*$$//')+$$(find module/source module/codecs module/include module/Makefile module/telescope3ds.rsf web/index.html -type f 2>/dev/null | LC_ALL=C sort | xargs cat | sha1sum | cut -c1-6)")
streamer.o	:	version.h
version.h	:	FORCE
	@echo '#define BUILD_ID "$(BUILD_ID)"' | cmp -s - $@ || echo '#define BUILD_ID "$(BUILD_ID)"' > $@
.PHONY:	FORCE
FORCE:

# The web viewer, compressed, as an array
web.o	:	page.h

page.h	:	$(TOPDIR)/../web/index.html version.h
	@echo $(notdir $<)
	@(echo 'static const u8 webPage[] = {'; sed 's/@BUILD@/$(BUILD_ID)/' $< | gzip -9nc | od -An -v -tu1 | sed 's/  */,/g; s/^,//; s/$$/,/'; echo '};') > $@

#---------------------------------------------------------------------------------
# you need a rule like this for each extension you use as binary data
#---------------------------------------------------------------------------------
%.bin.o	%_bin.h :	%.bin
#---------------------------------------------------------------------------------
	@echo $(notdir $<)
	@$(bin2o)

-include $(DEPENDS)

#---------------------------------------------------------------------------------------
endif
#---------------------------------------------------------------------------------------
