# Rig Kontrol 3 for macOS: the Core Audio driver, the MIDI helper and RK3 Mapper.
#
#   make          build the three components into build/ and mapper/build/
#   make test     unit tests, no hardware needed
#   make reload   swap the driver into an existing install
#   make clean

VERSION := $(shell cat VERSION)
CC      := clang
CFLAGS  := -Wall -Wextra -O2 -fobjc-arc -mmacosx-version-min=14.0
B       := build
DRIVER  := $(B)/RigKontrol3.driver
HELPER  := $(B)/rk3midihelper
HAL     := /Library/Audio/Plug-Ins/HAL

# Ad hoc signing, which runs on the Mac that built it. A release build passes
# its own command here.
SIGN ?= codesign --force --sign -
SETVERSION = /usr/libexec/PlistBuddy -c 'Set :CFBundleShortVersionString $(VERSION)'

.PHONY: all driver helper mapper test reload clean

all: driver helper mapper

driver: $(DRIVER)
$(DRIVER): $(wildcard driver/*) VERSION
	rm -rf $@
	mkdir -p $@/Contents/MacOS $@/Contents/Resources
	cp driver/Info.plist $@/Contents/
	cp driver/DeviceIcon.png $@/Contents/Resources/
	$(SETVERSION) $@/Contents/Info.plist
	$(CC) $(CFLAGS) -bundle driver/rk3_device.c driver/rk3_host.m driver/codec_mode2.c \
		-framework CoreFoundation -framework CoreAudio -framework Foundation \
		-framework IOKit -framework IOUSBHost -o $@/Contents/MacOS/RigKontrol3
	$(SIGN) $@

helper: $(HELPER)
$(HELPER): $(wildcard helper/*.c helper/*.h) driver/rk3_ports.h
	mkdir -p $(B)
	$(CC) $(CFLAGS) helper/main.c helper/rk3_midi.c -framework CoreFoundation -framework CoreMIDI -framework IOKit -o $@
	$(SIGN) --identifier dev.cuza.rk3.midihelper $@

mapper:
	$(MAKE) -C mapper app VERSION=$(VERSION) SIGN='$(SIGN)'

test:
	mkdir -p $(B)
	$(CC) $(CFLAGS) tests/codectest.c driver/codec_mode2.c -o $(B)/codectest && $(B)/codectest
	$(CC) $(CFLAGS) tests/miditest.c helper/rk3_midi.c -framework CoreFoundation -framework CoreMIDI -o $(B)/miditest && $(B)/miditest
	$(MAKE) -C mapper test

# Replace the driver in an existing install and restart only the process that
# hosts it. coreaudiod keeps running, so other audio is not interrupted. The
# host ignores SIGTERM and would keep running the old code, hence SIGKILL.
reload: driver
	sudo rm -rf $(HAL)/RigKontrol3.driver
	sudo cp -R $(DRIVER) $(HAL)/
	sudo codesign --force --sign - $(HAL)/RigKontrol3.driver
	sudo pkill -9 -f 'Core Audio Driver \(RigKontrol3' || true

clean:
	rm -rf $(B) mapper/build
