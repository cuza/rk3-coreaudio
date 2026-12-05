# Rig Kontrol 3 for macOS: the Core Audio driver, the MIDI helper, RK3 Mapper
# and the installer package that puts them in place.
#
#   make            build the three components into build/ and mapper/build/
#   make test       unit tests, no hardware needed
#   make pkg        build/RigKontrol3-<version>.pkg
#   make install    build the package and install it (asks for an administrator password)
#   make uninstall  remove everything the package installed
#   make reload     developers: swap the driver into an existing install
#   make notarize   submit the package to Apple and staple the ticket

VERSION := $(shell cat VERSION)
CC      := clang
CFLAGS  := -Wall -Wextra -O2 -fobjc-arc -mmacosx-version-min=14.0
B       := build
DRIVER  := $(B)/RigKontrol3.driver
HELPER  := $(B)/rk3midihelper
APP     := mapper/build/RK3 Mapper.app
PKG     := $(B)/RigKontrol3-$(VERSION).pkg
HAL     := /Library/Audio/Plug-Ins/HAL
SUPPORT := /Library/Application Support/RigKontrol3

# Developer ID identities from the keychain. Without them the build is signed
# ad hoc: fine on the Mac that built it, refused by Gatekeeper anywhere else.
IDENTITY           ?= $(shell security find-identity -v -p codesigning | awk '/Developer ID Application/ {print $$2; exit}')
INSTALLER_IDENTITY ?= $(shell security find-identity -v | awk '/Developer ID Installer/ {print $$2; exit}')
NOTARY_PROFILE     ?= rigkontrol3
SIGN = codesign --force --options runtime $(if $(IDENTITY),--timestamp,--timestamp=none) --sign "$(or $(IDENTITY),-)"
SETVERSION = /usr/libexec/PlistBuddy -c 'Set :CFBundleShortVersionString $(VERSION)'

.PHONY: all driver helper mapper test pkg install uninstall reload notarize clean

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
	$(CC) $(CFLAGS) helper/main.c helper/rk3_midi.c -framework CoreFoundation -framework CoreMIDI -o $@
	$(SIGN) --identifier dev.cuza.rk3.midihelper $@

mapper:
	$(MAKE) -C mapper app VERSION=$(VERSION) SIGN='$(SIGN)'

test:
	mkdir -p $(B)
	$(CC) $(CFLAGS) tests/codectest.c driver/codec_mode2.c -o $(B)/codectest && $(B)/codectest
	$(CC) $(CFLAGS) tests/miditest.c helper/rk3_midi.c -framework CoreFoundation -framework CoreMIDI -o $(B)/miditest && $(B)/miditest
	$(MAKE) -C mapper test

# The package lays the files out as they sit on disk. Installer would otherwise
# "relocate" a bundle to another copy it finds, such as the one in build/, so
# every bundle is marked as not relocatable.
pkg: all
	rm -rf $(B)/root $(B)/dist && mkdir -p $(B)/root$(HAL) "$(B)/root$(SUPPORT)" $(B)/root/Library/LaunchAgents $(B)/root/Applications $(B)/dist
	cp -R $(DRIVER) $(B)/root$(HAL)/
	cp $(HELPER) installer/uninstall.sh LICENSE helper/midi.conf.example "$(B)/root$(SUPPORT)/"
	cp installer/dev.cuza.rk3.midihelper.plist $(B)/root/Library/LaunchAgents/
	cp -R "$(APP)" $(B)/root/Applications/
	pkgbuild --analyze --root $(B)/root $(B)/components.plist >/dev/null
	sed -i '' '/BundleIsRelocatable/{n;s/<true\/>/<false\/>/;}' $(B)/components.plist
	pkgbuild --root $(B)/root --component-plist $(B)/components.plist --scripts installer/scripts \
		--identifier dev.cuza.rk3 --version $(VERSION) --install-location / $(B)/dist/RigKontrol3.pkg >/dev/null
	sed 's/@VERSION@/$(VERSION)/' installer/distribution.xml > $(B)/distribution.xml
	cp LICENSE installer/resources/LICENSE.txt
	productbuild --distribution $(B)/distribution.xml --resources installer/resources --package-path $(B)/dist \
		$(if $(INSTALLER_IDENTITY),--sign "$(INSTALLER_IDENTITY)") "$(PKG)" >/dev/null
	rm -f installer/resources/LICENSE.txt
	@echo "built $(PKG)$(if $(INSTALLER_IDENTITY),, (unsigned: no Developer ID Installer certificate in the keychain))"

install: pkg
	sudo installer -pkg "$(PKG)" -target /

uninstall:
	sudo sh installer/uninstall.sh

# Replace the driver in an existing install and restart only the process that
# hosts it. coreaudiod keeps running, so other audio is not interrupted. The
# host ignores SIGTERM and would keep running the old code, hence SIGKILL.
reload: driver
	sudo rm -rf $(HAL)/RigKontrol3.driver
	sudo cp -R $(DRIVER) $(HAL)/
	sudo pkill -9 -f 'Core Audio Driver \(RigKontrol3' || true

notarize: pkg
	@test -n "$(IDENTITY)" -a -n "$(INSTALLER_IDENTITY)" || \
		{ echo "notarize needs a Developer ID Application and a Developer ID Installer certificate"; exit 1; }
	xcrun notarytool submit "$(PKG)" --keychain-profile $(NOTARY_PROFILE) --wait
	xcrun stapler staple "$(PKG)"

clean:
	rm -rf $(B) mapper/build
