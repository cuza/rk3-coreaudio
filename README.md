# Rig Kontrol 3 for macOS

Native Instruments stopped supporting the Rig Kontrol 3 on the Mac years ago, and its driver does not load on Apple Silicon. This project makes the pedal work again: as an audio interface, as a MIDI foot controller, and with an editor for what each control sends.

It is independent software. Native Instruments did not make it and does not support it. "Rig Kontrol", "Guitar Rig" and "Native Instruments" are trademarks of Native Instruments GmbH.

## What you get

- **An audio interface.** The pedal appears in Core Audio as "RigKontrol 3": two inputs, two outputs, 24 bit, at 44.1, 48, 96 or 192 kHz. Any application can use it.
- **A MIDI foot controller.** The nine footswitches, the treadle and the two rear pedal jacks send MIDI on the source "RigKontrol 3". The switch LEDs and the display work.
- **The MIDI jacks.** The connectors on the back appear as "RigKontrol 3 MIDI In" and "RigKontrol 3 MIDI Out". These have not been tried with a MIDI device attached.
- **RK3 Mapper.** An app with a picture of the pedal. Click a control and choose what it sends.

## Requirements

- A Mac with Apple Silicon
- macOS 14 or later
- A Rig Kontrol 3. This was built and tested with firmware version 13, the last one Native Instruments shipped.

## Install

Download `RigKontrol3-<version>.pkg` from the releases page and open it.

Audio pauses for a few seconds at the end of a first install, while macOS loads the driver. An update does not interrupt other audio.

Then plug in the pedal. The display shows the sample rate and then `Con`. Choose "RigKontrol 3" as the audio device in your application or in Audio MIDI Setup, and as a MIDI input for the foot controls.

To remove everything:

```sh
sudo "/Library/Application Support/RigKontrol3/uninstall.sh"
```

Your mapping in `~/.config/rk3` is kept.

## Latency

The driver adds 8 ms to the IO buffer at every sample rate: 6.5 ms on the input side and 1.5 ms on the output side. With a 64-frame buffer at 48 kHz, a signal takes about 9.3 ms from input to output, plus the time the pedal's own converters need. That figure is the driver's budget. Nobody has measured it with a loopback cable yet.

## Mapping the controls

Open RK3 Mapper from Applications. Click a switch or a pedal in the picture, change it in the panel on the right, and press Save & Apply. The change takes effect at once.

Each footswitch can send a Control Change, a note, a Program Change, pitchbend, pressure, or a transport message, on its own channel if you like. The modes are:

| Mode | What it does |
|---|---|
| Gate | Sends the on value on press and the off value on release |
| Toggle | Each press flips between the on and off values |
| Trigger | Sends one value on each press |
| Increment | Each press adds a step to the last value, within a range |
| Hold | Works like Gate, and sends a second number when held |
| Tap | A quick tap sends one number, a long press another |

Each pedal sends a Control Change, pressure, Program Change or 14-bit pitchbend between a heel value and a toe value. A heel value above the toe value inverts the pedal. Calibrate measures the pedal's travel.

More that the app can set:

- **LEDs.** A switch's LED shows its own state, or what your software last sent back for that control.
- **Feedback.** Send a control's own message to the "RigKontrol 3" MIDI output and the pedal follows it. Toggles and LEDs then stay right when you switch an effect on screen.
- **Display.** `Con`, the current program number, or the value a control just sent.
- **A footswitch in a rear jack.** The jack then works as a tenth or eleventh switch.
- **Output.** Messages can go to the computer, to the MIDI OUT jack, or both.
- **Templates.** Save mappings as files and open them again. The File menu also imports templates from Native Instruments' Controller Editor and loads its factory mapping.

Send MIDI clock to the "RigKontrol 3" output and the display's decimal point blinks on the beat.

The mapping is a text file, `~/.config/rk3/midi.conf`. You can edit it by hand. An annotated example with every option is installed at `/Library/Application Support/RigKontrol3/midi.conf.example`.

## Troubleshooting

- **The pedal does not show up.** Unplug it and plug it back in. If it stays missing, install the package again.
- **No MIDI from the footswitches.** RK3 Mapper's status line says whether it sees the pedal. The helper writes its log to `/tmp/dev.cuza.rk3.midihelper.log`.
- **Clicks or dropouts.** The driver logs a line for each one: `log show --last 5m --predicate 'subsystem == "dev.cuza.rk3"' --info`. Late output frames and early input frames mean the Mac was too busy to keep up at that moment.

## Build from source

You need the Xcode command line tools.

```sh
make            # the driver, the helper and RK3 Mapper
make test       # unit tests, no pedal needed
make pkg        # build/RigKontrol3-<version>.pkg
make install    # build the package and install it
```

The build signs with the Developer ID certificates in your keychain if it finds them. Without them it signs ad hoc, which works on the Mac that built it. `make notarize` submits the package to Apple, using a notarytool keychain profile named `rigkontrol3`.

`make reload` swaps a rebuilt driver into an existing install and restarts only the process that hosts it, so `coreaudiod` keeps running.

## How it works

| Directory | Contents |
|---|---|
| `driver/` | The Core Audio plug-in. `rk3_host.m` is the engine: it talks to the pedal through the IOUSBHost framework with 1 ms isochronous requests. `rk3_device.c` presents the device to Core Audio. |
| `helper/` | The MIDI helper. Core Audio's driver host is sandboxed and cannot use CoreMIDI, so the driver forwards the pedal's control reports to this small program over loopback UDP, and the helper owns the MIDI endpoints. `rk3_midi.c` is the mapping. |
| `mapper/` | RK3 Mapper, a SwiftUI app that edits the mapping file and tells the helper to reload it. |
| `installer/` | The package scripts, the installer's screens, the launch agent and the uninstaller. |
| `tests/` | Tests for the sample codec and the mapping. |

The pedal speaks a vendor protocol, not USB audio class. The packet format and the control commands follow the Linux `snd-usb-caiaq` driver.

## Credits and licence

This started as a fork of [rk3-coreaudio](https://github.com/mihaimetal/rk3-coreaudio) by mihaimetal, which first got the pedal streaming on Apple Silicon. The protocol knowledge comes from the Linux kernel's `snd-usb-caiaq` driver by Daniel Mack and Karsten Wiese.

GPL-2.0. See `LICENSE`.
