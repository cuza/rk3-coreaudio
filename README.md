# Rig Kontrol 3 for macOS

Makes the Native Instruments Rig Kontrol 3 work on Apple Silicon Macs: audio interface, MIDI foot controller, and an app to map the controls.

Independent software. Native Instruments did not make it and does not support it.

## Install

Needs an Apple Silicon Mac with macOS 14 or later.

Download `RigKontrol3-<version>.pkg` from the [releases page](https://github.com/cuza/rk3-coreaudio/releases) and open it. A first install pauses all audio for a few seconds.

Plug in the pedal and pick "RigKontrol 3" as the audio device and as the MIDI input.

To uninstall:

```sh
sudo "/Library/Application Support/RigKontrol3/uninstall.sh"
```

## What works

- Audio: 2 in, 2 out, 24 bit, at 44.1, 48, 96 and 192 kHz. The driver adds 8 ms to the IO buffer.
- MIDI from the nine footswitches, the treadle and the two rear pedal jacks.
- Switch LEDs and the display, which can follow MIDI sent back to the pedal.
- The MIDI IN and OUT jacks appear as ports. Nobody has tested them with a device attached.

## Mapping

Open RK3 Mapper, click a control, choose what it sends, and press Save & Apply.

A switch sends a Control Change, note, Program Change, pitchbend, pressure or transport message, in gate, toggle, trigger, increment, hold or tap mode. A pedal sends a Control Change, pressure, Program Change or pitchbend.

The mapping is a text file, `~/Library/Application Support/RigKontrol3/midi.conf`. Every option is described in `/Library/Application Support/RigKontrol3/midi.conf.example`.

## Troubleshooting

- The helper logs to `/tmp/dev.cuza.rk3.midihelper.log`.
- The driver logs each dropout: `log show --last 5m --predicate 'subsystem == "dev.cuza.rk3"' --info`

## Build

Needs the Xcode command line tools.

```sh
make            # driver, helper and RK3 Mapper, signed ad hoc
make test       # unit tests, no pedal needed
make reload     # swap a rebuilt driver into an existing install
```

| Directory | Contents |
|---|---|
| `driver/` | Core Audio plug-in. `rk3_host.m` talks to the pedal over USB, `rk3_device.c` presents it to Core Audio. |
| `helper/` | Owns the MIDI ports. The driver is sandboxed and cannot use CoreMIDI, so it forwards control reports here over loopback UDP. |
| `mapper/` | RK3 Mapper, a SwiftUI app that edits the mapping file. |
| `tests/` | Tests for the sample codec and the mapping. |

## Credits

A fork of [rk3-coreaudio](https://github.com/mihaimetal/rk3-coreaudio) by mihaimetal. The protocol follows the Linux `snd-usb-caiaq` driver by Daniel Mack and Karsten Wiese.

"Rig Kontrol" and "Native Instruments" are trademarks of Native Instruments GmbH.

GPL-2.0. See `LICENSE`.
