# Rig Kontrol 3 for macOS
<img width="1462" height="885" alt="image" src="https://github.com/user-attachments/assets/a5e67a4f-98e2-4041-b8fe-6e60c878f185" />

Makes the Native Instruments Rig Kontrol 3 work on Apple Silicon Macs: audio interface, MIDI foot controller, and an app to map the controls just like Native Instruments Controller Editor used to do.

## Install

Needs an Apple Silicon Mac with macOS 14 or later.

Download `RigKontrol3-<version>.pkg` from the [releases page](https://github.com/cuza/rk3-coreaudio/releases) and open it. A first install pauses all audio for a few seconds.

Plug in the pedal and pick "RigKontrol 3" as the audio device and as the MIDI input.

To uninstall:

```sh
sudo "/Library/Application Support/RigKontrol3/uninstall.sh"
```

## What works

- Audio: 2 in, 2 out, 24 bit, at 44.1, 48, 96 and 192 kHz. The driver adds about 8 ms to the IO buffer.
- MIDI from the nine footswitches, the treadle and the two rear pedal jacks.
- Switch LEDs and the display, which can follow MIDI sent back to the pedal.
- The MIDI IN and OUT jacks appear as ports.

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

## Credits

A fork of [rk3-coreaudio](https://github.com/mihaimetal/rk3-coreaudio) by [@mihaimetal](https://github.com/mihaimetal). The protocol follows the Linux `snd-usb-caiaq` driver by Daniel Mack and Karsten Wiese.

"Rig Kontrol" and "Native Instruments" are trademarks of Native Instruments GmbH.

GPL-2.0. See `LICENSE`.
