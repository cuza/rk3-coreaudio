/*
 * rk3_midi.h: the mapping from the Rig Kontrol 3's controls to MIDI.
 *
 * The device sends no MIDI over USB. Its nine foot switches and three pedal
 * inputs arrive as vendor reports on the control endpoint, which the driver
 * forwards to the helper. This module decodes those reports, applies the
 * mapping in the config file, and publishes the result through CoreMIDI. It
 * also builds the display and LED frame the driver writes to the device.
 *
 * Default mapping, used when no config file exists:
 *   switches 1..9      CC 20..28, 127 on press and 0 on release, channel 1
 *   treadle            CC 11
 *   rear jacks 1, 2    CC 12, CC 13
 */

#ifndef RK3_MIDI_H
#define RK3_MIDI_H

#include <stdint.h>

#include "../driver/rk3_ports.h"

struct rk3_midi;

/*
 * Create a CoreMIDI client and a virtual source called `name`. Returns NULL on
 * failure and prints the reason to stderr.
 */
struct rk3_midi *rk3_midi_open(const char *name);

/*
 * Replace the mapping with the defaults plus what the config file sets.
 *
 * A NULL `path` means $RK3_MIDI_CONFIG, or without it
 * ~/Library/Application Support/RigKontrol3/midi.conf.
 * A missing file keeps the defaults. A bad line is reported on stderr and
 * skipped, so that control keeps its default and the rest of the file applies.
 *
 * Returns 0 if the file was absent or loaded cleanly, 1 if a line or value was
 * rejected, and -1 if `m` is NULL. Calling it again reloads the file.
 *
 * Tokens are separated by whitespace or '=', and '#' starts a comment. The
 * annotated reference is midi.conf.example.
 *   channel = 1                                  # 1..16, the default for every control
 *   output = usb | jack | both                   # CoreMIDI source, MIDI OUT jack
 *
 *   button N = [mode] <type> [options]           # N = printed label 1..9
 *     mode     momentary (gate) | toggle | trigger | inc | hold | tap
 *     type     cc N | note N | polyat N | chanat | program | pitchbend |
 *              songpos | start | stop | continue | mcu N | off
 *     options  ch C, value V, rest V, min V, max V, step S, wrap, up,
 *              led in|out, long N, time MS
 *
 *   display = con | program | value              # what the four digits show
 *   jack exp1|exp2 = <as a button>               # a footswitch in a rear jack
 *
 *   pedal treadle|exp1|exp2 = <type> [options]
 *     type     cc N | polyat N | chanat | program | pitchbend | off
 *     options  ch C, min V, max V, dead PCT, calibMin N, calibMax N,
 *              switch N, son V, soff V
 */
int rk3_midi_load_config(struct rk3_midi *m, const char *path);

/*
 * Fire the long-press action of a hold or tap button once it has been held past
 * its threshold, resend the LED frame when it is due, and save changed state.
 * The device reports only changes, so a held switch produces no report to drive
 * the timer. The caller has to call this about every 15 ms.
 */
void rk3_midi_tick(struct rk3_midi *m, int verbose);

/*
 * Pedal calibration. rk3_midi_calib_begin starts recording the lowest and
 * highest raw reading of an axis (0 = exp1, 1 = exp2, 2 = treadle) while
 * reports keep arriving through rk3_midi_dispatch. rk3_midi_calib_finish stops,
 * applies the range to the mapping and writes it into that pedal's line of the
 * config file. It returns 0 and fills `out_lo` and `out_hi` if they are not
 * NULL, or -1 if the pedal did not move.
 */
void rk3_midi_calib_begin(struct rk3_midi *m, int axis);
int  rk3_midi_calib_finish(struct rk3_midi *m, int axis, int *out_lo, int *out_hi);

/*
 * Publish a virtual destination called `dest_name` and connect to the driver's
 * LED port. The host sends MIDI beat clock and feedback to the destination,
 * which rk3_midi_feedback handles. Display and LED frames go to the driver,
 * which owns USB and writes them to the device. Returns 0 on success, -1 if
 * CoreMIDI refuses the destination.
 */
int rk3_midi_enable_clock_sync(struct rk3_midi *m, const char *dest_name);

/*
 * Publish the device's DIN jacks: a virtual source `in_name` that carries what
 * arrives at MIDI IN, and a virtual destination `out_name` whose messages leave
 * through MIDI OUT. Both travel through the driver, which owns USB. Input
 * arrives as EP1_CMD_MIDI_READ reports fed to rk3_midi_dispatch. Output leaves
 * as datagrams to RK3_MIDI_OUT_UDP_PORT. Returns 0 on success, -1 otherwise.
 */
int rk3_midi_enable_jacks(struct rk3_midi *m, const char *in_name, const char *out_name);

/*
 * Turns the byte stream of a MIDI wire into whole messages, since a report from
 * the device can end in the middle of one. Feed one byte. It returns the length
 * of the message now in `out` (1..3), or 0 if the byte completed nothing. It
 * handles running status and real-time bytes inside other messages. SysEx
 * passes through one byte at a time. Zero the struct to start.
 */
struct rk3_midi_parser { uint8_t status, data[2]; int n, need; };
int rk3_midi_parse(struct rk3_midi_parser *p, uint8_t b, uint8_t out[3]);

/*
 * MIDI the host sent to the "RigKontrol 3" destination. Beat clock flashes the
 * display's dot. A channel message sets the state of the controls that send the
 * same message: toggle latches and `led in` LEDs.
 */
void rk3_midi_feedback(struct rk3_midi *m, const uint8_t *bytes, int n);

/*
 * The current display and LED frame, as sent to the driver's LED port: four
 * display digits, then the switch LEDs. Byte 4 bit n is the switch at firmware
 * bit n, and byte 5 bit 0 is the ninth.
 */
#define RK3_FRAME_LEN 6
void rk3_midi_led_frame(struct rk3_midi *m, uint8_t out[RK3_FRAME_LEN]);

/* For tests. When set, every message the mapping sends goes here and nowhere
 * else. rk3_midi_open(NULL) gives a mapping with no CoreMIDI behind it. */
extern void (*rk3_midi_test_sink)(const uint8_t *msg, int n);

/* Dispose of the CoreMIDI endpoints and the client. `m` may be NULL. */
void rk3_midi_close(struct rk3_midi *m);

/*
 * Feed one report from the device, including its leading command byte:
 * READ_IO carries the switches, READ_ANALOG the pedals, MIDI_READ bytes from
 * the MIDI IN jack. Other commands are ignored. A nonzero `verbose` prints
 * what was decoded to stdout.
 */
void rk3_midi_dispatch(struct rk3_midi *m, const uint8_t *buf, int len,
		       int verbose);

#endif
