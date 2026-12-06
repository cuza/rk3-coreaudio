/* Loopback UDP ports between the driver and the MIDI helper. The driver's host
 * process is sandboxed and cannot use CoreMIDI, so the helper, a normal user
 * process, owns the MIDI endpoints and the two talk over 127.0.0.1. */
#ifndef RK3_PORTS_H
#define RK3_PORTS_H

#define RK3_MIDI_UDP_PORT     17890   /* driver -> helper: raw control reports from the device */
#define RK3_LED_UDP_PORT      17891   /* helper -> driver: display and LED frame */
#define RK3_CTL_UDP_PORT      17892   /* mapper -> helper: "CAL <axis>" starts a pedal calibration */
#define RK3_MIDI_OUT_UDP_PORT 17893   /* helper -> driver: bytes for the MIDI OUT jack, up to 61 per datagram */
#define RK3_UI_UDP_PORT       17894   /* helper -> mapper: each switch report, so the picture shows what is held down */

#endif
