/*
 * Audio packet format of the Rig Kontrol 3, which reports data alignment 2.
 * The two loops follow read_in_urb_mode2 and fill_out_urb_mode_0 of the Linux
 * snd-usb-caiaq driver.
 *
 * Samples on the wire are 24 bit big endian, three bytes each. Every group of
 * four bytes carries one sample and one check byte, which the receiver uses to
 * tell whether the stream is still aligned:
 *
 *   capture packet:   [check][d0][d1][d2]
 *   playback packet:  [d0][d1][check][d2]
 *
 * The PCM side is a ring of stereo frames, L0 L1 L2 R0 R1 R2. Both functions
 * advance *pcm_pos and wrap it at pcm_size.
 */

#ifndef CODEC_MODE2_H
#define CODEC_MODE2_H

#include <stdint.h>

struct caiaq_codec {
	int first_packet;   /* data bytes still to pass before check bytes are validated */
	int input_panic;    /* a capture check byte had the wrong value */
	int output_panic;   /* bit 7 of a capture check byte: the device found playback check bytes out of place */
	int pb_chk;         /* position of the check byte in a playback group, 0..3 */
};

static inline void caiaq_codec_reset(struct caiaq_codec *c)
{
	c->first_packet = 4;
	c->input_panic = 0;
	c->output_panic = 0;
	c->pb_chk = 2;
}

/*
 * Copy the samples of one captured packet into the PCM ring. With pcm NULL it
 * only checks the check bytes. Once input_panic is set the samples are written
 * as silence, as the Linux driver does.
 */
void caiaq_capture_mode2(struct caiaq_codec *c,
			 const uint8_t *usb, int usb_len,
			 uint8_t *pcm, int *pcm_pos, int pcm_size);

/*
 * Build one playback packet of usb_len bytes from the PCM ring. With pcm NULL
 * the samples are silence and the check bytes are still written.
 */
void caiaq_playback_mode2(struct caiaq_codec *c,
			  uint8_t *usb, int usb_len,
			  const uint8_t *pcm, int *pcm_pos, int pcm_size);

#endif /* CODEC_MODE2_H */
