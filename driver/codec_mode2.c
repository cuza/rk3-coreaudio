/*
 * The two byte loops of codec_mode2.h. The Rig Kontrol 3 has one stereo stream,
 * so the check byte of the Linux driver's MAKE_CHECKBYTE,
 *     (stream << 1) | (~(i / (n_streams * 4)) & 1),
 * reduces to (~(i >> 2)) & 1 for byte index i within a packet.
 */

#include "codec_mode2.h"

static inline uint8_t checkbyte0(int i)
{
	return (uint8_t)((~(i >> 2)) & 1);
}

void caiaq_capture_mode2(struct caiaq_codec *c,
			 const uint8_t *usb, int usb_len,
			 uint8_t *pcm, int *pcm_pos, int pcm_size)
{
	int i = 0;

	while (i < usb_len) {
		/* The check byte leads each group of four. */
		if ((i & 3) == 0) {
			if (!c->first_packet) {
				if ((usb[i] & 0x3f) != checkbyte0(i))
					c->input_panic = 1;
				if (usb[i] & 0x80)
					c->output_panic = 1;
			}
			i++;
			if (i >= usb_len)
				break;
		}
		if (c->first_packet)
			c->first_packet--;

		if (pcm) {
			pcm[*pcm_pos] = c->input_panic ? 0 : usb[i];
			*pcm_pos += 1;
			if (*pcm_pos == pcm_size)
				*pcm_pos = 0;
		}
		i++;
	}
}

void caiaq_playback_mode2(struct caiaq_codec *c,
			  uint8_t *usb, int usb_len,
			  const uint8_t *pcm, int *pcm_pos, int pcm_size)
{
	int i = 0;
	int chk = c->pb_chk & 3;

	while (i < usb_len) {
		if ((i & 3) == chk) {
			usb[i] = checkbyte0(i);
			i++;
			continue;
		}
		if (pcm) {
			usb[i] = pcm[*pcm_pos];
			*pcm_pos += 1;
			if (*pcm_pos == pcm_size)
				*pcm_pos = 0;
		} else {
			usb[i] = 0;
		}
		i++;
	}
}
