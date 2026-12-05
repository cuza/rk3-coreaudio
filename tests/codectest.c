/*
 * Unit test for the packet codec. No hardware needed. It checks that capture
 * recovers the data bytes in order and accepts valid check bytes, that a wrong
 * check byte raises input_panic, and that playback places the data bytes in
 * order with the check bytes where the device expects them.
 */

#include "../driver/codec_mode2.h"
#include <stdio.h>
#include <string.h>

#define BPP 88   /* bytes per packet at 48 kHz */

static int failures;
#define CHECK(cond, msg) do { \
	if (!(cond)) { printf("  FAIL: %s\n", msg); failures++; } \
} while (0)

static uint8_t checkbyte0(int i) { return (uint8_t)((~(i >> 2)) & 1); }

/* Build a capture packet whose data bytes count up from 0x10. Returns the
 * number of data bytes. */
static int build_capture_packet(uint8_t *usb, int len)
{
	int data_count = 0;
	for (int i = 0; i < len; i++) {
		if ((i & 3) == 0)
			usb[i] = checkbyte0(i);
		else
			usb[i] = (uint8_t)(0x10 + data_count++);
	}
	return data_count;
}

static void test_capture_roundtrip(void)
{
	printf("test_capture_roundtrip\n");
	uint8_t usb[BPP];
	int ndata = build_capture_packet(usb, BPP);

	uint8_t pcm[4096];
	int pos = 0;
	struct caiaq_codec c;
	caiaq_codec_reset(&c);
	c.first_packet = 0; /* validate from the first byte */

	caiaq_capture_mode2(&c, usb, BPP, pcm, &pos, sizeof(pcm));

	CHECK(c.input_panic == 0, "no input panic on valid packet");
	CHECK(c.output_panic == 0, "no output panic on valid packet");
	CHECK(pos == ndata, "all data bytes deinterleaved");

	int ok = 1;
	for (int k = 0; k < ndata; k++)
		if (pcm[k] != (uint8_t)(0x10 + k)) { ok = 0; break; }
	CHECK(ok, "data bytes recovered in order");
	printf("  (%d data bytes from %d-byte packet)\n", pos, BPP);
}

static void test_capture_panic(void)
{
	printf("test_capture_panic\n");
	uint8_t usb[BPP];
	build_capture_packet(usb, BPP);
	usb[8] ^= 0x01; /* the check byte of the third group */

	uint8_t pcm[4096];
	int pos = 0;
	struct caiaq_codec c;
	caiaq_codec_reset(&c);
	c.first_packet = 0;

	caiaq_capture_mode2(&c, usb, BPP, pcm, &pos, sizeof(pcm));
	CHECK(c.input_panic == 1, "corrupted check byte raises input_panic");
}

static void test_playback_layout(void)
{
	printf("test_playback_layout\n");
	uint8_t pcm[4096];
	for (int k = 0; k < (int)sizeof(pcm); k++)
		pcm[k] = (uint8_t)(0x80 + (k & 0x3f));

	uint8_t usb[BPP];
	memset(usb, 0xAA, sizeof(usb));
	int pos = 0;
	struct caiaq_codec c;
	caiaq_codec_reset(&c);

	caiaq_playback_mode2(&c, usb, BPP, pcm, &pos, sizeof(pcm));

	/* Walk the packet the way the encoder does: data bytes, with a check
	 * byte at every index whose low two bits are 2. */
	int i = 0, data_idx = 0, ok_data = 1, ok_check = 1, ndata = 0;
	while (i < BPP) {
		if (usb[i] != (uint8_t)(0x80 + (data_idx & 0x3f))) ok_data = 0;
		data_idx++; ndata++; i++;
		if (i < BPP && (i & 3) == 2) {
			if (usb[i] != checkbyte0(i)) ok_check = 0;
			i++;
		}
	}
	CHECK(ok_data, "playback audio bytes placed in order");
	CHECK(ok_check, "playback check bytes correct");
	CHECK(pos == ndata, "pcm read position advanced by data byte count");
	printf("  (%d audio bytes into %d-byte packet)\n", pos, BPP);
}

int main(void)
{
	printf("=== mode-2 codec unit tests ===\n");
	test_capture_roundtrip();
	test_capture_panic();
	test_playback_layout();

	if (failures == 0)
		printf("\nALL TESTS PASSED\n");
	else
		printf("\n%d FAILURE(S)\n", failures);
	return failures ? 1 : 0;
}
