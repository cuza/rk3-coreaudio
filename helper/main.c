/*
 * The MIDI helper for the Rig Kontrol 3 driver.
 *
 * The driver's host process runs in coreaudiod's sandbox, which refuses
 * CoreMIDI. The driver owns the USB device, so it forwards each control report
 * over loopback UDP to this process, an ordinary per-user agent. The helper
 * owns the CoreMIDI endpoints, runs the mapping in rk3_midi.c, and sends the
 * display and LED frame back to the driver.
 *
 * The helper never touches USB. It keeps its endpoints up for as long as it
 * runs, so applications always see the "RigKontrol 3" MIDI ports.
 *
 * The launch agent dev.cuza.rk3.midihelper starts it at login. Run it by hand
 * with -v to print every decoded report.
 */

#include "rk3_midi.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <stdint.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define RK3_CAL_MS 6000          /* how long a calibration records the pedal */

static volatile sig_atomic_t g_stop = 0;
static volatile sig_atomic_t g_reload = 0;
static void on_stop(int sig)   { (void)sig; g_stop = 1; }
static void on_reload(int sig) { (void)sig; g_reload = 1; }

static uint64_t now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

/* A UDP socket bound to 127.0.0.1:port, or -1. */
static int bind_udp_loopback(int port)
{
	int fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0)
		return -1;
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

	struct sockaddr_in a;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(port);
	a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (bind(fd, (struct sockaddr *)&a, sizeof(a)) != 0) {
		close(fd);
		return -1;
	}
	return fd;
}

int main(int argc, char **argv)
{
	int verbose = 0;
	for (int i = 1; i < argc; i++)
		if (strcmp(argv[i], "-v") == 0)
			verbose = 1;

	struct rk3_midi *m = rk3_midi_open("RigKontrol 3");
	if (!m)
		return 1;

	rk3_midi_load_config(m, NULL);

	/* The destination and the jacks are extras. The controls work without them. */
	if (rk3_midi_enable_clock_sync(m, "RigKontrol 3") != 0)
		fprintf(stderr, "warning: the MIDI destination is unavailable; "
				"no beat flash and no feedback from the host\n");

	if (rk3_midi_enable_jacks(m, "RigKontrol 3 MIDI In", "RigKontrol 3 MIDI Out") != 0)
		fprintf(stderr, "warning: the MIDI IN and OUT jacks are unavailable\n");

	int fd = bind_udp_loopback(RK3_MIDI_UDP_PORT);
	if (fd < 0) {
		perror("bind (midi port)");
		rk3_midi_close(m);
		return 1;
	}
	/* recv() returns every 15 ms even with nothing to read. The device reports
	 * only changes, and the long-press timers and the end of a calibration
	 * need the loop to keep turning. */
	struct timeval tv = { 0, 15000 };
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

	/* RK3 Mapper asks for a calibration on this port. */
	int cfd = bind_udp_loopback(RK3_CTL_UDP_PORT);
	if (cfd < 0)
		fprintf(stderr, "warning: control port %d unavailable; "
				"calibration disabled\n", RK3_CTL_UDP_PORT);

	/* sigaction with no SA_RESTART, so a signal makes a blocked recv() return
	 * EINTR and the loop sees g_stop or g_reload at once. signal() would
	 * restart the call. */
	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_flags = 0;
	sigemptyset(&sa.sa_mask);
	sa.sa_handler = on_stop;
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
	sa.sa_handler = on_reload;
	sigaction(SIGHUP, &sa, NULL);    /* reload the config */

	printf("Rig Kontrol 3 MIDI helper: listening on udp 127.0.0.1:%d. "
	       "SIGHUP reloads the config.\n",
	       RK3_MIDI_UDP_PORT);
	fflush(stdout);

	int cal_axis = -1;
	uint64_t cal_deadline = 0;

	while (!g_stop) {
		if (g_reload) {
			g_reload = 0;
			fprintf(stderr, "rk3_midi: reloading config (SIGHUP)\n");
			rk3_midi_load_config(m, NULL);
		}

		uint8_t buf[512];
		ssize_t n = recv(fd, buf, sizeof(buf), 0);
		if (n >= 1) {
			rk3_midi_dispatch(m, buf, (int)n, verbose);
		} else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
			   errno != EINTR) {
			perror("recv");
			break;
		}

		/* A calibration request is "CAL <axis>": 0 is exp1, 1 exp2, 2 the treadle. */
		if (cfd >= 0) {
			char cbuf[64];
			ssize_t cn = recv(cfd, cbuf, sizeof(cbuf) - 1, MSG_DONTWAIT);
			int ax;
			if (cn > 0) {
				cbuf[cn] = '\0';
				if (sscanf(cbuf, "CAL %d", &ax) == 1 &&
				    ax >= 0 && ax < 3) {
					rk3_midi_calib_begin(m, ax);
					cal_axis = ax;
					cal_deadline = now_ms() + RK3_CAL_MS;
					fprintf(stderr, "rk3_midi: calibrating axis %d. "
						"Sweep the pedal through its travel for %d s.\n",
						ax, RK3_CAL_MS / 1000);
				}
			}
		}

		rk3_midi_tick(m, verbose);

		if (cal_axis >= 0 && now_ms() >= cal_deadline) {
			rk3_midi_calib_finish(m, cal_axis, NULL, NULL);
			cal_axis = -1;
		}
	}

	printf("\nshutting down\n");
	close(fd);
	if (cfd >= 0)
		close(cfd);
	rk3_midi_close(m);
	return 0;
}
