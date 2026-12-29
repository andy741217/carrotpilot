/* c4tbt: the next maneuver of the C4's route on the EV6's own cluster. Runs in the rooted Gen5W_L head unit (x86_64), next to addioCable, whose
 * bridge draws arrow, distance, road and bar. It asks the C4 (openpilot/system/mapweb, GET /nav.txt) once a second and hands the lines on as they are.
 *
 *   c4tbt test          parked: a left turn in 100 m for 10 s, without a C4
 *   c4tbt run [C4 ip]   without an address it asks the devices on the head unit's own Wi-Fi, 10.42.0.x: the C4, or the phone whose
 *                       app relays the C4 (android-gmaps, NavRelay)
 *
 * Do not navigate with Google Maps at the same time. The end is sent once, not again and again: that would end the guidance of others.
 * Build: gcc -static -Os -Wall -Wextra -s -o c4tbt c4tbt.c
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/xattr.h>
#include <time.h>
#include <unistd.h>

#define PORT 8099
#define LOST 12 /* s without an answer: the arrow goes, the bridge itself would keep it for 10 minutes */

static volatile sig_atomic_t stop;
static void on_signal(int s) { (void)s; stop = 1; }

static long now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000L + t.tv_nsec / 1000000; }

static int send_lines(const char *text)
{
	static int fd = -1;
	const char *path = getenv("C4TBT_SOCK");
	struct sockaddr_un a = {.sun_family = AF_UNIX};
	snprintf(a.sun_path, sizeof a.sun_path, "%s", path ? path : "/run/iap2bt/aa_nav.sock");
	if (fd < 0) {
		fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
		if (fd < 0) return -1;
		(void)!fsetxattr(fd, "security.SMACK64IPIN", "*", 1, 0); /* as addioCable's own sender */
		(void)!fsetxattr(fd, "security.SMACK64IPOUT", "@", 1, 0);
	}
	return sendto(fd, text, strlen(text), MSG_NOSIGNAL, (struct sockaddr *)&a, sizeof a) < 0 ? -1 : 0;
}

static int wait_fd(int fd, short events, long until)
{
	long left = until - now_ms();
	struct pollfd p = {.fd = fd, .events = events};
	return left > 0 && poll(&p, 1, (int)left) > 0;
}

static int start(uint32_t ip)
{
	struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(PORT), .sin_addr.s_addr = ip};
	int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
	if (fd >= 0 && connect(fd, (struct sockaddr *)&a, sizeof a) != 0 && errno != EINPROGRESS) { close(fd); return -1; }
	return fd;
}

/* only what our own page would send: S, T and D lines */
static int good(const char *b)
{
	int lines = 0;
	while (*b) {
		const char *e = strchr(b, '\n');
		if (!e || e - b > 400 || b[1] != '\t' || (*b != 'S' && *b != 'T' && *b != 'D')) return 0;
		b = e + 1;
		lines++;
	}
	return lines > 0 && lines < 6;
}

/* the lines of the C4 at this address, 0 when they came */
static int ask(uint32_t ip, char *out, size_t cap)
{
	char req[160], buf[4096], host[INET_ADDRSTRLEN];
	size_t have = 0;
	long until = now_ms() + 900;
	int err = 0, fd = start(ip);
	socklen_t n = sizeof err;
	if (fd < 0) return -1;
	inet_ntop(AF_INET, &ip, host, sizeof host);
	int len = snprintf(req, sizeof req, "GET /nav.txt HTTP/1.0\r\nHost: %s:%d\r\n\r\n", host, PORT);
	if (!wait_fd(fd, POLLOUT, until) || getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &n) || err || send(fd, req, len, MSG_NOSIGNAL) != len) { close(fd); return -1; }
	while (have < sizeof buf - 1 && wait_fd(fd, POLLIN, until)) {
		ssize_t r = recv(fd, buf + have, sizeof buf - 1 - have, 0);
		if (r <= 0) break;
		have += (size_t)r;
	}
	close(fd);
	buf[have] = 0;
	char *body = strstr(buf, "\r\n\r\n");
	if (!body || strncmp(buf, "HTTP/1.", 7) || strncmp(buf + 8, " 200", 4) || !good(body + 4)) return -1;
	snprintf(out, cap, "%s", body + 4);
	return 0;
}

/* Only the devices that are on the head unit's own Wi-Fi now, from the kernel's list. Trying all addresses again and again would
 * fill the air that Android Auto needs */
static uint32_t find(char *out, size_t cap)
{
	const char *net = getenv("C4TBT_NET"), *list = getenv("C4TBT_ARP");
	char line[256], ip[64], flags[32], want[32];
	uint32_t found = 0;
	FILE *f = fopen(list ? list : "/proc/net/arp", "r");
	if (!f) return 0;
	snprintf(want, sizeof want, "%s.", net ? net : "10.42.0");
	while (!found && fgets(line, sizeof line, f)) {
		if (sscanf(line, "%63s %*s %31s", ip, flags) != 2 || strncmp(ip, want, strlen(want)) || !strtol(flags, NULL, 16)) continue;
		uint32_t a = inet_addr(ip);
		if (a != INADDR_NONE && ask(a, out, cap) == 0) found = a;
	}
	fclose(f);
	return found;
}

int main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IOLBF, 0);
	struct sigaction s = {.sa_handler = on_signal};
	sigaction(SIGTERM, &s, NULL);
	sigaction(SIGINT, &s, NULL);
	if (argc == 2 && !strcmp(argv[1], "test")) {
		int bad = 0;
		for (int i = 0; i < 10 && !stop; i++, sleep(1)) /* the second half shows whether the cluster has Chinese letters */
			bad += send_lines(i < 5 ? "S\t1\nT\t1\t4\t0\t0\tC4 TEST\nD\t100\t0\t100000\t1\n"
						: "S\t1\nT\t1\t4\t0\t0\t中正路\nD\t100\t0\t100000\t1\n") != 0;
		bad += send_lines("S\t2\n") != 0;
		printf(bad ? "FAILED: %s. Is addioCable running?\n" : "sent\n", strerror(errno));
		return bad != 0;
	}
	if (argc < 2 || argc > 3 || strcmp(argv[1], "run") || (argc == 3 && inet_addr(argv[2]) == INADDR_NONE)) {
		fprintf(stderr, "c4tbt test | c4tbt run [C4 ip]\n");
		return 2;
	}
	uint32_t fixed = argc == 3 ? inet_addr(argv[2]) : 0, c4 = fixed;
	char lines[1024];
	int guiding = 0;
	long heard = 0;
	while (!stop) {
		int ok = c4 ? ask(c4, lines, sizeof lines) == 0 : (c4 = find(lines, sizeof lines)) != 0;
		if (ok) {
			if (!heard) printf("C4 found: %s\n", inet_ntoa((struct in_addr){c4}));
			heard = now_ms();
			int active = strncmp(lines, "S\t1\n", 4) == 0;
			if (active || guiding) send_lines(lines);
			if (active != guiding) printf(active ? "route\n" : "no route\n");
			guiding = active;
		} else if (heard && now_ms() - heard > LOST * 1000L) {
			if (guiding) send_lines("S\t2\n");
			printf("C4 lost\n");
			guiding = 0;
			heard = 0;
			c4 = fixed;
		}
		sleep(ok || heard ? 1 : 5);
	}
	if (guiding) send_lines("S\t2\n");
	return 0;
}
