/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * Zenoh-pico serial link hooks for POSIX tty devices (NuttX UART/CDC-ACM, Linux).
 *
 * Selected by a locator such as serial//dev/ttyACM0#baudrate=921600.
 * Framing (COBS + CRC32) and the connect handshake are provided by zenoh-pico.
 *
 * The device is used non-blocking: reads wait at most Z_CONFIG_SOCKET_TIMEOUT so the
 * read task can stop, and a write that makes no progress for TX_STALL_MS drops the
 * frame instead of hanging the transmit path (e.g. CTS held off or the peer stopped).
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "zenoh-pico/config.h"

#if Z_FEATURE_LINK_SERIAL == 1

#include "zenoh-pico/protocol/codec/serial.h"
#include "zenoh-pico/system/common/serial.h"
#include "zenoh-pico/system/link/serial.h"
#include "zenoh-pico/system/platform.h"
#include "zenoh-pico/utils/logging.h"
#include "zenoh-pico/utils/result.h"

#if defined(__PX4_NUTTX) || defined(__PX4_POSIX)
#  ifndef MODULE_NAME
#    define MODULE_NAME "zenoh"
#  endif
#  include <px4_platform_common/log.h>
#  define ZS_INFO(...) PX4_INFO(__VA_ARGS__)
#  define ZS_WARN(...) PX4_WARN(__VA_ARGS__)
#else
#  define ZS_INFO(...) do { fprintf(stderr, "INFO  [zenoh] " __VA_ARGS__); fputc('\n', stderr); } while (0)
#  define ZS_WARN(...) do { fprintf(stderr, "WARN  [zenoh] " __VA_ARGS__); fputc('\n', stderr); } while (0)
#endif

// Same meaning as MAV_x_FLOW_CTRL
#define FLOW_OFF  0
#define FLOW_ON   1
#define FLOW_AUTO 2

// No write progress for this long counts as a stall (CTS held off or the peer stopped reading)
#define TX_STALL_MS 500

void zenoh_serial_set_flow_control(int mode);

static int s_flow_mode = FLOW_AUTO;

// Allocated on the first serial open and kept for reconnects, so builds that never use serial pay no RAM
struct serial_buffers {
	uint8_t rx[_Z_SERIAL_MAX_COBS_BUF_SIZE];
	uint8_t rx_tmp[_Z_SERIAL_MFS_SIZE];
	uint8_t tx[_Z_SERIAL_MAX_COBS_BUF_SIZE];
	uint8_t tx_tmp[_Z_SERIAL_MFS_SIZE];
};

// One serial link per process (zenoh-pico client mode); move this into the socket for multiple links.
static struct {
	struct serial_buffers *buf;
	size_t rx_start; // first unread byte in buf->rx
	size_t rx_len;   // unread bytes from rx_start
	bool flow_on;
	bool link_down;
} s;

void zenoh_serial_set_flow_control(int mode)
{
	s_flow_mode = mode;
}

static speed_t baud_to_speed(uint32_t baudrate)
{
	switch (baudrate) {
	case 9600: return B9600;

	case 19200: return B19200;

	case 38400: return B38400;

	case 57600: return B57600;

	case 115200: return B115200;

	case 230400: return B230400;
#ifdef B460800

	case 460800: return B460800;
#endif
#ifdef B921600

	case 921600: return B921600;
#endif
#ifdef B1000000

	case 1000000: return B1000000;
#endif
#ifdef B2000000

	case 2000000: return B2000000;
#endif
#ifdef B3000000

	case 3000000: return B3000000;
#endif

	default: return 0;
	}
}

static int set_flow_control(int fd, bool enable)
{
	struct termios tio;

	if (tcgetattr(fd, &tio) != 0) {
		return -1;
	}

	if (enable) {
		tio.c_cflag |= CRTSCTS;

	} else {
		tio.c_cflag &= ~CRTSCTS;
	}

	return tcsetattr(fd, TCSANOW, &tio);
}

static z_result_t open_tty(_z_sys_net_socket_t *sock, const char *dev, uint32_t baudrate)
{
	const speed_t speed = baud_to_speed(baudrate);

	if (speed == 0) {
		ZS_WARN("%s: unsupported baudrate %u", dev, (unsigned)baudrate);
		_Z_ERROR_RETURN(_Z_ERR_INVALID);
	}

	if (s.buf == NULL) {
		s.buf = (struct serial_buffers *)z_malloc(sizeof(*s.buf));

		if (s.buf == NULL) {
			ZS_WARN("%s: out of memory for serial buffers", dev);
			_Z_ERROR_RETURN(_Z_ERR_SYSTEM_OUT_OF_MEMORY);
		}
	}

	// CDC-ACM fails with ENOTCONN until the host has enumerated; the session open is retried.
	int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (fd < 0) {
		_Z_ERROR("open %s failed (%d)", dev, errno);
		_Z_ERROR_RETURN(_Z_ERR_GENERIC);
	}

	struct termios tio;

	if (tcgetattr(fd, &tio) != 0) {
		ZS_WARN("%s: tcgetattr failed (%d)", dev, errno);
		close(fd);
		_Z_ERROR_RETURN(_Z_ERR_GENERIC);
	}

	cfmakeraw(&tio);
	tio.c_cflag |= CLOCAL | CREAD;
	tio.c_cflag &= ~CRTSCTS;
	tio.c_cc[VMIN] = 1;
	tio.c_cc[VTIME] = 0;
	cfsetispeed(&tio, speed);
	cfsetospeed(&tio, speed);

	if (tcsetattr(fd, TCSANOW, &tio) != 0) {
		ZS_WARN("%s: tcsetattr failed (%d)", dev, errno);
		close(fd);
		_Z_ERROR_RETURN(_Z_ERR_GENERIC);
	}

	// Like MAVLink: ports without RTS/CTS (or CDC-ACM) reject the request, then run without it.
	s.flow_on = false;

	if (s_flow_mode != FLOW_OFF) {
		if (set_flow_control(fd, true) == 0) {
			s.flow_on = true;

		} else {
			ZS_WARN("%s: hardware flow control not supported", dev);
		}
	}

	tcflush(fd, TCIOFLUSH);
	s.rx_start = 0;
	s.rx_len = 0;
	s.link_down = false;
	sock->_fd = fd;
	return _Z_RES_OK;
}

z_result_t _z_open_serial_from_pins(_z_sys_net_socket_t *sock, uint32_t txpin, uint32_t rxpin, uint32_t baudrate)
{
	(void)sock;
	(void)txpin;
	(void)rxpin;
	(void)baudrate;
	ZS_WARN("serial pins are not supported, use a device path");
	_Z_ERROR_RETURN(_Z_ERR_GENERIC);
}

z_result_t _z_open_serial_from_dev(_z_sys_net_socket_t *sock, char *dev, uint32_t baudrate)
{
	z_result_t ret = open_tty(sock, dev, baudrate);

	if (ret != _Z_RES_OK) {
		return ret;
	}

	// Each attempt waits one read timeout, so give a slow or not yet started router a few INIT attempts.
	for (int attempt = 0; attempt < 20; attempt++) {
		ret = _z_connect_serial(*sock);

		if (ret == _Z_RES_OK) {
			ZS_INFO("serial link %s up (%u baud, flow control %s)", dev, (unsigned)baudrate, s.flow_on ? "on" : "off");
			break;
		}
	}

	if (ret != _Z_RES_OK) {
		_z_close_serial(sock);
	}

	return ret;
}

z_result_t _z_listen_serial_from_pins(_z_sys_net_socket_t *sock, uint32_t txpin, uint32_t rxpin, uint32_t baudrate)
{
	return _z_open_serial_from_pins(sock, txpin, rxpin, baudrate);
}

z_result_t _z_listen_serial_from_dev(_z_sys_net_socket_t *sock, char *dev, uint32_t baudrate)
{
	(void)sock;
	(void)dev;
	(void)baudrate;
	ZS_WARN("serial listen is not supported, use client mode");
	_Z_ERROR_RETURN(_Z_ERR_GENERIC);
}

void _z_close_serial(_z_sys_net_socket_t *sock)
{
	if (sock->_fd >= 0) {
		// Drop pending output first: with flow control on, close() would otherwise wait for CTS (NuttX).
		tcflush(sock->_fd, TCIOFLUSH);
		close(sock->_fd);
		sock->_fd = -1;
	}

	s.rx_start = 0;
	s.rx_len = 0;
}

static size_t rx_link_lost(void)
{
	if (!s.link_down) {
		s.link_down = true;
		ZS_WARN("serial link lost");
	}

	// A hung up device polls ready at once: back off instead of spinning the read task
	z_sleep_ms(Z_CONFIG_SOCKET_TIMEOUT);
	return SIZE_MAX;
}

size_t _z_read_serial_internal(const _z_sys_net_socket_t sock, uint8_t *header, uint8_t *ptr, size_t len)
{
	struct serial_buffers *b = s.buf;

	for (;;) {
		// Complete frames first: bytes read past a delimiter stay buffered for the next call
		uint8_t *start = b->rx + s.rx_start;
		uint8_t *end = (uint8_t *)memchr(start, 0x00, s.rx_len);

		if (end != NULL) {
			const size_t frame_len = (size_t)(end - start) + 1;
			const size_t ret = _z_serial_msg_deserialize(start, frame_len, ptr, len, header, b->rx_tmp, sizeof(b->rx_tmp));
			s.rx_start += frame_len;
			s.rx_len -= frame_len;

			if (s.rx_len == 0) {
				s.rx_start = 0;
			}

			if (ret != SIZE_MAX) {
				return ret;
			}

			continue; // corrupt frame (CRC or COBS), try the next one
		}

		// Only a partial frame is left: move it to the front once, before reading more
		if (s.rx_start > 0) {
			memmove(b->rx, start, s.rx_len);
			s.rx_start = 0;
		}

		if (s.rx_len == sizeof(b->rx)) {
			s.rx_len = 0; // no delimiter in a full buffer: drop and resync on the next one
		}

		struct pollfd pfd = { .fd = sock._fd, .events = POLLIN };

		const int pr = poll(&pfd, 1, Z_CONFIG_SOCKET_TIMEOUT);

		if (pr == 0) {
			return SIZE_MAX; // no data yet, a partial frame is kept
		}

		if (pr > 0 && (pfd.revents & POLLIN)) {
			const ssize_t n = read(sock._fd, b->rx + s.rx_len, sizeof(b->rx) - s.rx_len);

			if (n > 0) {
				s.rx_len += (size_t)n;

				if (s.link_down) {
					s.link_down = false;
					ZS_INFO("serial link receiving again");
				}

				continue;
			}

			if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
				continue;
			}

		} else if (pr < 0 && errno == EINTR) {
			continue;
		}

		return rx_link_lost(); // hang up, error or end of file
	}
}

size_t _z_send_serial_internal(const _z_sys_net_socket_t sock, uint8_t header, const uint8_t *ptr, size_t len)
{
	struct serial_buffers *b = s.buf;
	const size_t wire = _z_serial_msg_serialize(b->tx, sizeof(b->tx), ptr, len, header, b->tx_tmp, sizeof(b->tx_tmp));

	if (wire == SIZE_MAX) {
		return SIZE_MAX;
	}

	for (size_t sent = 0; sent < wire;) {
		const ssize_t n = write(sock._fd, b->tx + sent, wire - sent);

		if (n > 0) {
			sent += (size_t)n;
			continue;
		}

		if (n < 0 && errno == EINTR) {
			continue;
		}

		if (n < 0 && errno != EAGAIN) {
			return SIZE_MAX;
		}

		struct pollfd pfd = { .fd = sock._fd, .events = POLLOUT };

		const int pr = poll(&pfd, 1, TX_STALL_MS);

		if (pr > 0 && (pfd.revents & POLLOUT)) {
			continue;
		}

		if (pr < 0 && errno == EINTR) {
			continue;
		}

		// Like MAVLink auto mode: a stalled link with RTS/CTS on is likely CTS not wired, retry without it
		if (pr == 0 && s.flow_on && s_flow_mode == FLOW_AUTO && set_flow_control(sock._fd, false) == 0) {
			s.flow_on = false;
			ZS_WARN("no serial TX progress for %d ms, hardware flow control disabled", TX_STALL_MS);
			continue;
		}

		// Drop the frame; serial links are best effort and the peer resyncs on the next delimiter
		return SIZE_MAX;
	}

	return len;
}

#endif // Z_FEATURE_LINK_SERIAL == 1
