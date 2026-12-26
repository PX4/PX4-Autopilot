/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file termios.h
 *
 * <termios.h>: serial ports and the console.
 *
 * A speed is the number of bits per second, so every speed that the driver of a port knows can be
 * set, not only those with a name.
 *
 * tcgetsid() is not declared: Windows has no POSIX sessions.
 */

#pragma once

#include <px4_posix/descriptors.h>

typedef unsigned char cc_t;
typedef unsigned int speed_t;
typedef unsigned int tcflag_t;

#define NCCS 20

struct termios {
	tcflag_t c_iflag;
	tcflag_t c_oflag;
	tcflag_t c_cflag;
	tcflag_t c_lflag;
	cc_t c_cc[NCCS];
	speed_t c_ispeed;
	speed_t c_ospeed;
};

struct winsize {
	unsigned short ws_row;
	unsigned short ws_col;
	unsigned short ws_xpixel;
	unsigned short ws_ypixel;
};

// c_cc
#define VINTR  0
#define VQUIT  1
#define VERASE 2
#define VKILL  3
#define VEOF   4
#define VTIME  5
#define VMIN   6
#define VSTART 8
#define VSTOP  9
#define VSUSP  10
#define VEOL   11

// c_iflag
#define IGNBRK 0x0001
#define BRKINT 0x0002
#define IGNPAR 0x0004
#define PARMRK 0x0008
#define INPCK  0x0010
#define ISTRIP 0x0020
#define INLCR  0x0040
#define IGNCR  0x0080
#define ICRNL  0x0100
#define IXON   0x0400
#define IXANY  0x0800
#define IXOFF  0x1000

// c_oflag
#define OPOST  0x0001
#define OLCUC  0x0002
#define ONLCR  0x0004
#define OCRNL  0x0008
#define ONOCR  0x0010
#define ONLRET 0x0020
#define OFILL  0x0040
#define OFDEL  0x0080
#define NLDLY  0x0100
#define NL0    0x0000
#define NL1    0x0100
#define CRDLY  0x0600
#define CR0    0x0000
#define CR1    0x0200
#define CR2    0x0400
#define CR3    0x0600
#define TABDLY 0x1800
#define TAB0   0x0000
#define TAB1   0x0800
#define TAB2   0x1000
#define TAB3   0x1800
#define BSDLY  0x2000
#define BS0    0x0000
#define BS1    0x2000
#define VTDLY  0x4000
#define VT0    0x0000
#define VT1    0x4000
#define FFDLY  0x8000
#define FF0    0x0000
#define FF1    0x8000

// c_cflag
#define CSIZE   0x00000030
#define CS5     0x00000000
#define CS6     0x00000010
#define CS7     0x00000020
#define CS8     0x00000030
#define CSTOPB  0x00000040
#define CREAD   0x00000080
#define PARENB  0x00000100
#define PARODD  0x00000200
#define HUPCL   0x00000400
#define CLOCAL  0x00000800
#define CMSPAR  0x40000000 // the parity bit is always PARODD
#define CRTSCTS 0x80000000

// c_lflag
#define ISIG   0x0001
#define ICANON 0x0002
#define ECHO   0x0008
#define ECHOE  0x0010
#define ECHOK  0x0020
#define ECHONL 0x0040
#define NOFLSH 0x0080
#define TOSTOP 0x0100
#define IEXTEN 0x8000

#define B0       0
#define B50      50
#define B75      75
#define B110     110
#define B134     134
#define B150     150
#define B200     200
#define B300     300
#define B600     600
#define B1200    1200
#define B1800    1800
#define B2400    2400
#define B4800    4800
#define B9600    9600
#define B19200   19200
#define B38400   38400
#define B57600   57600
#define B115200  115200
#define B230400  230400
#define B460800  460800
#define B500000  500000
#define B576000  576000
#define B921600  921600
#define B1000000 1000000
#define B1152000 1152000
#define B1500000 1500000
#define B2000000 2000000
#define B2500000 2500000
#define B3000000 3000000
#define B3500000 3500000
#define B4000000 4000000

// tcsetattr()
#define TCSANOW   0
#define TCSADRAIN 1
#define TCSAFLUSH 2

// tcflush()
#define TCIFLUSH  0
#define TCOFLUSH  1
#define TCIOFLUSH 2

// tcflow()
#define TCOOFF 0
#define TCOON  1
#define TCIOFF 2
#define TCION  3

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE speed_t cfgetispeed(const struct termios *attributes) { return attributes->c_ispeed; }
PX4_POSIX_INLINE speed_t cfgetospeed(const struct termios *attributes) { return attributes->c_ospeed; }

PX4_POSIX_INLINE int cfsetispeed(struct termios *attributes, speed_t speed)
{
	attributes->c_ispeed = speed; // tcsetattr() takes 0 as the speed of the output
	return 0;
}

PX4_POSIX_INLINE int cfsetospeed(struct termios *attributes, speed_t speed)
{
	attributes->c_ospeed = speed;
	return 0;
}

PX4_POSIX_INLINE int cfsetspeed(struct termios *attributes, speed_t speed)
{
	attributes->c_ispeed = speed;
	attributes->c_ospeed = speed;
	return 0;
}

PX4_POSIX_INLINE void cfmakeraw(struct termios *attributes)
{
	attributes->c_iflag &= ~(tcflag_t)(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
	attributes->c_oflag &= ~(tcflag_t)OPOST;
	attributes->c_lflag &= ~(tcflag_t)(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	attributes->c_cflag &= ~(tcflag_t)(CSIZE | PARENB);
	attributes->c_cflag |= CS8;
	attributes->c_cc[VMIN] = 1;
	attributes->c_cc[VTIME] = 0;
}

PX4_POSIX_INLINE int tcgetattr(int fd, struct termios *attributes) { return px4_posix_tcgetattr(fd, attributes); }

PX4_POSIX_INLINE int tcsetattr(int fd, int action, const struct termios *attributes)
{
	return px4_posix_tcsetattr(fd, action, attributes);
}

PX4_POSIX_INLINE int tcdrain(int fd) { return px4_posix_tcdrain(fd); }
PX4_POSIX_INLINE int tcflow(int fd, int action) { return px4_posix_tcflow(fd, action); }
PX4_POSIX_INLINE int tcflush(int fd, int queue) { return px4_posix_tcflush(fd, queue); }
PX4_POSIX_INLINE int tcsendbreak(int fd, int duration) { return px4_posix_tcsendbreak(fd, duration); }
PX4_POSIX_INLINE int tcgetwinsize(int fd, struct winsize *size) { return px4_posix_tcgetwinsize(fd, size); }
PX4_POSIX_INLINE int tcsetwinsize(int fd, const struct winsize *size) { return px4_posix_tcsetwinsize(fd, size); }

PX4_POSIX_INLINE_END
