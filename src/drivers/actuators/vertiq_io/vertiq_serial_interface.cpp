/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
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
#include "vertiq_serial_interface.hpp"

VertiqSerialInterface::VertiqSerialInterface()
{}

void VertiqSerialInterface::DeinitSerial()
{
	if (_uart_fd >= 0) {
		close(_uart_fd);
		_uart_fd = -1;
	}
}

int VertiqSerialInterface::InitSerial(const char *uart_device, unsigned baud)
{
	//Make sure we're starting clean
	DeinitSerial();

	//Populate our version of the uart device name
	strncpy(_port_in_use, uart_device, sizeof(_port_in_use) - 1);
	_port_in_use[sizeof(_port_in_use) - 1] = '\0';

	//Open up the port with read/write permissions and O_NOCTTY which is, "/* Required by POSIX */"
	_uart_fd = ::open(_port_in_use, O_RDWR | O_NOCTTY);

	if (_uart_fd < 0) {
		const int open_errno = errno;
		PX4_ERR("failed to open serial port: %s err: %d", _port_in_use, open_errno);
		return -open_errno;
	}

	PX4_INFO("Opened serial port successfully");

	//Now that we've opened the port, fully configure it for baud/bit num
	int ret = ConfigureSerialPeripheral(baud);

	if (ret != 0) {
		DeinitSerial();
	}

	return ret;
}

int VertiqSerialInterface::ConfigureSerialPeripheral(unsigned baud)
{
	int speed;

	switch (baud) {
	case 9600:
		speed = B9600;
		break;

	case 19200:
		speed = B19200;
		break;

	case 38400:
		speed = B38400;
		break;

	case 57600:
		speed = B57600;
		break;

	case 115200:
		speed = B115200;
		break;

	case 230400:
		speed = B230400;
		break;

	case 460800:
		speed = B460800;
		break;

	case 500000:
		speed = B500000;
		break;

	case 921600:
		speed = B921600;
		break;

	case 1000000:
		speed = B1000000;
		break;

	default:
		return -EINVAL;
	}

	struct termios uart_config;

	int termios_state;

	/* fill the struct for the new configuration */
	tcgetattr(_uart_fd, &uart_config);

	//
	// Input flags - Turn off input processing
	//
	// convert break to null byte, no CR to NL translation,
	// no NL to CR translation, don't mark parity errors or breaks
	// no input parity check, don't strip high bit off,
	// no XON/XOFF software flow control
	//
	uart_config.c_iflag &= ~(IGNBRK | BRKINT | ICRNL |
				 INLCR | PARMRK | INPCK | ISTRIP | IXON);
	//
	// Output flags - Turn off output processing
	//
	// no CR to NL translation, no NL to CR-NL translation,
	// no NL to CR translation, no column 0 CR suppression,
	// no Ctrl-D suppression, no fill characters, no case mapping,
	// no local output processing
	//
	// config.c_oflag &= ~(OCRNL | ONLCR | ONLRET |
	//                     ONOCR | ONOEOT| OFILL | OLCUC | OPOST);
	uart_config.c_oflag = 0;

	//
	// No line processing
	//
	// echo off, echo newline off, canonical mode off,
	// extended input processing off, signal chars off
	//
	uart_config.c_lflag &= ~(ECHO | ECHONL | ICANON | IEXTEN | ISIG);

	/* no parity, one stop bit, disable flow control */
	uart_config.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);

	/* set baud rate */
	if ((termios_state = cfsetispeed(&uart_config, speed)) < 0) {
		return -errno;
	}

	if ((termios_state = cfsetospeed(&uart_config, speed)) < 0) {
		return -errno;
	}

	if ((termios_state = tcsetattr(_uart_fd, TCSANOW, &uart_config)) < 0) {
		return -errno;
	}

	close(_uart_fd);
	_uart_fd = -1;

	return 0;
}

bool VertiqSerialInterface::CheckForRx()
{
	if (_uart_fd < 0) {
		_bytes_available = 0;
		return false;
	}

	// read from the uart. This must be non-blocking, so check first if there is data available
	int bytes_available = 0;
	int ret = ioctl(_uart_fd, FIONREAD, (unsigned long)&bytes_available);

	if (ret != 0) {
		const int ioctl_errno = errno;
		PX4_ERR("Reading error");
		_bytes_available = 0;

		if (ioctl_errno != EINTR && ioctl_errno != EAGAIN) {
			DeinitSerial();
		}

		return false;
	}

	if (bytes_available <= 0) {
		_bytes_available = 0;
		return false;
	}

	_bytes_available = (static_cast<size_t>(bytes_available) > sizeof(_rx_buf))
			   ? sizeof(_rx_buf)
			   : static_cast<size_t>(bytes_available);

	return true;
}

uint8_t *VertiqSerialInterface::ReadAndSetRxBytes()
{
	if (_uart_fd < 0 || _bytes_available == 0) {
		return nullptr;
	}

	size_t total = 0;

	while (total < _bytes_available) {
		ssize_t n = read(_uart_fd, _rx_buf + total, _bytes_available - total);

		if (n < 0) {
			if (errno == EAGAIN) {
				break; // no more data
			}

			if (errno == EINTR) {
				continue; // interrupted. repeat again
			}

			PX4_ERR("Read failed: %s", strerror(errno));
			return nullptr;
		}

		if (n == 0) {
			break; // EOF or no data
		}

		total += static_cast<size_t>(n);
	}

	if (total > 0) {
		_iquart_interface.SetRxBytes(_rx_buf, static_cast<uint16_t>(total));
		return _rx_buf;
	}

	return nullptr;
}

void VertiqSerialInterface::ProcessSerialRx(ClientAbstract **client_array, uint8_t number_of_clients)
{
	//Make sure we can actually talk
	ReOpenSerial();

	if (_uart_fd < 0) {
		return;
	}

	//We have bytes
	while (CheckForRx()) {
		uint8_t *data_ptr = ReadAndSetRxBytes();

		if (data_ptr == nullptr) {
			break;
		}

		//While we've got packets to look at, give the packet to each of the clients so that each
		//can decide what to do with it
		uint8_t packet_len = 0;

		while (_iquart_interface.PeekPacket(&data_ptr, &packet_len) == 1) {

			for (uint8_t i = 0; i < number_of_clients; i++) {
				client_array[i]->ReadMsg(data_ptr, packet_len);
			}

			_iquart_interface.DropPacket();
		}

	}
}

void VertiqSerialInterface::ProcessSerialTx()
{
	//Make sure we can actually talk
	ReOpenSerial();

	if (_uart_fd < 0) {
		return;
	}

	//while there's stuff to write, write it
	//Clients are responsible for adding TX messages to the buffer through get/set/save commands
	uint8_t tx_bytes = 0;

	while (_iquart_interface.GetTxBytes(_tx_buf, tx_bytes)) {

		size_t total = 0;

		while (total < tx_bytes) {

			ssize_t n = write(_uart_fd, _tx_buf + total, tx_bytes - total);

			if (n < 0) {

				if (errno == EAGAIN) {
					// UART buffer full — try again later
					break;
				}

				if (errno == EINTR) {
					continue; // interrupted. try again
				}

				PX4_ERR("Write failed: %s", strerror(errno));
				return;
			}

			if (n == 0) {
				break;
			}

			total += static_cast<size_t>(n);
		}
	}
}

GenericInterface *VertiqSerialInterface::GetIquartInterface()
{
	return &_iquart_interface;
}

void VertiqSerialInterface::ReOpenSerial()
{
	if (_uart_fd < 0) {
		_uart_fd = open(_port_in_use, O_RDWR | O_NOCTTY);
	}
}
