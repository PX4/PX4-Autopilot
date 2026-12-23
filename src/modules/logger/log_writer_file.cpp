/****************************************************************************
 *
 *   Copyright (c) 2016 PX4 Development Team. All rights reserved.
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

#include "log_writer_file.h"
#include "messages.h"

#include <fcntl.h>
#include <string.h>
#include <errno.h>

#include <containers/LockGuard.hpp>
#include <mathlib/mathlib.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/log.h>

#if defined(PX4_CRYPTO)
# include <px4_platform_common/crypto.h>
#endif // PX4_CRYPTO

#if defined(__PX4_NUTTX)
# include <malloc.h>
# include <systemlib/hardfault_log.h>
#endif // __PX4_NUTTX

using namespace time_literals;


namespace px4
{
namespace logger
{
constexpr size_t LogWriterFile::_min_write_chunk;

LogWriterFile::LogWriterFile(size_t buffer_size)
	: _buffers{
	//We always write larger chunks (orb messages) to the buffer, so the buffer
	//needs to be larger than the minimum write chunk (300 is somewhat arbitrary)
	{
		buffer_size,
		_min_write_chunk + 300,
		perf_alloc(PC_ELAPSED, "logger_sd_write"), perf_alloc(PC_ELAPSED, "logger_sd_fsync")},

	{
		300, // buffer size for the mission log (can be kept fairly small)
		1,
		perf_alloc(PC_ELAPSED, "logger_sd_write_mission"), perf_alloc(PC_ELAPSED, "logger_sd_fsync_mission")}
}
{
	pthread_mutex_init(&_mtx, nullptr);
	pthread_cond_init(&_cv, nullptr);
}

bool LogWriterFile::init()
{
	return true;
}

LogWriterFile::~LogWriterFile()
{
#if defined(PX4_CRYPTO)

	for (LogEncryption &encryption : _encryption) {
		free(encryption.last_block);
	}

#endif

	pthread_mutex_destroy(&_mtx);
	pthread_cond_destroy(&_cv);
}

#if defined(PX4_CRYPTO)
bool LogWriterFile::open_logfile_encryption(const LogType type)
{
	LogEncryption &encryption = _encryption[(int)type];
	encryption.algorithm = _algorithm;
	encryption.key_idx = _key_idx;
	encryption.min_blocksize = 1;

	if (encryption.algorithm == CRYPTO_NONE) {
		return true;
	}

	// open a crypto session: this log gets its own nonce
	if (!encryption.crypto.open(encryption.algorithm)) {
		return false;
	}

	// Get the minimum block size for which the encryption can be performed
	encryption.min_blocksize = math::max(encryption.crypto.get_min_blocksize(encryption.key_idx), (size_t)1);

	if (encryption.min_blocksize > 1 && encryption.last_block_size < encryption.min_blocksize) {
		free(encryption.last_block);
		encryption.last_block = (uint8_t *)malloc(encryption.min_blocksize);
		encryption.last_block_size = encryption.last_block ? encryption.min_blocksize : 0;

		if (encryption.last_block == nullptr) {
			PX4_ERR("Can't allocate the last block buffer");
			return false;
		}
	}

	return true;
}

bool LogWriterFile::init_logfile_encryption(const LogType type)
{
	LogEncryption &encryption = _encryption[(int)type];

	if (encryption.algorithm == CRYPTO_NONE) {
		return true;
	}

	// Generate a crypto key and store it to the keystore. When the other log encrypts with the key in the
	// same slot, keep that key instead: a new one would change the key under the other log's data.
	// The two logs then share the key, each with its own nonce.
	const LogType other_type = type == LogType::Full ? LogType::Mission : LogType::Full;
	const LogEncryption &other = _encryption[(int)other_type];
	const bool other_uses_key = _buffers[(int)other_type].fd() >= 0 && other.algorithm != CRYPTO_NONE
				    && other.key_idx == encryption.key_idx;

	if (!other_uses_key && !encryption.crypto.generate_key(encryption.key_idx, false)) {
		PX4_ERR("Can't generate crypto key");
		return false;
	}

	// Get the generated key, encrypted with RSA_OAEP. Open another temporary session for this.
	PX4Crypto rsa_crypto;

	if (!rsa_crypto.open(CRYPTO_RSA_OAEP)) {
		return false;
	}

	/* Get the size of an encrypted key and nonce */

	size_t key_size;
	size_t nonce_size;

	if (!rsa_crypto.get_encrypted_key(encryption.key_idx,
					  NULL,
					  &key_size,
					  _exchange_key_idx) ||
	    !encryption.crypto.get_nonce(NULL, &nonce_size) ||
	    key_size == 0) {
		rsa_crypto.close();
		return false;
	}

	/* Allocate space and get key + nonce */
	uint8_t *key = (uint8_t *)malloc(key_size + nonce_size);

	if (!key ||
	    !rsa_crypto.get_encrypted_key(
		    encryption.key_idx,
		    key,
		    &key_size,
		    _exchange_key_idx) ||
	    !encryption.crypto.get_nonce(
		    key + key_size, &nonce_size)) {
		PX4_ERR("Can't get & encrypt the key");
		free(key);
		rsa_crypto.close();
		return false;
	}

	rsa_crypto.close();

	// Write the encrypted key to the beginning of the opened log file
	int key_fd = _buffers[(int)type].fd();

	if (key_fd < 0) {
		PX4_ERR("Log file not open for storing the key, errno: %d", errno);
		free(key);
		return false;
	}

	// write header and key to the beginning of the log file
	struct ulog_key_header_s keyfile_header = {
		.magic = {'U', 'L', 'o', 'g', 'E', 'n', 'c'},
		.hdr_ver = 1,
		.timestamp = hrt_absolute_time(),
		.exchange_algorithm = CRYPTO_RSA_OAEP,
		.exchange_key = _exchange_key_idx,
		.key_size = (uint16_t)key_size,
		.initdata_size = (uint16_t)nonce_size
	};

	size_t written = ::write(key_fd, (uint8_t *)&keyfile_header, sizeof(keyfile_header));
	written += ::write(key_fd, key, key_size + nonce_size);

	// Free temporary memory allocations
	free(key);

	// Check that writing to the disk succeeded
	if (written != sizeof(keyfile_header) + key_size + nonce_size) {
		PX4_ERR("Writing the encryption key to disk fail");
		return false;
	}

	return true;
}
#endif // PX4_CRYPTO


bool LogWriterFile::start_log(LogType type, const char *filename)
{
	// At this point we don't expect the file to be open, but it can happen for very fast consecutive stop & start
	// calls. In that case we wait for the thread to close the file first.
	lock();

	while (_buffers[(int)type].fd() >= 0) {
		unlock();
		system_usleep(5000);
		lock();
	}

	unlock();

	if (type == LogType::Full) {
		// register the current file with the hardfault handler: if the system crashes,
		// the hardfault handler will append the crash log to that file on the next reboot.
		// Note that we don't deregister it when closing the log, so that crashes after disarming
		// are appended as well (the same holds for crashes before arming, which can be a bit misleading)
		int ret = hardfault_store_filename(filename);

		if (ret) {
			PX4_ERR("Failed to register ULog file to the hardfault handler (%i)", ret);
		}
	}

	{
		// The writer thread may already run for the other log type and reads the buffer state under the lock
		LockGuard lg{_mtx};

		size_t alignment = 1;

#if PX4_CRYPTO

		if (!open_logfile_encryption(type)) {
			PX4_ERR("Failed to start encrypted logging");
			_encryption[(int)type].crypto.close();
			return false;
		}

		alignment = _encryption[(int)type].min_blocksize;
#endif

		if (!_buffers[(int)type].start_log(filename, alignment)) {
			return false;
		}

#if PX4_CRYPTO
		bool enc_init = init_logfile_encryption(type);

		if (!enc_init) {
			PX4_ERR("Failed to start encrypted logging");
			_encryption[(int)type].crypto.close();
			_buffers[(int)type]._should_run.store(false);
			_buffers[(int)type].close_file();
			_buffers[(int)type].reset();
			return false;
		}

#endif
	}

	PX4_INFO("Opened %s log file: %s", log_type_str(type), filename);
	notify();
	return true;
}

int LogWriterFile::hardfault_store_filename(const char *log_file)
{
#if defined(__PX4_NUTTX) && defined(px4_savepanic) && defined(HARDFAULT_ULOG_PATH)
	int fd = open(HARDFAULT_ULOG_PATH, O_TRUNC | O_WRONLY | O_CREAT);

	if (fd < 0) {
		return -errno;
	}

	int n = strlen(log_file);

	if (n >= HARDFAULT_MAX_ULOG_FILE_LEN) {
		PX4_ERR("ULog file name too long (%s, %i>=%i)\n", log_file, n, HARDFAULT_MAX_ULOG_FILE_LEN);
		return -EINVAL;
	}

	if (n + 1 != ::write(fd, log_file, n + 1)) {
		close(fd);
		return -errno;
	}

	int ret = close(fd);

	if (ret != 0) {
		return -errno;
	}

#endif /* __PX4_NUTTX */

	return 0;
}

void LogWriterFile::stop_log(LogType type)
{
	lock();
	_buffers[(int)type]._should_run.store(false);
	unlock();
	notify();
}

int LogWriterFile::thread_start()
{
	pthread_attr_t thr_attr;
	pthread_attr_init(&thr_attr);

	sched_param param;
	/* low priority, as this is expensive disk I/O */
	param.sched_priority = SCHED_PRIORITY_DEFAULT - 40;
	(void)pthread_attr_setschedparam(&thr_attr, &param);

#ifdef CONFIG_FS_LITTLEFS
	pthread_attr_setstacksize(&thr_attr, PX4_STACK_ADJUSTED(1800));  /* littlefs needs more stack */
#else
	pthread_attr_setstacksize(&thr_attr, PX4_STACK_ADJUSTED(1400));
#endif

	int ret = pthread_create(&_thread, &thr_attr, &LogWriterFile::run_helper, this);
	pthread_attr_destroy(&thr_attr);

	return ret;
}

void LogWriterFile::thread_stop()
{
	// this will terminate the main loop of the writer thread
	lock();
	_exit_thread.store(true);
	_buffers[0]._should_run.store(false);
	_buffers[1]._should_run.store(false);
	unlock();

	notify();

	// wait for thread to complete
	int ret = pthread_join(_thread, nullptr);

	if (ret) {
		PX4_WARN("join failed: %d", ret);
	}
}

void *LogWriterFile::run_helper(void *context)
{
	px4_prctl(PR_SET_NAME, "log_writer_file", px4_getpid());

	static_cast<LogWriterFile *>(context)->run();
	return nullptr;
}

void LogWriterFile::run()
{
	while (!_exit_thread.load()) {
		// Outer endless loop
		// Wait for _should_run flag
		while (!_exit_thread.load()) {
			bool start = false;
			pthread_mutex_lock(&_mtx);
			pthread_cond_wait(&_cv, &_mtx);
			start = _buffers[0]._should_run.load() || _buffers[1]._should_run.load();
			pthread_mutex_unlock(&_mtx);

			if (start) {
				break;
			}
		}

		if (_exit_thread.load()) {
			break;
		}

		int poll_count = 0;
		hrt_abstime last_fsync = hrt_absolute_time();

		pthread_mutex_lock(&_mtx);

		while (true) {

			const hrt_abstime now = hrt_absolute_time();

			/* call fsync periodically to minimize potential loss of data */
			const bool call_fsync = ++poll_count >= 100 || (now > last_fsync + 1_s) || _want_fsync.load();
			_want_fsync.store(false);

			if (call_fsync) {
				last_fsync = now;
				poll_count = 0;
			}

			constexpr size_t min_available[(int)LogType::Count] = {
				_min_write_chunk,
				1 // For the mission log, write as soon as there is data available
			};

			/* Check all buffers for available data. Mission log is first to avoid drops */
			int i = (int)LogType::Count - 1;

			while (i >= 0) {
				void *read_ptr;
				bool is_part;
				LogFileBuffer &buffer = _buffers[i];
				size_t available = buffer.get_read_ptr(&read_ptr, &is_part);

				// Read once: stop_log() can clear it while the lock is released for the write
				const bool should_run = buffer._should_run.load();

#if defined(PX4_CRYPTO)
				LogEncryption &encryption = _encryption[i];

				// Encrypt whole blocks. Only the last piece of a stopped log can end in a partial block,
				// and that is encrypted on its own once all whole blocks are written.
				const size_t whole_blocks = available / encryption.min_blocksize * encryption.min_blocksize;
				const bool last_block = whole_blocks == 0 && available > 0 && !is_part && !should_run;

				if (!last_block) {
					available = whole_blocks;
				}

#endif // PX4_CRYPTO

				/* if sufficient data available or partial read or terminating, write data */
				if (available >= min_available[i] || is_part || (!should_run && available > 0)) {
					pthread_mutex_unlock(&_mtx);

					const void *write_ptr = read_ptr;
					size_t write_size = available;

#if defined(PX4_CRYPTO)
					/* Whole blocks are encrypted in place, and the cipher has the size of the input.
					 * See crypto_get_min_blocksize() in crypto_backend.h.
					 */

					size_t out = available;

					if (encryption.algorithm != CRYPTO_NONE && last_block) {
						// The backend can pad the partial block, so the output can be longer than the input
						memcpy(encryption.last_block, read_ptr, available);
						out = encryption.last_block_size;

						if (!encryption.crypto.encrypt_data(encryption.key_idx, encryption.last_block, available,
										    encryption.last_block, &out) || out < available) {
							PX4_ERR("Encryption of the last block failed, logfile corrupted");
						}

						write_ptr = encryption.last_block;
						write_size = out;

					} else if (encryption.algorithm != CRYPTO_NONE) {
						encryption.crypto.encrypt_data(
							encryption.key_idx,
							(uint8_t *)read_ptr,
							available,
							(uint8_t *)read_ptr,
							&out);

						if (out != available) {
							PX4_ERR("Encryption output size mismatch, logfile corrupted");
						}
					}

#endif // PX4_CRYPTO

					int written = buffer.write_to_file(write_ptr, write_size, call_fsync);

					if (written < 0) {
						// retry once
						PX4_ERR("write failed errno:%i (%s), retrying", errno, strerror(errno));
						px4_usleep(10000); // 10 milliseconds
						written = buffer.write_to_file(write_ptr, write_size, call_fsync);
					}

					/* buffer.mark_read() requires _mtx to be locked */
					pthread_mutex_lock(&_mtx);

					if (written >= 0) {
						/* subtract bytes written from number in buffer (count -= written).
						 * A padded last block takes more bytes in the file than in the buffer. */
						buffer.mark_read(math::min((size_t)written, available));

						if (!should_run && buffer.count() == 0) {
							/* Stop only when all data written */
							pthread_mutex_unlock(&_mtx);
							buffer.close_file();
							pthread_mutex_lock(&_mtx);
							buffer.reset();
						}

					} else {
						PX4_ERR("write failed (%i)", errno);
						buffer._had_write_error.store(true);
						buffer._should_run.store(false);
						pthread_mutex_unlock(&_mtx);
						buffer.close_file();
						pthread_mutex_lock(&_mtx);
						buffer.reset();
					}

				} else if (call_fsync && should_run) {
					pthread_mutex_unlock(&_mtx);
					buffer.fsync();
					pthread_mutex_lock(&_mtx);

				} else if (buffer.count() == 0 && !should_run) {
					pthread_mutex_unlock(&_mtx);
					buffer.close_file();
					pthread_mutex_lock(&_mtx);
					buffer.reset();
				}

				/* if split into 2 parts, write the second part immediately as well */
				if (!is_part) {
					--i;
				}
			}


			if (_buffers[0].fd() < 0 && _buffers[1].fd() < 0) {
				// stop when both files are closed
#if defined(PX4_CRYPTO)
				/* close the crypto sessions */

				for (LogEncryption &encryption : _encryption) {
					encryption.crypto.close();
				}

#endif // PX4_CRYPTO

				break;
			}

			/* Wait for a call to notify(), which indicates new data is available.
			 * Note that at this point there could already be new data available (because of a longer write),
			 * and calling pthread_cond_wait() will still wait for the next notify(). But this is generally
			 * not an issue because notify() is called regularly.
			 * If the logger was switched off in the meantime, do not wait for data, instead run this loop
			 * once more to write remaining data and close the file. */
			if (_buffers[0]._should_run.load() || _buffers[1]._should_run.load()) {
				pthread_cond_wait(&_cv, &_mtx);
			}
		}

		// go back to idle
		pthread_mutex_unlock(&_mtx);
	}
}

int LogWriterFile::write_message(LogType type, void *ptr, size_t size, uint64_t dropout_start)
{
	if (_need_reliable_transfer) {
		int ret;

		// if there's a dropout, write it first (because we might split the message)
		if (dropout_start) {
			while ((ret = write(type, ptr, 0, dropout_start)) == -1) {
				unlock();
				notify();
				px4_usleep(3000);
				lock();
			}
		}

		uint8_t *uptr = (uint8_t *)ptr;

		do {
			// Split into several blocks if the data is longer than the write buffer
			size_t write_size = math::min(size, _buffers[(int)type].buffer_size());

			while ((ret = write(type, uptr, write_size, 0)) == -1) {
				unlock();
				notify();
				px4_usleep(3000);
				lock();
			}

			uptr += write_size;
			size -= write_size;
		} while (size > 0);

		return ret;
	}

	return write(type, ptr, size, dropout_start);
}

int LogWriterFile::write(LogType type, void *ptr, size_t size, uint64_t dropout_start)
{
	if (!is_started(type)) {
		return 0;
	}

	// Bytes available to write
	size_t available = _buffers[(int)type].available();
	size_t dropout_size = 0;

	if (dropout_start) {
		dropout_size = sizeof(ulog_message_dropout_s);
	}

	if (size + dropout_size > available) {
		// buffer overflow
		return -1;
	}

	if (dropout_start) {
		//write dropout msg
		ulog_message_dropout_s dropout_msg;
		dropout_msg.duration = (uint16_t)(hrt_elapsed_time(&dropout_start) / 1000);
		_buffers[(int)type].write_no_check(&dropout_msg, sizeof(dropout_msg));
	}

	_buffers[(int)type].write_no_check(ptr, size);
	return 0;
}

const char *log_type_str(LogType type)
{
	switch (type) {
	case LogType::Full: return "full";

	case LogType::Mission: return "mission";

	case LogType::Count: break;
	}

	return "unknown";
}

LogWriterFile::LogFileBuffer::LogFileBuffer(size_t log_buffer_desired_size, size_t log_buffer_min_size,
		perf_counter_t perf_write, perf_counter_t perf_fsync) :
	_buffer_size(log_buffer_desired_size),
	_buffer_size_min(log_buffer_min_size),
	_perf_write(perf_write),
	_perf_fsync(perf_fsync)
{
}

LogWriterFile::LogFileBuffer::~LogFileBuffer()
{
	if (_fd >= 0) {
		close(_fd);
	}

	free(_buffer);

	perf_free(_perf_write);
	perf_free(_perf_fsync);
}

void LogWriterFile::LogFileBuffer::write_no_check(void *ptr, size_t size)
{
	size_t n = _buffer_size - _head;	// bytes to end of the buffer

	uint8_t *buffer_c = static_cast<uint8_t *>(ptr);

	if (size > n) {
		// Message goes over the end of the buffer
		memcpy(&(_buffer[_head]), buffer_c, n);
		_head = 0;

	} else {
		n = 0;
	}

	// now: n = bytes already written
	size_t p = size - n;	// number of bytes to write

	memcpy(&(_buffer[_head]), &(buffer_c[n]), p);
	_head = (_head + p) % _buffer_size;
	_count += size;
}

size_t LogWriterFile::LogFileBuffer::get_read_ptr(void **ptr, bool *is_part)
{
	// bytes available to read
	int read_ptr = _head - _count;

	if (read_ptr < 0) {
		read_ptr += _buffer_size;
		*ptr = &_buffer[read_ptr];
		*is_part = true;
		return _buffer_size - read_ptr;

	} else {
		*ptr = &_buffer[read_ptr];
		*is_part = false;
		return _count;
	}
}

bool LogWriterFile::LogFileBuffer::start_log(const char *filename, size_t alignment)
{
	_fd = ::open(filename, O_CREAT | O_WRONLY, PX4_O_MODE_666);
	_had_write_error.store(false);

	if (_fd < 0) {
		PX4_ERR("Can't open log file %s, errno: %d", filename, errno);
		return false;
	}

	// The buffer is kept between logs: allocate it again if the block size of a new log does not fit it
	if (_buffer != nullptr && _buffer_size % alignment != 0) {
		free(_buffer);
		_buffer = nullptr;
	}

	if (_buffer == nullptr) {
		// A multiple of the alignment, so the data up to the end of the buffer is whole cipher blocks
		const size_t min_size = (_buffer_size_min + alignment - 1) / alignment * alignment;
		_buffer_size = (math::max(_buffer_size, min_size) + alignment - 1) / alignment * alignment;

#if defined(__PX4_NUTTX)
		struct mallinfo alloc_info = mallinfo();

		// reduced to largest available free chunk, but leave at least 1 kB available
		static constexpr ssize_t one_kb = 1024;
		const ssize_t free_size = (alloc_info.mxordblk - one_kb) / one_kb * one_kb;
		const ssize_t reduced_buffer_size = math::max(free_size / (ssize_t)alignment * (ssize_t)alignment,
						    (ssize_t)min_size);

		if ((reduced_buffer_size > 0) && ((ssize_t)_buffer_size > reduced_buffer_size)) {
			PX4_WARN("requested buffer size %zuB limited to available %zdB (available plus 1 kB margin)",
				 _buffer_size, reduced_buffer_size);

			_buffer_size = reduced_buffer_size;
		}

#endif // __PX4_NUTTX

		_buffer = (uint8_t *) px4_cache_aligned_alloc(_buffer_size);

		if (_buffer == nullptr) {
			PX4_ERR("Can't create log buffer");
			::close(_fd);
			_fd = -1;
			return false;
		}
	}

	// Clear buffer and counters
	_head = 0;
	_count = 0;
	_total_written.store(0);

	_should_run.store(true);

	return true;
}

void LogWriterFile::LogFileBuffer::fsync() const
{
	perf_begin(_perf_fsync);
	::fsync(_fd);
	perf_end(_perf_fsync);
}

ssize_t LogWriterFile::LogFileBuffer::write_to_file(const void *buffer, size_t size, bool call_fsync) const
{
	perf_begin(_perf_write);
	ssize_t ret = ::write(_fd, buffer, size);
	perf_end(_perf_write);

	if (call_fsync) {
		fsync();
	}

	return ret;
}

void LogWriterFile::LogFileBuffer::close_file()
{
	if (_fd >= 0) {
		int res = close(_fd);

		if (res) {
			PX4_WARN("closing log file failed (%i)", errno);

		} else {
			PX4_INFO("closed logfile, bytes written: %zu", _total_written.load());
		}
	}
}

void LogWriterFile::LogFileBuffer::reset()
{
	_head = 0;
	_count = 0;
	_total_written.store(0);
	_fd = -1;
}

}
}
