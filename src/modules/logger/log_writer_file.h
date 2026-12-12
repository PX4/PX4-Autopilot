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

#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/atomic.h>
#include <stdint.h>
#include <pthread.h>
#include <drivers/drv_hrt.h>
#include <perf/perf_counter.h>

#if defined(PX4_CRYPTO)
# include <px4_platform_common/crypto.h>
#endif // PX4_CRYPTO

namespace px4
{
namespace logger
{

/**
 * @enum LogType
 * Defines different log (file) types
 */
enum class LogType {
	Full = 0, //!< Normal, full size log
	Mission,  //!< reduced mission log (e.g. for geotagging)

	Count
};

const char *log_type_str(LogType type);

/**
 * @class LogWriterFile
 * Writes logging data to a file
 */
class LogWriterFile
{
public:
	LogWriterFile(size_t buffer_size);
	~LogWriterFile();

	bool init();

	/**
	 * start the thread
	 * @return 0 on success, error number otherwise (@see pthread_create)
	 */
	int thread_start();

	void thread_stop();

	bool start_log(LogType type, const char *filename);

	void stop_log(LogType type);

	bool is_started(LogType type) const { return _buffers[(int)type]._should_run.load(); }

	/** @see LogWriter::write_message() */
	int write_message(LogType type, void *ptr, size_t size, uint64_t dropout_start = 0);

	void lock()
	{
		pthread_mutex_lock(&_mtx);
	}

	void unlock()
	{
		pthread_mutex_unlock(&_mtx);
	}

	void notify()
	{
		pthread_cond_broadcast(&_cv);
	}

	size_t get_total_written(LogType type) const
	{
		return _buffers[(int)type].total_written();
	}

	size_t get_buffer_size(LogType type) const
	{
		return _buffers[(int)type].buffer_size();
	}

	size_t get_buffer_fill_count(LogType type) const
	{
		return _buffers[(int)type].count();
	}

	void set_need_reliable_transfer(bool need_reliable)
	{
		if (!need_reliable && _need_reliable_transfer) {
			_want_fsync.store(true);
		}

		_need_reliable_transfer = need_reliable;
	}

	bool need_reliable_transfer() const
	{
		return _need_reliable_transfer;
	}

	bool had_write_error() const { return _buffers[(int)LogType::Full]._had_write_error.load(); }

	pthread_t thread_id() const { return _thread; }

#if defined(PX4_CRYPTO)
	void set_encryption_parameters(px4_crypto_algorithm_t algorithm, uint8_t key_idx,  uint8_t exchange_key_idx)
	{
		_algorithm = algorithm;
		_key_idx = key_idx;
		_exchange_key_idx = exchange_key_idx;
	}
#endif // PX4_CRYPTO

private:
	static void *run_helper(void *);

	void run();

	/**
	 * permanently store the ulog file name for the hardfault crash handler, so that it can
	 * append crash logs to the last ulog file.
	 * @param log_file path to the log file
	 * @return 0 on success, <0 errno otherwise
	 */
	int hardfault_store_filename(const char *log_file);

	/**
	 * write w/o waiting/blocking
	 */
	int write(LogType type, void *ptr, size_t size, uint64_t dropout_start);

	/* 512 didn't seem to work properly, 4096 should match the FAT cluster size */
	static constexpr size_t	_min_write_chunk = 4096;

	class LogFileBuffer
	{
	public:
		LogFileBuffer(size_t log_buffer_desired_size, size_t log_buffer_min_size,
			      perf_counter_t perf_write, perf_counter_t perf_fsync);

		~LogFileBuffer();

		/**
		 * @param alignment the buffer size is made a multiple of this, see LogEncryption::min_blocksize
		 */
		bool start_log(const char *filename, size_t alignment);

		void close_file();

		void reset();

		size_t get_read_ptr(void **ptr, bool *is_part);

		/**
		 * Write to the buffer but assuming there is enough space
		 */
		inline void write_no_check(void *ptr, size_t size);

		size_t available() const { return _buffer_size - _count; }

		int fd() const { return _fd; }

		inline ssize_t write_to_file(const void *buffer, size_t size, bool call_fsync) const;

		inline void fsync() const;

		// _count is protected by LogWriterFile::_mtx (callers must hold it).
		// _total_written is also written under that lock, but read without it
		// from the logger main thread (log-rotation check), so use an atomic
		// to make the unlocked read race-free.
		void mark_read(size_t n) { _count -= n; _total_written.fetch_add(n); }

		size_t total_written() const { return _total_written.load(); }
		size_t buffer_size() const { return _buffer_size; }
		size_t count() const { return _count; }

		px4::atomic_bool _should_run{false}; // read without the lock in is_started()
		px4::atomic_bool _had_write_error{false};
	private:
		size_t _buffer_size;
		const size_t _buffer_size_min;
		int	_fd = -1;
		uint8_t *_buffer = nullptr;
		size_t _head = 0; ///< next position to write to
		size_t _count = 0; ///< number of bytes in _buffer to be written
		px4::atomic<size_t> _total_written{0};
		perf_counter_t _perf_write;
		perf_counter_t _perf_fsync;
	};

	LogFileBuffer _buffers[(int)LogType::Count];

	px4::atomic_bool	_exit_thread{false};
	bool			_need_reliable_transfer{false};
	px4::atomic_bool	_want_fsync{false};
	pthread_mutex_t		_mtx;
	pthread_cond_t		_cv;
	pthread_t _thread = 0;

#if defined(PX4_CRYPTO)
	bool open_logfile_encryption(const LogType type);
	bool init_logfile_encryption(const LogType type);

	// Encryption of one log. Both logs can run at the same time: each has its own session, so its own nonce
	// and stream position, and keeps the parameters it started with.
	struct LogEncryption {
		PX4Crypto crypto;
		px4_crypto_algorithm_t algorithm{CRYPTO_NONE};
		uint8_t key_idx{0};

		// The writer encrypts whole blocks while a log runs. The buffer sizes are a multiple of it,
		// so the data up to the end of a buffer is whole blocks as well.
		size_t min_blocksize{1};

		// The last partial block of a log is encrypted here: the backend can pad it up to a whole block.
		uint8_t *last_block{nullptr};
		size_t last_block_size{0};
	};

	LogEncryption _encryption[(int)LogType::Count];

	// Parameters for the next log that starts
	px4_crypto_algorithm_t _algorithm;
	uint8_t _key_idx;
	uint8_t _exchange_key_idx;
#endif // PX4_CRYPTO

};

}
}
