/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stdio.h
 *
 * <stdio.h>: streams on top of the descriptors of the layer.
 *
 * The streams of the C runtime write to files, and that is all they can do: no sockets, no serial
 * ports, no line buffering, no end by a signal, and names of files in the code page of the system. So
 * these are streams of the layer's own, and everything that a descriptor can do works with them. A
 * FILE that the runtime has made, for example inside std::ofstream or by fopen_s(), is passed on to
 * the runtime.
 *
 * The functions of <wchar.h> for streams, such as fwprintf(), belong to the runtime and do not work
 * with these streams.
 */

#ifdef PX4_POSIX_RUNTIME_STDIO // for the one file of the layer that calls the runtime

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/stdio.h>
#else
#pragma GCC system_header
#include_next <stdio.h>
#endif

#else

#pragma once

// The header of the runtime declares its functions under names that nothing defines. That is not
// possible for snprintf() and vsnprintf(), which it defines. But both only call another function
#define asprintf         px4_runtime_asprintf
#define clearerr         px4_runtime_clearerr
#define ctermid          px4_runtime_ctermid
#define dprintf          px4_runtime_dprintf
#define fclose           px4_runtime_fclose
#define fdopen           px4_runtime_fdopen
#define feof             px4_runtime_feof
#define ferror           px4_runtime_ferror
#define fflush           px4_runtime_fflush
#define fgetc            px4_runtime_fgetc
#define fgetpos          px4_runtime_fgetpos
#define fgets            px4_runtime_fgets
#define fileno           px4_runtime_fileno
#define flockfile        px4_runtime_flockfile
#define fmemopen         px4_runtime_fmemopen
#define fopen            px4_runtime_fopen
#define fprintf          px4_runtime_fprintf
#define fputc            px4_runtime_fputc
#define fputs            px4_runtime_fputs
#define fread            px4_runtime_fread
#define freopen          px4_runtime_freopen
#define fscanf           px4_runtime_fscanf
#define fseek            px4_runtime_fseek
#define fseeko           px4_runtime_fseeko
#define fsetpos          px4_runtime_fsetpos
#define ftell            px4_runtime_ftell
#define ftello           px4_runtime_ftello
#define ftrylockfile     px4_runtime_ftrylockfile
#define funlockfile      px4_runtime_funlockfile
#define fwrite           px4_runtime_fwrite
#define getc             px4_runtime_getc
#define getc_unlocked    px4_runtime_getc_unlocked
#define getchar          px4_runtime_getchar
#define getchar_unlocked px4_runtime_getchar_unlocked
#define getdelim         px4_runtime_getdelim
#define getline          px4_runtime_getline
#define open_memstream   px4_runtime_open_memstream
#define pclose           px4_runtime_pclose
#define perror           px4_runtime_perror
#define popen            px4_runtime_popen
#define printf           px4_runtime_printf
#define putc             px4_runtime_putc
#define putc_unlocked    px4_runtime_putc_unlocked
#define putchar          px4_runtime_putchar
#define putchar_unlocked px4_runtime_putchar_unlocked
#define puts             px4_runtime_puts
#define remove           px4_runtime_remove
#define rename           px4_runtime_rename
#define renameat         px4_runtime_renameat
#define rewind           px4_runtime_rewind
#define scanf            px4_runtime_scanf
#define setbuf           px4_runtime_setbuf
#define setvbuf          px4_runtime_setvbuf
#define sprintf          px4_runtime_sprintf
#define sscanf           px4_runtime_sscanf
#define tmpfile          px4_runtime_tmpfile
#define tmpnam           px4_runtime_tmpnam
#define ungetc           px4_runtime_ungetc
#define vasprintf        px4_runtime_vasprintf
#define vdprintf         px4_runtime_vdprintf
#define vfprintf         px4_runtime_vfprintf
#define vfscanf          px4_runtime_vfscanf
#define vprintf          px4_runtime_vprintf
#define vscanf           px4_runtime_vscanf
#define vsprintf         px4_runtime_vsprintf
#define vsscanf          px4_runtime_vsscanf

#define __mingw_snprintf         px4_posix_snprintf
#define __mingw_vsnprintf        px4_posix_vsnprintf
#define __stdio_common_vsprintf  px4_posix_common_vsprintf // in the runtime of Microsoft

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/stdio.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <stdio.h>
#endif

#undef __mingw_snprintf
#undef __mingw_vsnprintf
#undef __stdio_common_vsprintf

#undef asprintf
#undef clearerr
#undef ctermid
#undef dprintf
#undef fclose
#undef fdopen
#undef feof
#undef ferror
#undef fflush
#undef fgetc
#undef fgetpos
#undef fgets
#undef fileno
#undef flockfile
#undef fmemopen
#undef fopen
#undef fprintf
#undef fputc
#undef fputs
#undef fread
#undef freopen
#undef fscanf
#undef fseek
#undef fseeko
#undef fsetpos
#undef ftell
#undef ftello
#undef ftrylockfile
#undef funlockfile
#undef fwrite
#undef getc
#undef getc_unlocked
#undef getchar
#undef getchar_unlocked
#undef getdelim
#undef getline
#undef open_memstream
#undef pclose
#undef perror
#undef popen
#undef printf
#undef putc
#undef putc_unlocked
#undef putchar
#undef putchar_unlocked
#undef puts
#undef remove
#undef rename
#undef renameat
#undef rewind
#undef scanf
#undef setbuf
#undef setvbuf
#undef sprintf
#undef sscanf
#undef tmpfile
#undef tmpnam
#undef ungetc
#undef vasprintf
#undef vdprintf
#undef vfprintf
#undef vfscanf
#undef vprintf
#undef vscanf
#undef vsprintf
#undef vsscanf

#include <px4_posix/linkage.h>

#include <errno.h>
#include <stdarg.h>
#include <stddef.h>
#include <sys/types.h>

#undef BUFSIZ
#undef FILENAME_MAX
#undef FOPEN_MAX
#undef L_ctermid
#undef L_tmpnam
#undef P_tmpdir
#undef stderr
#undef stdin
#undef stdout

#define BUFSIZ       4096
#define FILENAME_MAX 4096 // PATH_MAX
#define FOPEN_MAX    2048 // descriptors of msvcrt.dll
#define L_ctermid    9
#define L_tmpnam     20
#define P_tmpdir     "/tmp"

struct px4_posix_stream;

#if defined(__clang__)
#define PX4_POSIX_FORMAT(kind, text, first) __attribute__((format(kind, text, first)))
#elif defined(__GNUC__)
#define PX4_POSIX_FORMAT(kind, text, first) __attribute__((format(gnu_##kind, text, first))) // not the formats of msvcrt.dll
#else
#define PX4_POSIX_FORMAT(kind, text, first)
#endif

PX4_POSIX_C_BEGIN

extern struct px4_posix_stream px4_posix_stdin;
extern struct px4_posix_stream px4_posix_stdout;
extern struct px4_posix_stream px4_posix_stderr;

void px4_posix_clearerr(FILE *stream);
char *px4_posix_ctermid(char *name);
int px4_posix_fclose(FILE *stream);
FILE *px4_posix_fdopen(int fd, const char *mode);
int px4_posix_feof(FILE *stream);
int px4_posix_ferror(FILE *stream);
int px4_posix_fflush(FILE *stream);
int px4_posix_fgetc(FILE *stream);
char *px4_posix_fgets(char *text, int size, FILE *stream);
int px4_posix_fileno(FILE *stream);
void px4_posix_flockfile(FILE *stream);
FILE *px4_posix_fmemopen(void *buffer, size_t size, const char *mode);
FILE *px4_posix_fopen(const char *path, const char *mode);
int px4_posix_fputc(int character, FILE *stream);
int px4_posix_fputs(const char *text, FILE *stream);
size_t px4_posix_fread(void *data, size_t size, size_t count, FILE *stream);
FILE *px4_posix_freopen(const char *path, const char *mode, FILE *stream);
int px4_posix_fseeko(FILE *stream, off_t offset, int whence);
off_t px4_posix_ftello(FILE *stream);
int px4_posix_ftrylockfile(FILE *stream);
void px4_posix_funlockfile(FILE *stream);
size_t px4_posix_fwrite(const void *data, size_t size, size_t count, FILE *stream);
ssize_t px4_posix_getdelim(char **line, size_t *size, int delimiter, FILE *stream);
FILE *px4_posix_open_memstream(char **data, size_t *size);
int px4_posix_pclose(FILE *stream);
void px4_posix_perror(const char *text);
FILE *px4_posix_popen(const char *command, const char *mode);
int px4_posix_puts(const char *text);
int px4_posix_remove(const char *path);
int px4_posix_rename(int directory, const char *path, int new_directory, const char *new_path);
int px4_posix_setvbuf(FILE *stream, char *buffer, int mode, size_t size);
FILE *px4_posix_tmpfile(void);
char *px4_posix_tmpnam(char *name);
int px4_posix_snprintf(char *text, size_t size, const char *format, ...) PX4_POSIX_FORMAT(printf, 3, 4);
int px4_posix_ungetc(int character, FILE *stream);
int px4_posix_vasprintf(char **text, const char *format, va_list arguments);
int px4_posix_vdprintf(int fd, const char *format, va_list arguments);
int px4_posix_vfprintf(FILE *stream, const char *format, va_list arguments);
int px4_posix_vfscanf(FILE *stream, const char *format, va_list arguments);
int px4_posix_vsnprintf(char *text, size_t size, const char *format, va_list arguments);
int px4_posix_vsscanf(const char *text, const char *format, va_list arguments);

#ifdef __MINGW32__
int __mingw_vsnprintf(char *text, size_t size, const char *format, va_list arguments); // for libstdc++
#endif

PX4_POSIX_C_END

#define stdin  ((FILE *)&px4_posix_stdin)
#define stdout ((FILE *)&px4_posix_stdout)
#define stderr ((FILE *)&px4_posix_stderr)

#define PX4_POSIX_AT_FDCWD (-100) // AT_FDCWD belongs to <fcntl.h>

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE void clearerr(FILE *stream) { px4_posix_clearerr(stream); }
PX4_POSIX_INLINE char *ctermid(char *name) { return px4_posix_ctermid(name); }
PX4_POSIX_INLINE int fclose(FILE *stream) { return px4_posix_fclose(stream); }
PX4_POSIX_INLINE FILE *fdopen(int fd, const char *mode) { return px4_posix_fdopen(fd, mode); }
PX4_POSIX_INLINE int feof(FILE *stream) { return px4_posix_feof(stream); }
PX4_POSIX_INLINE int ferror(FILE *stream) { return px4_posix_ferror(stream); }
PX4_POSIX_INLINE int fflush(FILE *stream) { return px4_posix_fflush(stream); }
PX4_POSIX_INLINE int fgetc(FILE *stream) { return px4_posix_fgetc(stream); }

PX4_POSIX_INLINE int fgetpos(FILE *stream, fpos_t *position)
{
	return (*position = px4_posix_ftello(stream)) == -1 ? -1 : 0;
}

PX4_POSIX_INLINE char *fgets(char *text, int size, FILE *stream) { return px4_posix_fgets(text, size, stream); }
PX4_POSIX_INLINE int fileno(FILE *stream) { return px4_posix_fileno(stream); }
PX4_POSIX_INLINE void flockfile(FILE *stream) { px4_posix_flockfile(stream); }
PX4_POSIX_INLINE FILE *fmemopen(void *buffer, size_t size, const char *mode) { return px4_posix_fmemopen(buffer, size, mode); }
PX4_POSIX_INLINE FILE *fopen(const char *path, const char *mode) { return px4_posix_fopen(path, mode); }
PX4_POSIX_INLINE int fputc(int character, FILE *stream) { return px4_posix_fputc(character, stream); }
PX4_POSIX_INLINE int fputs(const char *text, FILE *stream) { return px4_posix_fputs(text, stream); }

PX4_POSIX_INLINE size_t fread(void *data, size_t size, size_t count, FILE *stream)
{
	return px4_posix_fread(data, size, count, stream);
}

PX4_POSIX_INLINE FILE *freopen(const char *path, const char *mode, FILE *stream) { return px4_posix_freopen(path, mode, stream); }
PX4_POSIX_INLINE int fseek(FILE *stream, long offset, int whence) { return px4_posix_fseeko(stream, offset, whence); }
PX4_POSIX_INLINE int fseeko(FILE *stream, off_t offset, int whence) { return px4_posix_fseeko(stream, offset, whence); }
PX4_POSIX_INLINE int fsetpos(FILE *stream, const fpos_t *position) { return px4_posix_fseeko(stream, *position, SEEK_SET); }
PX4_POSIX_INLINE off_t ftello(FILE *stream) { return px4_posix_ftello(stream); }
PX4_POSIX_INLINE int ftrylockfile(FILE *stream) { return px4_posix_ftrylockfile(stream); }
PX4_POSIX_INLINE void funlockfile(FILE *stream) { px4_posix_funlockfile(stream); }

PX4_POSIX_INLINE size_t fwrite(const void *data, size_t size, size_t count, FILE *stream)
{
	return px4_posix_fwrite(data, size, count, stream);
}

PX4_POSIX_INLINE int getc(FILE *stream) { return px4_posix_fgetc(stream); }
PX4_POSIX_INLINE int getc_unlocked(FILE *stream) { return px4_posix_fgetc(stream); }
PX4_POSIX_INLINE int getchar(void) { return px4_posix_fgetc(stdin); }
PX4_POSIX_INLINE int getchar_unlocked(void) { return px4_posix_fgetc(stdin); }

PX4_POSIX_INLINE ssize_t getdelim(char **line, size_t *size, int delimiter, FILE *stream)
{
	return px4_posix_getdelim(line, size, delimiter, stream);
}

PX4_POSIX_INLINE ssize_t getline(char **line, size_t *size, FILE *stream) { return px4_posix_getdelim(line, size, '\n', stream); }
PX4_POSIX_INLINE FILE *open_memstream(char **data, size_t *size) { return px4_posix_open_memstream(data, size); }
PX4_POSIX_INLINE int pclose(FILE *stream) { return px4_posix_pclose(stream); }
PX4_POSIX_INLINE void perror(const char *text) { px4_posix_perror(text); }
PX4_POSIX_INLINE FILE *popen(const char *command, const char *mode) { return px4_posix_popen(command, mode); }
PX4_POSIX_INLINE int putc(int character, FILE *stream) { return px4_posix_fputc(character, stream); }
PX4_POSIX_INLINE int putc_unlocked(int character, FILE *stream) { return px4_posix_fputc(character, stream); }
PX4_POSIX_INLINE int putchar(int character) { return px4_posix_fputc(character, stdout); }
PX4_POSIX_INLINE int putchar_unlocked(int character) { return px4_posix_fputc(character, stdout); }
PX4_POSIX_INLINE int puts(const char *text) { return px4_posix_puts(text); }
PX4_POSIX_INLINE int remove(const char *path) { return px4_posix_remove(path); }

PX4_POSIX_INLINE int rename(const char *path, const char *new_path)
{
	return px4_posix_rename(PX4_POSIX_AT_FDCWD, path, PX4_POSIX_AT_FDCWD, new_path);
}

PX4_POSIX_INLINE int renameat(int directory, const char *path, int new_directory, const char *new_path)
{
	return px4_posix_rename(directory, path, new_directory, new_path);
}

PX4_POSIX_INLINE void setbuf(FILE *stream, char *buffer)
{
	px4_posix_setvbuf(stream, buffer, buffer != NULL ? _IOFBF : _IONBF, BUFSIZ);
}

PX4_POSIX_INLINE int setvbuf(FILE *stream, char *buffer, int mode, size_t size)
{
	return px4_posix_setvbuf(stream, buffer, mode, size);
}

PX4_POSIX_INLINE FILE *tmpfile(void) { return px4_posix_tmpfile(); }
PX4_POSIX_INLINE char *tmpnam(char *name) { return px4_posix_tmpnam(name); }
PX4_POSIX_INLINE int ungetc(int character, FILE *stream) { return px4_posix_ungetc(character, stream); }

PX4_POSIX_INLINE long ftell(FILE *stream)
{
	const off_t position = px4_posix_ftello(stream);

	if (position != (long)position) {
		errno = EOVERFLOW;
		return -1;
	}

	return (long)position;
}

PX4_POSIX_INLINE void rewind(FILE *stream)
{
	px4_posix_fseeko(stream, 0, SEEK_SET);
	px4_posix_clearerr(stream);
}

PX4_POSIX_INLINE int vasprintf(char **text, const char *format, va_list arguments)
{
	return px4_posix_vasprintf(text, format, arguments);
}

PX4_POSIX_INLINE int vdprintf(int fd, const char *format, va_list arguments) { return px4_posix_vdprintf(fd, format, arguments); }

PX4_POSIX_INLINE int vfprintf(FILE *stream, const char *format, va_list arguments)
{
	return px4_posix_vfprintf(stream, format, arguments);
}

PX4_POSIX_INLINE int vfscanf(FILE *stream, const char *format, va_list arguments)
{
	return px4_posix_vfscanf(stream, format, arguments);
}

PX4_POSIX_INLINE int vprintf(const char *format, va_list arguments) { return px4_posix_vfprintf(stdout, format, arguments); }
PX4_POSIX_INLINE int vscanf(const char *format, va_list arguments) { return px4_posix_vfscanf(stdin, format, arguments); }

PX4_POSIX_INLINE int vsprintf(char *text, const char *format, va_list arguments)
{
	return px4_posix_vsnprintf(text, 0x7fffffff, format, arguments);
}

PX4_POSIX_INLINE int vsscanf(const char *text, const char *format, va_list arguments)
{
	return px4_posix_vsscanf(text, format, arguments);
}

PX4_POSIX_FORMAT(printf, 2, 3) PX4_POSIX_INLINE int asprintf(char **text, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vasprintf(text, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(printf, 2, 3) PX4_POSIX_INLINE int dprintf(int fd, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vdprintf(fd, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(printf, 2, 3) PX4_POSIX_INLINE int fprintf(FILE *stream, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vfprintf(stream, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(scanf, 2, 3) PX4_POSIX_INLINE int fscanf(FILE *stream, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vfscanf(stream, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(printf, 1, 2) PX4_POSIX_INLINE int printf(const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vfprintf(stdout, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(scanf, 1, 2) PX4_POSIX_INLINE int scanf(const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vfscanf(stdin, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(printf, 2, 3) PX4_POSIX_INLINE int sprintf(char *text, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vsnprintf(text, 0x7fffffff, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_FORMAT(scanf, 2, 3) PX4_POSIX_INLINE int sscanf(const char *text, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int result = px4_posix_vsscanf(text, format, arguments);
	va_end(arguments);
	return result;
}

PX4_POSIX_INLINE_END

#endif // PX4_POSIX_RUNTIME_STDIO
