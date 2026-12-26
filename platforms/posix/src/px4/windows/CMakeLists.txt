# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

# The POSIX layer for Windows. A program that links px4_windows_posix finds the
# POSIX headers of include/ in front of those of the C runtime. The directory has
# no other dependency, so it also builds outside PX4:
#
#   add_subdirectory(platforms/posix/src/px4/windows)
#   target_link_libraries(my_program PRIVATE px4_windows_posix)

# PX4 includes its visibility.h in front of every file (for cl.exe also gnu_extensions.h), and those are
# users of these headers. The files of the layer choose what they see of the C runtime before their first
# header
get_directory_property(options COMPILE_OPTIONS)
list(REMOVE_ITEM options -include visibility.h)
list(FILTER options EXCLUDE REGEX "^/FI")
set_directory_properties(PROPERTIES COMPILE_OPTIONS "${options}")

file(GLOB sources CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/posix/*.cpp)

add_library(px4_windows_posix STATIC ${sources})

target_compile_features(px4_windows_posix PRIVATE cxx_std_17)

# PX4 builds with -fcheck-new for NuttX, where operator new returns null. Here it throws, and with that
# option GCC 15 warns about std::vector writing to a null pointer
target_compile_options(px4_windows_posix PRIVATE $<$<CXX_COMPILER_ID:GNU>:-fno-check-new>)

# SYSTEM, because for a program these are the headers of its system. POSIX has names that a compiler
# would warn about, such as a function sigaction() next to struct sigaction
if(MINGW)
	# A few headers of libstdc++ and mingw-w64 look for the next one behind the layer
	target_include_directories(px4_windows_posix SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include/mingw)
	target_compile_definitions(px4_windows_posix PUBLIC __USE_MINGW_ANSI_STDIO=1) # printf() of ISO C
endif()

target_include_directories(px4_windows_posix SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_compile_definitions(px4_windows_posix
	PUBLIC
		# The headers of the C runtime offer ISO C only and leave the names of POSIX to the layer
		_CRT_DECLARE_NONSTDC_NAMES=0 # Microsoft's runtime
		NO_OLDNAMES                  # mingw-w64
	PRIVATE
		_CRT_SECURE_NO_WARNINGS # advice to use functions of Microsoft instead of ISO C
		_WIN32_WINNT=0x0A00     # Windows 10
		NOMINMAX
		WIN32_LEAN_AND_MEAN
)

target_link_libraries(px4_windows_posix
	PUBLIC
		bcrypt          # random numbers
		iphlpapi        # network interfaces
		ntdll           # the state of a pipe and the access rights of a handle
		synchronization # WaitOnAddress
		userenv         # the directory of the user
		ws2_32          # sockets
)

if(MINGW)
	# A shared libstdc++ brings winpthreads, and GCC adds it by itself. Two sets of threads in one
	# program would not know each other, and a function that the layer lacks would not be noticed
	target_link_options(px4_windows_posix INTERFACE -static -no-pthread)
endif()

# Programs that link the layer get their arguments in UTF-8, see utf8.manifest
set(is_program $<STREQUAL:$<TARGET_PROPERTY:TYPE>,EXECUTABLE>)

if(MINGW)
	# With a command of its own, because the resource compiler does not understand the options for GCC
	set(manifest ${CMAKE_CURRENT_BINARY_DIR}/utf8_manifest.o)
	add_custom_command(OUTPUT ${manifest}
		COMMAND ${CMAKE_RC_COMPILER} -O coff utf8.rc ${manifest}
		DEPENDS utf8.rc utf8.manifest
		WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
		VERBATIM
	)
	add_custom_target(px4_windows_manifest DEPENDS ${manifest})
	add_dependencies(px4_windows_posix px4_windows_manifest)
	target_link_options(px4_windows_posix INTERFACE $<${is_program}:${manifest}>)
else()
	target_sources(px4_windows_posix INTERFACE $<${is_program}:${CMAKE_CURRENT_SOURCE_DIR}/utf8.manifest>)
endif()
