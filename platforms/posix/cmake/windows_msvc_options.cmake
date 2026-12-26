# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

#=============================================================================
#
#	cl.exe and clang-cl take the options of cl.exe, while PX4 and most of the
#	libraries it builds name the options of GCC and Clang. The CMake files keep
#	that one dialect. Once every target exists, px4_msvc_translate_targets()
#	rewrites the options of all of them (called from finalize.cmake).
#
#	Both get the equivalent where cl.exe has one: /O2 for -O3, /Od for -Og, /W4
#	for -Wall. clang-cl also gets the warnings of Clang, and its -f and -m options
#	behind /clang:. An option without an equivalent is dropped.
#

#=============================================================================
#
#	px4_msvc_add_options
#
#	What the options of GCC have no word for. The rest, such as the warning
#	level, comes from px4_add_common_flags() and is translated below.
#
function(px4_msvc_add_options)

	add_compile_options(
		/utf-8
		/bigobj
		/permissive-
		/Zc:__cplusplus
		/Zc:inline
	)

	# CMake's default, /EHsc, says that a function of C never throws. In the POSIX layer the functions
	# that block do: that is how the stack of a cancelled thread unwinds, with its lock guards
	string(REPLACE "/EHsc" "/EHs" flags "${CMAKE_CXX_FLAGS}")
	set(CMAKE_CXX_FLAGS "${flags}" CACHE STRING "Flags used by the CXX compiler during all build types." FORCE)

	if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
		add_compile_options(
			/Zc:preprocessor
			/FI${PX4_SOURCE_DIR}/platforms/posix/src/px4/windows/gnu_extensions.h

			/w14302 /w14311 /w14312 # a pointer cut to 32 bits: long has 32 bits here

			# GNU extensions that PX4 uses and cl.exe understands
			/wd4068 # #pragma GCC
			/wd4200 # flexible array members
			/wd4201 # anonymous structs

			# what PX4 doesn't ask of GCC and Clang either
			/wd4101 # an exception that is caught and not used
			/wd4127 # a condition that is constant
			/wd4244 /wd4245 /wd4267 /wd4305 /wd4310 # conversions: -Wconversion
			/wd4324 # padding for alignas(): -Wpadded
			/wd4334 # a shift of 32 bits whose result becomes 64 bits wide
			/wd4611 # setjmp() in C++
			/wd4702 # code that is never reached: -Wunreachable-code
			/wd4723 # a division by a float that may be zero
			/wd4804 /wd4805 # a bool in calculations and comparisons

			# GCC and Clang know better
			/wd4701 # which variables have no value (-Wmaybe-uninitialized)
			/wd4864 # which calls need the keyword "template": none of a template of the class itself

			# PX4 is C++17. cl.exe needs C++20 for designated initializers, and gets the rest of C++17 back
			/Zc:char8_t- # u8"" is an array of char
			/wd5054 /wd5055 # an enum in calculations with others or with floats, deprecated since C++20
		)
		add_compile_definitions(_SILENCE_ALL_CXX20_DEPRECATION_WARNINGS)
	endif()

endfunction()

# Warnings of GCC and Clang with an equivalent in cl.exe: -Wno-<name> becomes /wd<numbers>
set(PX4_MSVC_WARNINGS
	array-bounds:4789
	deprecated-declarations:4996
	empty-body:4390
	enum-compare:5054
	implicit-fallthrough:5262
	implicit-function-declaration:4013
	incompatible-pointer-types:4133
	maybe-uninitialized:4701,4703
	narrowing:4838
	overloaded-virtual:4263,4264
	return-type:4715,4716
	shadow:4456,4457,4458,4459
	sign-compare:4018,4388,4389
	switch:4061,4062
	type-limits:4296
	uninitialized:4700,4701,4703
	unknown-pragmas:4068
	unused:4100,4101,4102,4189,4505
	unused-but-set-parameter:4100
	unused-but-set-variable:4189
	unused-function:4505
	unused-parameter:4100
	unused-variable:4101,4189
)

# px4_msvc_translate_options(<out-var> <option>...)
#
# An option without an equivalent is dropped, so that a new one of GCC never stops the build
function(px4_msvc_translate_options out_var)
	set(options)
	set(result)
	set(is_forced_include FALSE)
	set(is_dropped FALSE)

	foreach(option IN LISTS ARGN)
		if(option MATCHES "^SHELL:(.*)$")
			separate_arguments(option UNIX_COMMAND "${CMAKE_MATCH_1}")
		endif()

		list(APPEND options ${option})
	endforeach()

	foreach(option IN LISTS options)
		# A generator expression holds one or several options: $<$<COMPILE_LANGUAGE:C>:-Wno-a;-Wno-b>
		set(before "")
		set(after "")

		if(option MATCHES "^(\\$<[^-/]*:)(-.*)$")
			set(before "${CMAKE_MATCH_1}")
			set(option "${CMAKE_MATCH_2}")
		endif()

		if(option MATCHES "^([^$]*[^>])(>+)$")
			set(option "${CMAKE_MATCH_1}")
			set(after "${CMAKE_MATCH_2}")
		endif()

		set(translated "")

		if(is_forced_include)
			set(translated "/FI${option}")
			set(is_forced_include FALSE)

		elseif(option STREQUAL "-include")
			set(is_forced_include TRUE)

		# an option of cl.exe, one that both have, or another generator expression
		elseif(option MATCHES "^(/|-[DUI]|\\$)")
			set(translated "${option}")

		# the argument of the option in front of it
		elseif(option MATCHES "^[^-]")
			if(NOT is_dropped)
				set(translated "${option}")
			endif()

		elseif(option MATCHES "^-O[0g]$")
			set(translated /Od)

		elseif(option MATCHES "^-O[1s]$")
			set(translated /O1)

		elseif(option MATCHES "^-O[23]$")
			set(translated /O2)

		elseif(option STREQUAL "-Wall")
			set(translated /W4) # -Wall is every warning there is for cl.exe, and -Weverything for clang-cl

		elseif(option STREQUAL "-Werror")
			set(translated /WX)

		elseif(option STREQUAL "-Wno-error")
			set(translated /WX-)

		elseif(option STREQUAL "-w")
			set(translated /w)

		elseif(option STREQUAL "-fsanitize=address")
			set(translated /fsanitize=address)

		elseif(option MATCHES "^-(Wextra|g[0-9]?|fPIC)$")
			# part of /W4, set by CMAKE_MSVC_DEBUG_INFORMATION_FORMAT, always the case

		elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
			if(option MATCHES "^-[WQ]")
				set(translated "${option}")
			elseif(option MATCHES "^-[fm]")
				set(translated "/clang:${option}")
			endif()

		elseif(option STREQUAL "-fno-rtti")
			set(translated /GR-)

		# With /WX every warning of cl.exe is an error, so -Wno-error=<name> turns it off as well
		elseif(option MATCHES "^-Wno-(error=)?(.+)$")
			if(PX4_MSVC_WARNINGS MATCHES "(^|;)${CMAKE_MATCH_2}:([0-9,]+)")
				string(REPLACE "," ";/wd" translated "/wd${CMAKE_MATCH_2}")
			endif()
		endif()

		if(option MATCHES "^-" AND NOT is_forced_include)
			string(COMPARE EQUAL "${translated}" "" is_dropped)
		endif()

		if(NOT "${before}${translated}${after}" STREQUAL "")
			list(APPEND result "${before}${translated}${after}")
		endif()
	endforeach()

	set(${out_var} "${result}" PARENT_SCOPE)
endfunction()

# px4_msvc_translate_targets(<directory>): all targets of the directory and of those below it
function(px4_msvc_translate_targets directory)
	get_property(targets DIRECTORY ${directory} PROPERTY BUILDSYSTEM_TARGETS)

	foreach(target IN LISTS targets)
		foreach(property COMPILE_OPTIONS INTERFACE_COMPILE_OPTIONS)
			get_property(options TARGET ${target} PROPERTY ${property})

			if(options)
				px4_msvc_translate_options(options ${options})
				set_property(TARGET ${target} PROPERTY ${property} "${options}")
			endif()
		endforeach()

		get_property(type TARGET ${target} PROPERTY TYPE)

		if(type MATCHES "^(INTERFACE_LIBRARY|UTILITY)$")
			continue()
		endif()

		# GCC and Clang accept the designated initializers of C++20 in C++17, cl.exe doesn't
		if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
			set_property(TARGET ${target} PROPERTY CXX_STANDARD 20)
		endif()

		# options of single source files
		get_property(sources TARGET ${target} PROPERTY SOURCES)
		get_property(source_dir TARGET ${target} PROPERTY SOURCE_DIR)
		get_property(binary_dir TARGET ${target} PROPERTY BINARY_DIR)

		foreach(source IN LISTS sources)
			if(source MATCHES "^\\$<")
				continue()
			endif()

			if(NOT IS_ABSOLUTE "${source}")
				if(EXISTS "${source_dir}/${source}")
					set(source "${source_dir}/${source}")
				else()
					set(source "${binary_dir}/${source}") # a generated file
				endif()
			endif()

			foreach(property COMPILE_OPTIONS COMPILE_FLAGS)
				get_source_file_property(options ${source} TARGET_DIRECTORY ${target} ${property})

				if(options)
					separate_arguments(options)
					px4_msvc_translate_options(options ${options})

					if(property STREQUAL "COMPILE_FLAGS")
						string(REPLACE ";" " " options "${options}")
					endif()

					set_source_files_properties(${source} TARGET_DIRECTORY ${target}
						PROPERTIES ${property} "${options}")
				endif()
			endforeach()
		endforeach()
	endforeach()

	get_property(subdirectories DIRECTORY ${directory} PROPERTY SUBDIRECTORIES)

	foreach(subdirectory IN LISTS subdirectories)
		px4_msvc_translate_targets(${subdirectory})
	endforeach()
endfunction()
