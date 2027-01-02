############################################################################
#
# Copyright (c) 2022 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

if(${CMAKE_VERSION} VERSION_LESS_EQUAL "3.15")
	message(WARNING "skipping uxrce_dds_client, Micro-XRCE-DDS-Client needs to be fixed to work with CMAKE_VERSION ${CMAKE_VERSION}")

else()
	if(CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3)
		message(WARNING "Using Micro-XRCE-DDS-Client v3 for uxrce_dds_client module")
		set(microxrceddsclient_src_dir   ${CMAKE_CURRENT_SOURCE_DIR}/Micro-XRCE-DDS-Client-v3)
	else()
		set(microxrceddsclient_src_dir   ${CMAKE_CURRENT_SOURCE_DIR}/Micro-XRCE-DDS-Client)
	endif()
	set(microxrceddsclient_build_dir ${CMAKE_CURRENT_BINARY_DIR})

	# Upper bound for the UDP receive buffer
	if(CONFIG_NET_ETH_PKTSIZE)
		set(microxrceddsclient_udp_mtu_arg -DUCLIENT_UDP_TRANSPORT_MTU:STRING=${CONFIG_NET_ETH_PKTSIZE})
	endif()

	px4_add_git_submodule(TARGET git_micro_xrce_dds_client PATH "${microxrceddsclient_src_dir}")

	# If a toolchain file is given, explicitly define its path when building the Micro-XRCE-DDS-CLient
	if(CMAKE_TOOLCHAIN_FILE MATCHES "cmake$")
		set(microxrceddsclient_toolchain ${CMAKE_TOOLCHAIN_FILE})
	elseif(CMAKE_TOOLCHAIN_FILE)
		set(microxrceddsclient_toolchain ${PX4_SOURCE_DIR}/platforms/${PX4_PLATFORM}/cmake/${CMAKE_TOOLCHAIN_FILE}.cmake)
	endif()

	# For a phone: the client has a nested project of its own, and only a toolchain file gets to that one
	if(ANDROID OR IOS)
		set(phone_settings "")
		foreach(variable ANDROID_ABI ANDROID_PLATFORM CMAKE_OSX_SYSROOT CMAKE_OSX_ARCHITECTURES CMAKE_OSX_DEPLOYMENT_TARGET)
			string(APPEND phone_settings "set(${variable} \"${${variable}}\")\n")
		endforeach()
		if(ANDROID)
			string(APPEND phone_settings "include(\"${CMAKE_TOOLCHAIN_FILE}\")\n")
		else()
			string(APPEND phone_settings "set(CMAKE_SYSTEM_NAME iOS)\n")
		endif()
		set(microxrceddsclient_toolchain ${CMAKE_CURRENT_BINARY_DIR}/phone.cmake)
		file(WRITE ${microxrceddsclient_toolchain} "${phone_settings}set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)\n")
	endif()

	# Include NuttX headers
	get_property(include_dirs DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY INCLUDE_DIRECTORIES)
	set(c_flags_with_includes "${CMAKE_C_FLAGS}")
	set(cxx_flags_with_includes "${CMAKE_CXX_FLAGS}")
	# Two levels of quotes: ExternalProject_Add() writes the flags into a CMake string without escaping them
	foreach(dir ${include_dirs})
		set(c_flags_with_includes "${c_flags_with_includes} -I\\\"${dir}\\\"")
		set(cxx_flags_with_includes "${cxx_flags_with_includes} -I\\\"${dir}\\\"")
	endforeach()

	set(lib_dir ${CMAKE_INSTALL_LIBDIR})
	if("${lib_dir}" STREQUAL "")
		set(lib_dir "lib")
	endif()

	if(PX4_PLATFORM STREQUAL "nuttx")
		set(c_flags_with_includes "${c_flags_with_includes} -Wno-cast-align -D__PX4_NUTTX")
	endif()

	# Match UXRCE_DDS_CLIENT_UDP in uxrce_dds_client.h: NuttX targets without Ethernet have no UDP transport
	if(PX4_PLATFORM STREQUAL "nuttx" AND NOT CONFIG_NET_ETHERNET)
		set(uclient_profile_udp OFF)
	else()
		set(uclient_profile_udp ON)
	endif()

	set(microxrceddsclient_library ${CMAKE_CURRENT_BINARY_DIR}/${lib_dir}/${CMAKE_STATIC_LIBRARY_PREFIX}microxrcedds_client${CMAKE_STATIC_LIBRARY_SUFFIX})
	set(microcdr_library ${CMAKE_CURRENT_BINARY_DIR}/${lib_dir}/${CMAKE_STATIC_LIBRARY_PREFIX}microcdr${CMAKE_STATIC_LIBRARY_SUFFIX})

	set(microxrceddsclient_windows_args)
	if(WIN32)
		px4_windows_nested_project(microxrceddsclient_windows_args c_flags_with_includes cxx_flags_with_includes)
	endif()

	include(ExternalProject)
	ExternalProject_Add(
		libmicroxrceddsclient_project
		PREFIX      ${microxrceddsclient_build_dir}
		SOURCE_DIR  ${microxrceddsclient_src_dir}
		INSTALL_DIR ${CMAKE_CURRENT_BINARY_DIR}
		${microxrceddsclient_windows_args}
		CMAKE_CACHE_ARGS
			-DCMAKE_CXX_COMPILER:FILEPATH=${CMAKE_CXX_COMPILER}
			-DCMAKE_C_COMPILER:FILEPATH=${CMAKE_C_COMPILER}
			-DCMAKE_BUILD_TYPE:STRING=${CMAKE_BUILD_TYPE}
			-DCMAKE_C_FLAGS:STRING=${c_flags_with_includes}
			-DCMAKE_CXX_FLAGS:STRING=${cxx_flags_with_includes}
			-DCMAKE_EXE_LINKER_FLAGS:STRING=${CMAKE_EXE_LINKER_FLAGS}
			-DUCLIENT_PIC:BOOL=OFF
			-DUCLIENT_PROFILE_TCP:BOOL=OFF
			-DUCLIENT_PROFILE_UDP:BOOL=${uclient_profile_udp}
			${microxrceddsclient_udp_mtu_arg}
			-DUCLIENT_PROFILE_SERIAL:BOOL=ON
			-DUCLIENT_PROFILE_DISCOVERY:BOOL=OFF
			-DUCLIENT_PROFILE_CUSTOM_TRANSPORT:BOOL=OFF
			-DUCLIENT_PROFILE_MULTITHREAD:BOOL=OFF
			-DUCLIENT_PROFILE_SHARED_MEMORY:BOOL=OFF
			-DUCLIENT_PLATFORM_POSIX:BOOL=ON
			-DUCLIENT_BUILD_MICROCDR:BOOL=ON
			-DCMAKE_INSTALL_PREFIX:PATH=${CMAKE_CURRENT_BINARY_DIR}
			-DCMAKE_PREFIX_PATH:PATH=${CMAKE_CURRENT_BINARY_DIR}
			-DCMAKE_TOOLCHAIN_FILE:STRING=${microxrceddsclient_toolchain}
		BUILD_BYPRODUCTS ${microxrceddsclient_library}
		BUILD_BYPRODUCTS ${microcdr_library}
		DEPENDS prebuild_targets git_micro_xrce_dds_client
		LOG_CONFIGURE true
		LOG_BUILD true
		LOG_INSTALL true
		LOG_OUTPUT_ON_FAILURE true
	)

	add_library(libmicroxrceddsclient STATIC IMPORTED GLOBAL)
	set_target_properties(libmicroxrceddsclient
		PROPERTIES IMPORTED_LOCATION ${microxrceddsclient_library}
	)

	add_library(libmicrocdr STATIC IMPORTED GLOBAL)
	set_target_properties(libmicrocdr
		PROPERTIES IMPORTED_LOCATION ${microcdr_library}
	)

	add_library(microxrceddsclient INTERFACE)
	add_dependencies(microxrceddsclient libmicroxrceddsclient)
	add_dependencies(microxrceddsclient libmicrocdr)
	add_dependencies(microxrceddsclient libmicroxrceddsclient_project)
	target_include_directories(microxrceddsclient INTERFACE ${microxrceddsclient_build_dir}/include)


	# PX4's topics, then those of out-of-tree messages listed in $EXTERNAL_MODULES_LOCATION/msg/dds_topics.yaml
	include(px4_dds_topics)
	px4_get_dds_topics_files(
		BASE_FILE ${CMAKE_CURRENT_SOURCE_DIR}/dds_topics.yaml
		FILES dds_topics_files
		ARGS dds_topics_args
	)

	add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/dds_topics.h
		COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/generate_dds_topics.py
			--client-outdir ${CMAKE_CURRENT_BINARY_DIR}
			${dds_topics_args}
			--template_file ${CMAKE_CURRENT_SOURCE_DIR}/dds_topics.h.em
		DEPENDS
			${CMAKE_CURRENT_SOURCE_DIR}/generate_dds_topics.py
			${dds_topics_files}
			${CMAKE_CURRENT_SOURCE_DIR}/dds_topics.h.em
		COMMENT "Generating XRCE-DDS topic bridge"
	)
	add_custom_target(topic_bridge_files DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/dds_topics.h)

	px4_add_module(
		MODULE modules__uxrce_dds_client
		MAIN uxrce_dds_client
		STACK_MAIN 9000
		INCLUDES
			${CMAKE_CURRENT_SOURCE_DIR}
		SRCS
			uxrce_dds_client.cpp
			uxrce_dds_client.h
			vehicle_command_srv.cpp
			vehicle_command_srv.h
			srv_base.cpp
			srv_base.h
		DEPENDS
			git_micro_xrce_dds_client
			libmicroxrceddsclient_project
			microxrceddsclient
			libmicroxrceddsclient
			libmicrocdr
			timesync
			topic_bridge_files
			uorb_ucdr_headers
		MODULE_CONFIG
			module.yaml
		)
endif()
