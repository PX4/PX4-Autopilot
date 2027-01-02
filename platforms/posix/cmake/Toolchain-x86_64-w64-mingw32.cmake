# x86_64-w64-mingw32 toolchain: builds Windows executables on Linux and macOS

set(triple x86_64-w64-mingw32)

set(CMAKE_LIBRARY_ARCHITECTURE ${triple})
set(TOOLCHAIN_PREFIX ${triple})

set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR AMD64)

# Debian and Ubuntu have one GCC per thread model. std::thread needs the one with POSIX threads.
find_program(MINGW_C_COMPILER NAMES ${TOOLCHAIN_PREFIX}-gcc-posix ${TOOLCHAIN_PREFIX}-gcc)
find_program(MINGW_CXX_COMPILER NAMES ${TOOLCHAIN_PREFIX}-g++-posix ${TOOLCHAIN_PREFIX}-g++)
if(NOT MINGW_C_COMPILER OR NOT MINGW_CXX_COMPILER)
	message(FATAL_ERROR "${TOOLCHAIN_PREFIX}-gcc not found. On Ubuntu: sudo apt install g++-mingw-w64-x86-64-posix")
endif()

set(CMAKE_C_COMPILER ${MINGW_C_COMPILER})
set(CMAKE_CXX_COMPILER ${MINGW_CXX_COMPILER})
set(CMAKE_ASM_COMPILER ${MINGW_C_COMPILER})
set(CMAKE_RC_COMPILER ${TOOLCHAIN_PREFIX}-windres)

# compiler tools
find_program(CMAKE_AR ${TOOLCHAIN_PREFIX}-ar)
find_program(CMAKE_RANLIB ${TOOLCHAIN_PREFIX}-ranlib)

# headers and libraries of the target, programs of the host; packages from both, because nested
# projects install theirs in the build directory
set(CMAKE_FIND_ROOT_PATH /usr/${TOOLCHAIN_PREFIX})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
