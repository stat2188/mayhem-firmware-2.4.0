# Copyright 2016 Jared Boone <jared@sharebrained.com>
#
# This file is part of PortaPack.
#
# This program is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2, or (at your option)
# any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program; see the file COPYING.  If not, write to
# the Free Software Foundation, Inc., 51 Franklin Street,
# Boston, MA 02110-1301, USA.
#

cmake_minimum_required(VERSION 3.16)
cmake_policy(SET CMP0005 NEW)

set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_LIST_DIR}/firmware/toolchain-arm-cortex-m.cmake)

set(CMAKE_COLOR_MAKEFILE ON)

add_compile_options(-fdiagnostics-color=always)

#Flash size related options
#This is the size of the flash memory we SUPPORT. Don't worry, the internl flash app has harder limits based on device type.
if(NOT DEFINED FLASH_MB_SIZE)
    if(BOARD STREQUAL "PRALINE")
        set(FLASH_MB_SIZE 4) # PRALINE has 4MB flash
    else()
        set(FLASH_MB_SIZE 2) # Default to 2MB if not provided. For PortaRf this should be 2MB passed to cmake with -DFLASH_MB_SIZE=2
    endif()
endif()
message("Configuring for FLASH_MB_SIZE=${FLASH_MB_SIZE}MB")
#This is the flash memory size we build. This can be less, so the FW size will be less, so can be flashed with older utils.
if(NOT DEFINED FLASH_MB_LIMIT_SIZE)
	if(BOARD STREQUAL "PRALINE")
		set(FLASH_MB_LIMIT_SIZE 3.5) #PRALINE 4 MB = 3.5 firmware + 0.5 MB fpga bitstream.
	else()
	    set(FLASH_MB_LIMIT_SIZE 1) #TODO: should be ${FLASH_MB_SIZE} remove once we got a stable build for all devices we support with bigger than 1 mb flash
		endif()
endif()
message("Configuring for FLASH_MB_LIMIT_SIZE=${FLASH_MB_LIMIT_SIZE}MB")

if(FLASH_MB_SIZE LESS FLASH_MB_LIMIT_SIZE)
    message(FATAL_ERROR "Error: The supported flash size is lower than the generated flash file. Build halted.")
endif()

math(EXPR FLASH_BYTES_SIZE "${FLASH_MB_SIZE} * 1024 * 1024")
if(BOARD STREQUAL "PRALINE")
	math(EXPR FLASH_BYTES_LIMIT_SIZE "3584 * 1024") #4 MB = 3.5 firmware + 0.5 MB fpga bitstream.
else()
    math(EXPR FLASH_BYTES_LIMIT_SIZE "${FLASH_MB_LIMIT_SIZE} * 1024 * 1024")
endif()

option(USE_CCACHE "Enable ccache, please keep an eye on this because sometimes it's not quite stable and generated unusable binary" OFF)

project(portapack-h1)

set(EXPECTED_GCC_VERSION "9.2.1")

set(TREE_SALT "")
set(VERSION "$ENV{VERSION_STRING}")
if ("${VERSION}" STREQUAL "")
	execute_process(
		COMMAND git log -n 1 --format=%h
		WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
		RESULT_VARIABLE GIT_VERSION_FOUND
		ERROR_QUIET
		OUTPUT_VARIABLE GIT_VERSION
		OUTPUT_STRIP_TRAILING_WHITESPACE
	)
	if (GIT_VERSION_FOUND)
		set(VERSION "unknown")
	else (GIT_VERSION_FOUND)
		set(VERSION "${GIT_VERSION}")

		# Salt VERSION_MD5 with the working-tree state (staged, unstaged and
		# untracked files). External .ppma images embed ABSOLUTE addresses of
		# core symbols (NavigationView::appList, the create_view<T> thunks, ...)
		# and the loader rejects a stale image only when VERSION_MD5 differs
		# from the app_version the image was compiled with
		# (ui_external_items_menu_loader.cpp). The plain git short hash does
		# NOT change until commit, so two builds of the same commit with
		# different source edits used to share VERSION_MD5: a stale SD-card
		# image then passed the version filter and jumped into shifted core
		# addresses (hardfault or, worse, silent garbage). With this salt any
		# source edit invalidates previously exported images until they are
		# re-copied to the SD card. A clean tree hashes to the empty salt, so
		# committed builds keep a byte-identical VERSION_MD5 to builds made
		# before this change (released SD content still matches). Submodule
		# *content* dirt (build artifacts) is ignored; a submodule pointer
		# change still salts, because it can change code generation.
		execute_process(
			COMMAND git diff HEAD
			WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
			RESULT_VARIABLE GIT_DIFF_RESULT
			ERROR_QUIET
			OUTPUT_VARIABLE GIT_DIFF_TEXT
		)
		execute_process(
			COMMAND git status --porcelain --ignore-submodules=dirty
			WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
			RESULT_VARIABLE GIT_STATUS_RESULT
			ERROR_QUIET
			OUTPUT_VARIABLE GIT_STATUS_TEXT
		)
		if (GIT_DIFF_RESULT EQUAL 0 AND GIT_STATUS_RESULT EQUAL 0 AND NOT "${GIT_DIFF_TEXT}${GIT_STATUS_TEXT}" STREQUAL "")
			string(MD5 TREE_SALT_FULL "${GIT_DIFF_TEXT}${GIT_STATUS_TEXT}")
			string(SUBSTRING "${TREE_SALT_FULL}" 0 8 TREE_SALT)
			set(TREE_SALT "-${TREE_SALT}")
		endif()
	endif (GIT_VERSION_FOUND)

	set(VERSION_NOHASH "dev")
else()
	set(VERSION_NOHASH "${VERSION}")
endif()

# Pure-CMake MD5 instead of `bash -c "echo ... | md5sum | head -c 8"`.
# On Windows the bare name `bash` resolves to C:\Windows\System32\bash.exe
# (WSL), not Git Bash, and its error output ended up inside VERSION_MD5.
string(MD5 VERSION_MD5_FULL "${VERSION}${TREE_SALT}")
string(SUBSTRING "${VERSION_MD5_FULL}" 0 8 VERSION_MD5)
set(VERSION_MD5 "0x${VERSION_MD5}")

message("Building version: ${VERSION} MD5: ${VERSION_MD5}")

set(LICENSE_PATH ${CMAKE_CURRENT_LIST_DIR}/LICENSE)
set(HARDWARE_PATH ${CMAKE_CURRENT_LIST_DIR}/hardware)

add_subdirectory(hackrf/firmware)

set(HACKRF_FIRMWARE_DFU_FILENAME hackrf_usb.dfu)
set(HACKRF_FIRMWARE_BIN_FILENAME hackrf_usb_ram.bin)
set(HACKRF_FIRMWARE_FILENAME hackrf_usb.bin)
set(HACKRF_CPLD_XSVF_FILENAME default.xsvf)

set(HACKRF_PATH ${CMAKE_CURRENT_LIST_DIR}/hackrf)
set(HACKRF_CPLD_TOOL ${HACKRF_PATH}/firmware/tools/cpld_bitstream.py)
set(HACKRF_CPLD_XSVF_PATH ${HACKRF_PATH}/firmware/cpld/sgpio_if/${HACKRF_CPLD_XSVF_FILENAME})

set(HACKRF_FIRMWARE_DFU_IMAGE ${hackrf_usb_BINARY_DIR}/${HACKRF_FIRMWARE_DFU_FILENAME})
set(HACKRF_FIRMWARE_BIN_IMAGE ${hackrf_usb_BINARY_DIR}/${HACKRF_FIRMWARE_BIN_FILENAME})

# this seems causing some issues (ref. in discord discussions), but it sometimes do helps, so you have your choice to use. it's default disabled,  unless you use such command:
# cmake -DUSE_CCACHE=ON ..
# `make` or `make -j` or `make -j10` etc
# the default behavior `cmake ..` isn't changed (aka don't use ccache)
message(STATUS "-------v ccache info--------")
if(USE_CCACHE)
	find_program(CCACHE_FOUND ccache)
	if(CCACHE_FOUND)
		set(CMAKE_CXX_COMPILER_LAUNCHER ${CCACHE_FOUND})
		set(CMAKE_C_COMPILER_LAUNCHER ${CCACHE_FOUND})
		message(STATUS "Using ccache, please keep an eye on this because sometimes it's not quite stable and generated unusable binary.\n-- use `cmake -DUSE_CCACHE=OFF ..` (pure cmake) or `cmake -G Ninja -DUSE_CCACHE=OFF .. ` (cmake with Ninja) to turn off ccache")
	else()
		message(WARNING "ccache is enabled but not found on the system.")
	endif()
else()
	message(STATUS "Not using ccache, use `cmake -DUSE_CCACHE=ON ..` (pure cmake) or `cmake -G Ninja -DUSE_CCACHE=ON ..` (cmake with Ninja) to turn on ccache")
endif()
message(STATUS "-------^ ccache info--------")

enable_testing()
add_subdirectory(firmware)
