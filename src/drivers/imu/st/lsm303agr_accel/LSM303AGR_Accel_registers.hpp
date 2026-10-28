/****************************************************************************
 *
 *   Copyright (c) 2026 Pixon Technologies Corporation. All rights reserved.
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

/**
 * @file LSM303AGR_Accel_registers.hpp
 *
 * ST LSM303AGR accelerometer (CS_XL half) register map and sample conversion.
 *
 * Register values are for ±8 g / 400 Hz / High-Resolution (12-bit) mode, from the
 * datasheet (DocID027765 Rev 11).
 */

#pragma once

#include <cstdint>

// SPI protocol address bits (mirrors the LSM303AGR magnetometer sibling driver)
static constexpr uint8_t DIR_READ       = (1 << 7);
static constexpr uint8_t DIR_WRITE      = (0 << 7);
static constexpr uint8_t ADDR_INCREMENT = (1 << 6);

// Accelerometer registers
static constexpr uint8_t WHO_AM_I_A   = 0x0F;
static constexpr uint8_t CTRL_REG1_A  = 0x20;
static constexpr uint8_t CTRL_REG4_A  = 0x23;
static constexpr uint8_t STATUS_REG_A = 0x27;
static constexpr uint8_t OUT_X_L_A    = 0x28;

// Expected identity + configuration values (±8 g / 400 Hz / HR 12-bit)
static constexpr uint8_t WHOAMI_A_EXPECTED = 0x33;
static constexpr uint8_t CTRL_REG1_A_VALUE = 0x77; // ODR 400 Hz (0b0111) | Zen|Yen|Xen | LPen=0
static constexpr uint8_t CTRL_REG4_A_VALUE = 0xA9; // BDU | FS=±8g (0b10) | HR=1 | SPI_ENABLE=1 (3-wire, mandatory)
static constexpr uint8_t STATUS_A_ZYXDA    = 0x08; // new XYZ data available

// The LSM303AGR accelerometer is 3-wire SPI only (single SDI/O pad; datasheet
// DocID027765 Rev 11 §6.2): reads stay disabled until CTRL_REG4_A bit0 (SPI_ENABLE)
// = 1, which the value above sets. probe() must write CTRL_REG4_A before the first
// WHO_AM_I read (see LSM303AGR_Accel.cpp).

// Sensitivity at ±8 g / HR (12-bit): 3.90 mg/LSB.
static constexpr float LSM303AGR_ACCEL_SENS_8G_HR_MG_PER_LSB = 3.90f;

// The 12-bit HR output spans -2048..+2047 counts (about ±7.99 g at 3.90 mg/LSB).
// The driver declares this as its range so PX4Accelerometer counts samples at the rail as clipping.
static constexpr int16_t LSM303AGR_ACCEL_HR_FULL_SCALE_COUNTS = 2048;

// Assemble a little-endian (low, high) byte pair into the left-justified 16-bit sample.
static inline int16_t lsm303agr_accel_assemble(uint8_t lo, uint8_t hi)
{
	return static_cast<int16_t>(static_cast<uint16_t>(static_cast<uint16_t>(hi) << 8) | lo);
}

// HR mode output is 12-bit, left-justified two's complement -> arithmetic right
// shift by 4. `left_justified` is signed so the shift preserves the sign bit.
static inline int16_t lsm303agr_accel_counts(int16_t left_justified)
{
	return static_cast<int16_t>(left_justified >> 4);
}
