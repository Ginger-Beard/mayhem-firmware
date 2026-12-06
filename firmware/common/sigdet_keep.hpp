/*
 * Copyright (C) 2026 PortaPack Mayhem contributors
 *
 * This file is part of PortaPack.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#ifndef __SIGDET_KEEP_H__
#define __SIGDET_KEEP_H__

/* The M4 RAM that the Signature Detect family of baseband images lends the
 * app, kept across a switch between those images (HackRF Pro only).
 *
 * The images (PSDT: detection; PSDM: the fox hunt meter) are linked with an
 * M4 RAM shortened by kSize (baseband/CMakeLists.txt, SIGDET_KEEP_SIZE), so
 * their start-up code (.data, .bss, stacks, heap) never touches the top
 * kSize bytes: when the app stops one image and starts the other, what is
 * here stays. Each image reports this block in its stats messages
 * (SignatureDetectStatsMessage::scratch / scratch_size) and never reads or
 * writes it itself, except the spec_an::Sweep that the app places there
 * (the sweep engine writes the sweep's points into it). The app's tables in
 * it (RF engine arrays, signature class, survey, map view) survive the fox
 * hunt view's image switch; the app clears it once, when it first takes it.
 *
 * The same top block is the GPS app's (gps_keep.hpp): two apps never run at
 * once, and each clears its block when it starts. */

/* Only for the images linked with the M4 RAM shortened by the block: the
 * HackRF Pro (LPC4330, 128 KiB bank 1; the LPC4320 has 96 KiB, the block's
 * address would be past its end) and only images that CMake gives
 * SIGDET_KEEP_SIZE (else the block would overlap the image's own .bss,
 * stacks and heap). Anywhere else including this header is an error. */
#if !defined(SIGDET_KEEP_SIZE) || !defined(PORTAPACK_BOARD_PRALINE)
#error "sigdet_keep.hpp: HackRF Pro images linked with SIGDET_KEEP_SIZE only (baseband/CMakeLists.txt)"
#endif

#include <cstdint>
#include <cstddef>

#include "message.hpp"

namespace sigdet_keep {

constexpr uint32_t kSize = SignatureDetectStatsMessage::kScratchSize; /* also SIGDET_KEEP_SIZE in baseband/CMakeLists.txt */
constexpr uint32_t kM4RamSize = 128 * 1024;                           /* the M4's RAM on the LPC4330 (local SRAM bank 1) */
constexpr uintptr_t kBase = 0x10000000u + kM4RamSize - kSize;
static_assert((kBase & 7u) == 0, "the lent RAM must stay 8-byte aligned");
#if defined(PORTAPACK_M4_RAM_SIZE)
static_assert(PORTAPACK_M4_RAM_SIZE == kM4RamSize, "sigdet_keep::kM4RamSize and M4_RAM_SIZE (rules.cmake) disagree");
#endif
static_assert(SIGDET_KEEP_SIZE == kSize, "SIGDET_KEEP_SIZE (CMake) and sigdet_keep::kSize disagree");

inline uint8_t* block() {
    return reinterpret_cast<uint8_t*>(kBase);
}

}  // namespace sigdet_keep

#endif /*__SIGDET_KEEP_H__*/
