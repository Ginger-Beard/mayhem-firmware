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

#ifndef __SIGDET_ROWBUF_HPP__
#define __SIGDET_ROWBUF_HPP__

#include <cstddef>

namespace ui::external_app::signature_detect {

/* One buffer for the log's and the USB's row builders (UI thread only).
 * Each builder used to keep its row (160-512 bytes) in its own frame, and
 * those frames sat at the bottom of the UI stack's deepest paths (a dwell's
 * end, the tracker's event, a report, the row, log_line, then FatFs
 * allocating a cluster): 39 words were left at the hand-off returns.
 *
 * Rules for a builder that takes it: it fills the row and hands it to
 * log_line / usb_line, and between taking it and its last use it calls
 * nothing that builds another row (no builder calls another one: a function
 * that writes several rows, e.g. stop_row, calls builders one after the
 * other and holds no row itself). log_line, usb_line, row_begin,
 * put_pos_src and what they call never take it. The row keeps its old size
 * (row_buf<N>() is a char[N]), so a row cut at its end is cut and counted
 * (";cut", log_line<N>) as before. A builder that needs a second array
 * beside its row (the JSON fields it copies into the row) takes it from the
 * part after the row (At: its offset). */
constexpr size_t kRowBufLen = 544; /* report_other: a row of 320 and its fields (220) */
extern char g_row_buf[kRowBufLen];

template <size_t N, size_t At = 0>
inline char (&row_buf())[N] {
    static_assert(At % 4 == 0 && At + N <= kRowBufLen, "row_buf: past the shared row buffer");
    return *reinterpret_cast<char(*)[N]>(g_row_buf + At);
}

} /* namespace ui::external_app::signature_detect */

#endif /*__SIGDET_ROWBUF_HPP__*/
