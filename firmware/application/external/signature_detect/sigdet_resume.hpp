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

/* Keeping Signature Detect's session across a pivot to another app ("open
 * in app", Listen, Capture): the state file /SIGDET/RESUME.BIN.
 *
 * Signature Detect cannot stay alive under another app (M0 heap; both
 * register the same message handlers) and the M4 RAM it keeps its tables in
 * is overwritten by every stock baseband image, so on the way out it writes
 * what the next instance needs, and the instance that the way back opens
 * reads it: the detection list (live entries and ghosts, Remote ID records),
 * the screen that was open (list cursor, Detection view, Fox Hunt target),
 * the log session (the same file goes on) and the survey / rule tables of
 * the lent RAM (BLE and energy survey, NB hit counts, Z-Wave networks, FSK
 * rules seen).
 *
 * Layout (one build: raw structs, little endian, as the compiler lays them
 * out; a file is only ever read by the build that wrote it):
 *   ResumeHeader
 *   n_live + n_ghost Entity, each followed by its RidRecord when
 *     ResumeHeader::rec has its bit
 *   survey_bytes of the lent RAM tables (SigMemory from nb_last on)
 *   extra_bytes of the app's own tables (the verification parks' VfyTable)
 *   uint32_t CRC-32 (IEEE, reflected) of everything before it
 * At most kResumeMaxBytes. Valid only when every check holds (resume_verify):
 * magic, version, the struct sizes, the firmware build (fw_hash), the token
 * the way back carries (a file from an earlier pivot whose way back never ran
 * is not this one), the class (name, and the class file's CRC once loaded),
 * counts within the table, the exact file size, the CRC, and the age
 * (kResumeMaxAgeS; a clock that went backwards is a reboot).
 *
 * Integer only, no UI or ChibiOS dependency (host tested: rf_test
 * dd_resume_test). I/O through a Sink (bool write(const void*, size_t)) and a
 * Source (bool read(void*, size_t): all bytes or false). */

#ifndef __SIGDET_RESUME_HPP__
#define __SIGDET_RESUME_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_model.hpp"
#include "sigdet_track.hpp"

namespace ui::external_app::signature_detect {

constexpr uint16_t kResumeVersion = 3;
constexpr uint32_t kResumeMaxBytes = 16384;
/* A pivot older than this is history, not the picture of a moment ago: not
 * restored (a fresh session). */
constexpr uint32_t kResumeMaxAgeS = 2 * 3600;
constexpr char kResumeMagic[4] = {'S', 'D', 'R', 'S'};

/* What was open when the app went. */
enum ResumeScreen : uint8_t {
    RS_LIST = 0,
    RS_DETAIL = 1,
    RS_FOX = 2,
};

/* ResumeHeader::flags */
enum : uint8_t {
    RF_LOG = 0x01,    /* the log was open: the same file goes on */
    RF_SURVEY = 0x02, /* the lent RAM tables follow the entities */
    RF_GAIN = 0x04,   /* a class's GAIN line was in force: gain[] are the gains then (its values, or a change by hand within the class) */
    RF_EXTRA = 0x08,  /* the app's own tables follow the lent RAM tables (extra_bytes) */
};

struct ResumeHeader {
    char magic[4]{};
    uint16_t version{};
    uint16_t header_bytes{};
    uint16_t entity_bytes{}, rid_bytes{}, target_bytes{}, name_bytes{};
    uint32_t fw_hash{};   /* the firmware build that wrote it */
    uint32_t token{};     /* the way back carries the same number */
    uint32_t saved_ms{};  /* ms since boot when it was written */
    uint32_t saved_s{};   /* s since boot (the Tracker's time base) */
    uint32_t class_crc{}; /* CRC-32 of the class file as loaded, 0: the built-in Drones class */
    uint32_t survey_bytes{};
    uint32_t extra_bytes{};
    uint32_t next_key{}; /* the Tracker's next key: new entries never take a restored one's */
    uint32_t list_key{}; /* the list's cursor */
    uint32_t view_key{}; /* the Detection view's entry (RS_DETAIL) */
    uint32_t evictions{}, requeues{};
    uint32_t log_rows{}, log_lost{}, log_errs{};
    uint16_t rec{}; /* bit i: entity i is followed by its RidRecord */
    uint8_t n_live{}, n_ghost{};
    uint8_t screen{}; /* ResumeScreen */
    uint8_t app{};    /* sigdet::OpenApp it went to (the RESUME row) */
    uint8_t flags{};
    uint8_t log_part{};
    uint8_t gain[3]{}; /* lna, vga, amp with RF_GAIN */
    uint8_t gain_pad{};
    char cls[16]{};      /* the class name (kSigNameLen) */
    char log_name[36]{}; /* LOGS/SIGDET_....CSV */
    TrackTarget fox{};   /* the Fox Hunt target (RS_FOX) */
};

enum ResumeStatus : uint8_t {
    RES_OK,
    RES_NO_FILE,
    RES_SIZE, /* too small, too large, or not the size the header gives */
    RES_MAGIC,
    RES_VERSION,
    RES_LAYOUT,   /* struct sizes of another build */
    RES_FIRMWARE, /* another firmware build */
    RES_TOKEN,    /* not the pivot this way back belongs to */
    RES_STALE,    /* older than kResumeMaxAgeS, or from before a reboot */
    RES_CLASS,    /* another class, or the class file changed */
    RES_COUNTS,
    RES_CRC,
    RES_ENTRY, /* an entity or record that does not hold together */
    RES_IO,    /* a read failed */
};

inline const char* resume_status_name(uint8_t s) {
    static constexpr const char* kNames[] = {"ok", "no_file", "size", "magic", "version", "layout", "firmware",
                                             "token", "stale", "class", "counts", "crc", "entry", "io"};
    return s < sizeof(kNames) / sizeof(kNames[0]) ? kNames[s] : "?";
}

/* CRC-32 (IEEE 802.3, reflected, as zlib's crc32()): crc = crc32_update(0, ..). */
inline uint32_t crc32_update(uint32_t crc, const void* data, size_t n) {
    static constexpr uint32_t kNib[16] = {0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4,
                                          0x4DB26158, 0x5005713C, 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
                                          0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C};
    const uint8_t* p = static_cast<const uint8_t*>(data);
    crc = ~crc;
    for (size_t i = 0; i < n; i++) {
        crc ^= p[i];
        crc = (crc >> 4) ^ kNib[crc & 15];
        crc = (crc >> 4) ^ kNib[crc & 15];
    }
    return ~crc;
}

/* What the reading instance expects. */
struct ResumeExpect {
    uint32_t fw_hash;
    uint32_t token;
    uint32_t now_s;
    const char* cls;         /* the class in force (by name) */
    uint32_t survey_bytes;   /* the size of the lent RAM tables in this build */
    uint32_t extra_bytes{0}; /* ... and of the app's own tables (0: none expected) */
};

/* The size a file with this header must have. */
inline uint64_t resume_file_bytes(const ResumeHeader& h) {
    uint32_t recs = 0;
    for (size_t i = 0; i < 16; i++) recs += (h.rec >> i) & 1u;
    return sizeof(ResumeHeader) + static_cast<uint64_t>(h.n_live + h.n_ghost) * sizeof(Entity) + recs * static_cast<uint64_t>(sizeof(RidRecord)) +
           ((h.flags & RF_SURVEY) ? h.survey_bytes : 0) + ((h.flags & RF_EXTRA) ? h.extra_bytes : 0) + sizeof(uint32_t);
}

inline bool resume_str_ok(const char* s, size_t cap) {
    return memchr(s, 0, cap) != nullptr;
}

/* Header checks that need no other part of the file (the CRC is checked by
 * resume_verify). The class file's CRC is checked once it is loaded. */
inline ResumeStatus resume_check_header(const ResumeHeader& h, const ResumeExpect& x, uint64_t file_bytes) {
    if (file_bytes < sizeof(ResumeHeader) + sizeof(uint32_t) || file_bytes > kResumeMaxBytes) return RES_SIZE;
    if (memcmp(h.magic, kResumeMagic, sizeof(kResumeMagic)) != 0) return RES_MAGIC;
    if (h.version != kResumeVersion) return RES_VERSION;
    if (h.header_bytes != sizeof(ResumeHeader) || h.entity_bytes != sizeof(Entity) || h.rid_bytes != sizeof(RidRecord) ||
        h.target_bytes != sizeof(TrackTarget) || h.name_bytes != sizeof(h.cls))
        return RES_LAYOUT;
    if (h.fw_hash != x.fw_hash) return RES_FIRMWARE;
    if (h.token != x.token) return RES_TOKEN;
    if (h.saved_s > x.now_s || x.now_s - h.saved_s > kResumeMaxAgeS) return RES_STALE;
    if (!resume_str_ok(h.cls, sizeof(h.cls)) || !x.cls || strcmp(h.cls, x.cls) != 0) return RES_CLASS;
    if (h.n_live > Tracker::kMaxEntities || h.n_live + h.n_ghost > Tracker::kSlots || h.screen > RS_FOX ||
        (h.rec >> (h.n_live + h.n_ghost)) != 0 || !resume_str_ok(h.log_name, sizeof(h.log_name)) ||
        ((h.flags & RF_SURVEY) && h.survey_bytes != x.survey_bytes) || ((h.flags & RF_EXTRA) && h.extra_bytes != x.extra_bytes))
        return RES_COUNTS;
    if (resume_file_bytes(h) != file_bytes) return RES_SIZE;
    return RES_OK;
}

/* One entity as read: what restore() needs to hold beyond the Tracker's own
 * checks. */
inline bool resume_entity_ok(const Entity& e, const ResumeHeader& h) {
    if (e.id == Entity::invalid_key || static_cast<uint8_t>(e.kind) > static_cast<uint8_t>(Kind::Scan)) return false;
    if (!resume_str_ok(e.label, sizeof(e.label)) || !resume_str_ok(e.cls, sizeof(e.cls))) return false;
    if (e.first_s > e.last_s || e.last_s > h.saved_s) return false;
    return true;
}

inline bool resume_rid_ok(const RidRecord& r) {
    return (r.binary_id || resume_str_ok(r.uas_id, sizeof(r.uas_id))) && resume_str_ok(r.self_id, sizeof(r.self_id)) &&
           resume_str_ok(r.operator_id, sizeof(r.operator_id));
}

/* Everything that writes goes through this: counted and CRC'd. */
template <class Sink>
struct ResumeOut {
    Sink& sink;
    uint32_t crc{0};
    uint64_t bytes{0};
    bool ok{true};
    bool put(const void* p, size_t n) {
        if (!ok) return false;
        ok = sink.write(p, n);
        crc = crc32_update(crc, p, n);
        bytes += n;
        return ok;
    }
};

/* Writes the file: h as the caller filled it (token, times, class, screen,
 * keys, log, fox); counts, rec, sizes and next_key from the tracker. survey:
 * the lent RAM tables (nullptr / 0: none). False: a write failed (the caller
 * deletes what was written). */
template <class Sink>
bool resume_write(Sink& sink, ResumeHeader& h, const Tracker& t, const void* survey, uint32_t survey_bytes, const void* extra = nullptr, uint32_t extra_bytes = 0) {
    memcpy(h.magic, kResumeMagic, sizeof(kResumeMagic));
    h.version = kResumeVersion;
    h.header_bytes = sizeof(ResumeHeader);
    h.entity_bytes = sizeof(Entity);
    h.rid_bytes = sizeof(RidRecord);
    h.target_bytes = sizeof(TrackTarget);
    h.name_bytes = sizeof(h.cls);
    h.n_live = static_cast<uint8_t>(t.size());
    h.n_ghost = static_cast<uint8_t>(t.ghosts());
    h.rec = 0;
    size_t i = 0;
    for (const Entity* e = t.all_begin(); e != t.all_end(); e++, i++)
        if (e->rid) h.rec |= static_cast<uint16_t>(1u << i);
    h.next_key = t.next_key();
    h.evictions = t.evictions();
    h.requeues = t.requeues();
    h.survey_bytes = survey ? survey_bytes : 0;
    if (survey && survey_bytes)
        h.flags |= RF_SURVEY;
    else
        h.flags &= static_cast<uint8_t>(~RF_SURVEY);
    h.extra_bytes = extra ? extra_bytes : 0;
    if (extra && extra_bytes)
        h.flags |= RF_EXTRA;
    else
        h.flags &= static_cast<uint8_t>(~RF_EXTRA);
    ResumeOut<Sink> out{sink};
    out.put(&h, sizeof(h));
    for (const Entity* e = t.all_begin(); e != t.all_end(); e++) {
        out.put(e, sizeof(Entity));
        if (e->rid) out.put(e->rid, sizeof(RidRecord));
    }
    if (h.flags & RF_SURVEY) out.put(survey, survey_bytes);
    if (h.flags & RF_EXTRA) out.put(extra, extra_bytes);
    const uint32_t crc = out.crc;
    out.put(&crc, sizeof(crc));
    return out.ok;
}

/* Pass 1: reads the header into h and checks it, then streams the rest
 * through the CRC. Nothing is applied. */
template <class Source>
ResumeStatus resume_verify(Source& src, ResumeHeader& h, const ResumeExpect& x, uint64_t file_bytes) {
    if (file_bytes < sizeof(ResumeHeader) + sizeof(uint32_t) || file_bytes > kResumeMaxBytes) return RES_SIZE;
    if (!src.read(&h, sizeof(h))) return RES_IO;
    const ResumeStatus s = resume_check_header(h, x, file_bytes);
    if (s != RES_OK) return s;
    uint32_t crc = crc32_update(0, &h, sizeof(h));
    uint64_t left = file_bytes - sizeof(h) - sizeof(uint32_t);
    uint8_t buf[64];
    while (left) {
        const size_t n = left < sizeof(buf) ? static_cast<size_t>(left) : sizeof(buf);
        if (!src.read(buf, n)) return RES_IO;
        crc = crc32_update(crc, buf, n);
        left -= n;
    }
    uint32_t stored = 0;
    if (!src.read(&stored, sizeof(stored))) return RES_IO;
    return stored == crc ? RES_OK : RES_CRC;
}

/* What pass 2 put back. */
struct ResumeApplied {
    uint8_t live, ghosts, recs;
    uint8_t skipped; /* entries already listed again (heard since the start), or past the table */
    bool survey;
    bool extra;
};

/* Scratch for pass 2 (the caller's: no Entity / RidRecord on the stack). */
struct ResumeScratch {
    Entity e;
    RidRecord r;
};

/* Pass 2, after resume_verify() passed on the same file and the class is
 * loaded (its CRC checked by the caller): the entities into the tracker, the
 * tables into survey (survey_cap bytes). Each entity is checked and
 * restore()d; RF tracks and scan findings only as ghosts (their keys were the
 * old session's: prepare_pivot marked them). The tracker may already hold
 * what was heard since this instance started (the caller reserved the file's
 * keys first, Tracker::reserve_keys): an entry restore() cannot take then
 * (its address listed again, the table full) is skipped, the new one kept.
 * Into an empty tracker every entry must go in. On any failure the tracker
 * is cleared (the caller resets the tables when out.survey is set) and the
 * failure returned. gap_s: seconds the app was away. */
template <class Source>
ResumeStatus resume_apply(Source& src, const ResumeHeader& h, Tracker& t, uint32_t now, uint32_t gap_s, void* survey, uint32_t survey_cap, ResumeScratch& w, ResumeApplied& out, void* extra = nullptr, uint32_t extra_cap = 0) {
    out = ResumeApplied{};
    ResumeHeader skip;
    if (!src.read(&skip, sizeof(skip))) return RES_IO;
    if (memcmp(&skip, &h, sizeof(h)) != 0) return RES_CRC; /* not the file pass 1 read */
    ResumeStatus s = RES_OK;
    const bool merging = t.size() || t.ghosts();
    const size_t n = static_cast<size_t>(h.n_live) + h.n_ghost;
    for (size_t i = 0; i < n && s == RES_OK; i++) {
        const bool has_rec = (h.rec >> i) & 1u;
        if (!src.read(&w.e, sizeof(Entity)) || (has_rec && !src.read(&w.r, sizeof(RidRecord)))) {
            s = RES_IO;
            break;
        }
        bool ghost = i >= h.n_live;
        if (!resume_entity_ok(w.e, h) || (has_rec && !resume_rid_ok(w.r))) {
            s = RES_ENTRY;
            break;
        }
        if (w.e.kind == Kind::Rf || w.e.kind == Kind::Scan) {
            if (!ghost || w.e.mac[0] != Tracker::kPivotMark) {
                s = RES_ENTRY;
                break;
            }
        }
        if (!t.restore(w.e, has_rec ? &w.r : nullptr, ghost, now, gap_s)) {
            if (merging) {
                out.skipped++;
                continue;
            }
            s = RES_ENTRY;
            break;
        }
        if (ghost)
            out.ghosts++;
        else
            out.live++;
        if (has_rec) out.recs++;
    }
    if (s == RES_OK && (h.flags & RF_SURVEY)) {
        if (!survey || survey_cap != h.survey_bytes) {
            s = RES_COUNTS;
        } else {
            out.survey = true; /* written into from here on */
            if (!src.read(survey, h.survey_bytes)) s = RES_IO;
        }
    }
    if (s == RES_OK && (h.flags & RF_EXTRA)) {
        if (!extra || extra_cap != h.extra_bytes) {
            s = RES_COUNTS;
        } else {
            out.extra = true; /* written into from here on */
            if (!src.read(extra, h.extra_bytes)) s = RES_IO;
        }
    }
    if (s != RES_OK) {
        t.clear();
        out.live = out.ghosts = out.recs = 0;
    }
    return s;
}

} /* namespace ui::external_app::signature_detect */

#endif /*__SIGDET_RESUME_HPP__*/
