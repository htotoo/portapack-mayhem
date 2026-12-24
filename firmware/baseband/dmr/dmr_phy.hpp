/*
 * Copyright (C) 2026 Belousov Oleg aka R1CBU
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

#ifndef DMR_PHY_HPP
#define DMR_PHY_HPP

#include <cstdint>

namespace dmr {

constexpr unsigned BURST_DIBITS = 132;
constexpr unsigned BURST_BITS = 264;
constexpr unsigned BURST_BYTES = 33;
constexpr unsigned CACH_DIBITS = 12;
constexpr unsigned CACH_BITS = 24;

enum SyncKind : uint8_t {
    SYNC_BS_VOICE = 0,
    SYNC_MS_VOICE = 1,
    SYNC_BS_DATA = 2,
    SYNC_MS_DATA = 3,
    SYNC_KIND_COUNT = 4,
};

struct Burst {
    uint8_t data[CACH_BITS / 8 + BURST_BYTES];  // CACH in front of the burst (repeater only), then the burst
    uint32_t first_sample_index;
    uint8_t timeslot;
    uint8_t sync_kind;
    bool has_sync;

    uint8_t get_bit(unsigned index) const {
        return cach_bit(index + CACH_BITS);
    }

    // CACH bit 4 (TC) is the real timeslot of the burst: 0 = slot 1, 1 = slot 2.
    uint8_t cach_bit(unsigned index) const {
        return (data[index >> 3] >> (7u - (index & 7u))) & 1u;
    }

    void set_dibit(unsigned index, uint8_t dibit) {
        const unsigned shift = 6u - 2u * (index & 3u);
        data[index >> 2] = static_cast<uint8_t>((data[index >> 2] & ~(3u << shift)) | (dibit << shift));
    }
};

class PhyRx {
   public:
    using BurstCallback = void (*)(void* ctx, const Burst& burst);

    void init(BurstCallback cb, void* ctx);
    void reset();
    void process_sample(int16_t i, int16_t q);

   private:
    static constexpr unsigned RING_SIZE = 1024;
    static constexpr unsigned RING_MASK = RING_SIZE - 1;
    static constexpr unsigned RRC_TAPS = 33;
    static constexpr unsigned SYNC_SYMBOLS = 24;
    static constexpr unsigned SAMPLES_PER_SYM = 4;
    static constexpr unsigned SYNC_WINDOW = (SYNC_SYMBOLS - 1) * SAMPLES_PER_SYM + 1;
    static constexpr unsigned SYNC_FIRST_DIBIT = 54;
    static constexpr unsigned TIMESLOT_SAMPLES = 576;
    static constexpr unsigned PENDING_CAP = 4;

    struct SyncFit {
        float offset_hz;
        float gain;
        float score;
    };

    struct PendingBurst {
        bool active;
        uint8_t kind;
        uint8_t timeslot;
        SyncFit fit;
        uint32_t first_symbol_sample;
        uint32_t burst_first_sample;
        uint32_t burst_last_sample;
        float timing_offset;
    };

    struct TimeslotTracker {
        bool active;
        uint32_t anchor_first_sample;
        uint32_t next_first_sample;
        uint8_t next_timeslot;
        uint8_t failures;
        SyncFit fit;
        float timing_offset;
    };

    float ring_at(uint32_t sample_index, float offset) const;
    float sample_burst_eye(uint32_t first, float timing_offset, const SyncFit& fit, Burst& out) const;
    bool fit_sync(uint32_t first_sync_sample, float offset, uint8_t kind, SyncFit& fit) const;
    void detect_sync(uint32_t sample_index);
    void accept_sync(uint8_t kind, const SyncFit& fit, uint32_t first_symbol_sample);
    void refine_sync_timing(PendingBurst& pb);
    void emit_ready_bursts(uint32_t current_sample);
    void emit_tracked_bursts(uint32_t current_sample);

    BurstCallback callback_ = nullptr;
    void* callback_ctx_ = nullptr;

    struct State {
        float prev_i;
        float prev_q;
        bool has_prev;
        uint8_t rrc_head;
        float rrc_hist[RRC_TAPS];
        float ring[RING_SIZE];
        uint32_t next_sample;
        bool peak_pending;
        bool has_suppression;
        uint8_t peak_kind;
        SyncFit peak_fit;
        uint32_t peak_first_sample;
        uint32_t peak_last_sample;
        uint32_t suppress_until;
        PendingBurst pending[PENDING_CAP];
        TimeslotTracker tracker;
    } s_{};
};

}  // namespace dmr

#endif
