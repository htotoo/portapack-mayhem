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

#include "dmr_phy.hpp"
#include <cstring>

namespace dmr {

namespace {

constexpr float SAMPLE_RATE_HZ = 19200.0f;
constexpr float PI_F = 3.14159265358979323846f;
constexpr float HALF_PI_F = 1.57079632679489661923f;
constexpr float HZ_PER_RAD = SAMPLE_RATE_HZ / (2.0f * PI_F);

constexpr float SYNC_THRESHOLD = 0.97f;
constexpr float SYNC_EXPECTED_ENERGY = 216.0f;  // 24 * (+-3)^2
constexpr float SYNC_HALF = 11.5f;
constexpr float SYNC_CENTER = 54.0f + SYNC_HALF;
constexpr unsigned TIMING_STEPS = 9;
constexpr unsigned DRIFT_STEPS = 11;
constexpr float DRIFT_MAX_PPM = 2500.0f;
constexpr float DRIFT_MIN_REL_IMPROVE = 0.10f;
constexpr float TRACK_MAX_EYE_ERROR = 0.20f;
constexpr uint8_t TRACK_MAX_FAILURES = 3;

// ETSI TS 102 361-1 table 9.2 sync sign masks (bit i = 1 -> +3, 0 -> -3).
// DATA masks are bitwise complements of VOICE masks.
constexpr uint32_t SYNC_MASKS[SYNC_KIND_COUNT] = {
    0x4d263du,  // BS_VOICE
    0x89eb91u,  // MS_VOICE
    0xb2d9c2u,  // BS_DATA
    0x76146eu,  // MS_DATA
};

constexpr float IDEAL_LEVEL[4] = {1.0f, 3.0f, -1.0f, -3.0f};

// Symmetric 33-tap RRC matched filter (delay = 4 symbols @ 4 sps).
constexpr float RRC_HALF_TAPS[17] = {
    0x1.c414b6p-8f,
    0x1.130df6p-27f,
    -0x1.396c96p-7f,
    -0x1.e1023ep-7f,
    -0x1.37bf1cp-7f,
    0x1.5f549p-8f,
    0x1.5ea978p-6f,
    0x1.ad6782p-6f,
    0x1.80e908p-7f,
    -0x1.29c468p-6f,
    -0x1.7d9454p-5f,
    -0x1.9d1d2ep-5f,
    -0x1.b226cap-7f,
    0x1.048bep-4f,
    0x1.43d582p-3f,
    0x1.e31466p-3f,
    0x1.104e6p-2f,
};

// Max error < 1.1e-5 rad (< 0.04 Hz at 19.2 kHz), avoids libm atan2f.
float fast_atan2f(float y, float x) {
    const float ax = x < 0.0f ? -x : x;
    const float ay = y < 0.0f ? -y : y;
    const float mn = ax < ay ? ax : ay;
    const float mx = ax > ay ? ax : ay;
    if (mx == 0.0f) return 0.0f;

    const float z = mn / mx;
    const float z2 = z * z;
    float r = z * (0.9998660f + z2 * (-0.3302995f + z2 * (0.1801410f + z2 * (-0.0851330f + z2 * 0.0208351f))));
    if (ay > ax) r = HALF_PI_F - r;
    if (x < 0.0f) r = PI_F - r;
    return y < 0.0f ? -r : r;
}

uint8_t slice_dibit(float level) {
    if (level > 2.0f) return 1u;   // 01 -> +3
    if (level > 0.0f) return 0u;   // 00 -> +1
    if (level > -2.0f) return 2u;  // 10 -> -1
    return 3u;                     // 11 -> -3
}

}  // namespace

void PhyRx::init(BurstCallback cb, void* ctx) {
    callback_ = cb;
    callback_ctx_ = ctx;
    reset();
}

void PhyRx::reset() {
    std::memset(&s_, 0, sizeof(s_));
}

float PhyRx::ring_at(uint32_t sample_index, float offset) const {
    int whole = static_cast<int>(offset);
    if (static_cast<float>(whole) > offset) --whole;
    const float frac = offset - static_cast<float>(whole);
    const uint32_t idx = (sample_index + static_cast<uint32_t>(whole)) & RING_MASK;
    const float a = s_.ring[idx];
    return a + frac * (s_.ring[(idx + 1u) & RING_MASK] - a);
}

bool PhyRx::fit_sync(uint32_t first_sync_sample, float offset, float drift, uint8_t kind, SyncFit& fit) const {
    float obs[SYNC_SYMBOLS];
    float mean = 0.0f;
    for (unsigned s = 0; s < SYNC_SYMBOLS; ++s) {
        const float off = offset + (static_cast<float>(s) - SYNC_HALF) * drift;
        const float v = ring_at(first_sync_sample + s * SAMPLES_PER_SYM, off);
        obs[s] = v;
        mean += v;
    }
    mean *= (1.0f / SYNC_SYMBOLS);

    float energy = 0.0f;
    float sum_signed = 0.0f;
    const uint32_t mask = SYNC_MASKS[kind];
    for (unsigned i = 0; i < SYNC_SYMBOLS; ++i) {
        const float y = obs[i] - mean;
        energy += y * y;
        sum_signed += ((mask >> i) & 1u) ? y : -y;
    }
    if (!(energy > 0.0f) || !(sum_signed > 0.0f)) return false;

    const float cov = 3.0f * sum_signed;
    fit = {mean, cov * (1.0f / SYNC_EXPECTED_ENERGY), cov / __builtin_sqrtf(SYNC_EXPECTED_ENERGY * energy)};
    return true;
}

void PhyRx::refine_sync_timing(PendingBurst& pb) {
    float best_offset = 0.0f;
    for (unsigned step = 0; step < TIMING_STEPS; ++step) {
        const float offset = -0.5f + static_cast<float>(step) * (1.0f / (TIMING_STEPS - 1));
        SyncFit fit;
        if (fit_sync(pb.first_symbol_sample, offset, 0.0f, pb.kind, fit) && fit.score > pb.fit.score) {
            pb.fit = fit;
            best_offset = offset;
        }
    }
    pb.timing_offset = best_offset;
}

void PhyRx::accept_sync(uint8_t kind, const SyncFit& fit, uint32_t first_symbol_sample) {
    constexpr uint32_t history = SYNC_FIRST_DIBIT * SAMPLES_PER_SYM;
    if (first_symbol_sample < history) return;

    for (auto& pb : s_.pending) {
        if (pb.active) continue;

        pb.active = true;
        pb.kind = kind;
        pb.fit = fit;
        pb.first_symbol_sample = first_symbol_sample;
        pb.timing_drift = 0.0f;
        refine_sync_timing(pb);
        pb.burst_first_sample = first_symbol_sample - history;
        pb.burst_last_sample = pb.burst_first_sample + (BURST_DIBITS - 1u) * SAMPLES_PER_SYM + 2u;

        if (!s_.tracker.active) {
            s_.tracker.active = true;
            s_.tracker.anchor_first_sample = pb.burst_first_sample;
            s_.tracker.next_first_sample = pb.burst_first_sample + TIMESLOT_SAMPLES;
            s_.tracker.next_timeslot = 2u;
        }
        const uint32_t delta = pb.burst_first_sample - s_.tracker.anchor_first_sample;
        pb.timeslot = ((delta / TIMESLOT_SAMPLES) & 1u) ? 2u : 1u;
        return;
    }
}

void PhyRx::detect_sync(uint32_t sample_index) {
    if (s_.peak_pending && static_cast<int32_t>(sample_index - s_.peak_last_sample) > static_cast<int32_t>(SAMPLES_PER_SYM)) {
        accept_sync(s_.peak_kind, s_.peak_fit, s_.peak_first_sample);
        s_.suppress_until = s_.peak_last_sample + SYNC_WINDOW - 1u;
        s_.has_suppression = true;
        s_.peak_pending = false;
    }

    if (s_.next_sample < SYNC_WINDOW) return;
    if (s_.has_suppression && static_cast<int32_t>(sample_index - s_.suppress_until) <= 0) return;

    float obs[SYNC_SYMBOLS];
    float mean = 0.0f;
    const uint32_t first = sample_index - (SYNC_WINDOW - 1u);
    for (unsigned i = 0; i < SYNC_SYMBOLS; ++i) {
        const float v = s_.ring[(first + i * SAMPLES_PER_SYM) & RING_MASK];
        obs[i] = v;
        mean += v;
    }
    mean *= (1.0f / SYNC_SYMBOLS);

    float energy = 0.0f;
    float sums[2] = {0.0f, 0.0f};
    for (unsigned i = 0; i < SYNC_SYMBOLS; ++i) {
        const float y = obs[i] - mean;
        energy += y * y;
        sums[0] += ((SYNC_MASKS[SYNC_BS_VOICE] >> i) & 1u) ? y : -y;
        sums[1] += ((SYNC_MASKS[SYNC_MS_VOICE] >> i) & 1u) ? y : -y;
    }
    if (!(energy > 0.0f)) return;

    // DATA masks are exact negations of VOICE masks, so 2 sums cover all 4 syncs.
    constexpr float gate_sq = (SYNC_THRESHOLD * SYNC_THRESHOLD) * (SYNC_EXPECTED_ENERGY / 9.0f);
    const float thresh = gate_sq * energy;

    for (unsigned p = 0; p < 2; ++p) {
        const float s = sums[p];
        if (s * s < thresh) continue;

        const uint8_t kind = s > 0.0f ? static_cast<uint8_t>(p) : static_cast<uint8_t>(p + 2u);
        const float cov = 3.0f * (s > 0.0f ? s : -s);
        const float score = cov / __builtin_sqrtf(SYNC_EXPECTED_ENERGY * energy);
        if (!s_.peak_pending || score > s_.peak_fit.score) {
            s_.peak_kind = kind;
            s_.peak_fit = {mean, cov * (1.0f / SYNC_EXPECTED_ENERGY), score};
            s_.peak_first_sample = first;
            s_.peak_last_sample = sample_index;
            s_.peak_pending = true;
        }
    }
}

float PhyRx::sample_burst_eye(uint32_t first, float timing_offset, float drift, const SyncFit& fit, Burst* out, bool skip_sync) const {
    float sq_err = 0.0f;
    const float inv_gain = 1.0f / fit.gain;
    for (unsigned sym = 0; sym < BURST_DIBITS; ++sym) {
        if (skip_sync && sym >= SYNC_FIRST_DIBIT && sym < SYNC_FIRST_DIBIT + SYNC_SYMBOLS)
            continue;
        const float off = timing_offset + (static_cast<float>(sym) - SYNC_CENTER) * drift;
        const float level = (ring_at(first + sym * SAMPLES_PER_SYM, off) - fit.offset_hz) * inv_gain;
        const uint8_t d = slice_dibit(level);
        if (out) out->set_dibit(sym, d);
        const float err = level - IDEAL_LEVEL[d];
        const float e2 = err * err;
        sq_err += e2 < 4.0f ? e2 : 4.0f;
    }
    return sq_err;
}

void PhyRx::refine_burst_drift(PendingBurst& pb) {
    float best_error = 1e30f;
    float zero_error = 1e30f;
    float best_drift = 0.0f;
    SyncFit best_fit = pb.fit;
    SyncFit zero_fit = pb.fit;

    for (unsigned step = 0; step < DRIFT_STEPS; ++step) {
        const float ppm = -DRIFT_MAX_PPM + 2.0f * DRIFT_MAX_PPM * static_cast<float>(step) * (1.0f / (DRIFT_STEPS - 1));
        const float drift = SAMPLES_PER_SYM * ppm * 1e-6f;

        SyncFit fit;
        if (!fit_sync(pb.first_symbol_sample, pb.timing_offset, drift, pb.kind, fit) || fit.score < SYNC_THRESHOLD)
            continue;

        const float err = sample_burst_eye(pb.burst_first_sample, pb.timing_offset, drift, fit, nullptr, true);
        if (ppm == 0.0f) {
            zero_error = err;
            zero_fit = fit;
        }
        if (err < best_error) {
            best_error = err;
            best_drift = drift;
            best_fit = fit;
        }
    }

    if (best_drift != 0.0f && zero_error < 1e29f &&
        best_error > zero_error * (1.0f - DRIFT_MIN_REL_IMPROVE)) {
        best_drift = 0.0f;
        best_fit = zero_fit;
    }
    pb.timing_drift = best_drift;
    pb.fit = best_fit;
}

void PhyRx::emit_ready_bursts(uint32_t current_sample) {
    for (auto& pb : s_.pending) {
        if (!pb.active || static_cast<int32_t>(current_sample - pb.burst_last_sample) < 0)
            continue;

        refine_burst_drift(pb);

        Burst burst{};
        sample_burst_eye(pb.burst_first_sample, pb.timing_offset, pb.timing_drift, pb.fit, &burst, false);

        burst.first_sample_index = pb.burst_first_sample;
        burst.timeslot = pb.timeslot;
        burst.sync_kind = pb.kind;
        burst.has_sync = true;

        s_.tracker.fit = pb.fit;
        s_.tracker.timing_offset = pb.timing_offset;
        s_.tracker.timing_drift = pb.timing_drift;
        s_.tracker.failures = 0;
        if (pb.burst_first_sample == s_.tracker.next_first_sample) {
            s_.tracker.next_first_sample += TIMESLOT_SAMPLES;
            s_.tracker.next_timeslot ^= 3u;
        }

        pb.active = false;
        if (callback_) callback_(callback_ctx_, burst);
    }
}

void PhyRx::emit_tracked_bursts(uint32_t current_sample) {
    if (!s_.tracker.active) return;

    const uint32_t last = s_.tracker.next_first_sample + (BURST_DIBITS - 1u) * SAMPLES_PER_SYM + 2u;
    if (static_cast<int32_t>(current_sample - last) < 0) return;

    bool has_pending = false;
    for (const auto& pb : s_.pending)
        if (pb.active && pb.burst_first_sample == s_.tracker.next_first_sample)
            has_pending = true;

    if (!has_pending) {
        Burst burst{};
        const float sq_err = sample_burst_eye(s_.tracker.next_first_sample, s_.tracker.timing_offset,
                                              s_.tracker.timing_drift, s_.tracker.fit, &burst, false);
        if (sq_err <= TRACK_MAX_EYE_ERROR * BURST_DIBITS) {
            burst.first_sample_index = s_.tracker.next_first_sample;
            burst.timeslot = s_.tracker.next_timeslot;
            burst.has_sync = false;
            s_.tracker.failures = 0;
            if (callback_) callback_(callback_ctx_, burst);
        } else if (++s_.tracker.failures >= TRACK_MAX_FAILURES) {
            s_.tracker.active = false;
        }
    }

    s_.tracker.next_first_sample += TIMESLOT_SAMPLES;
    s_.tracker.next_timeslot ^= 3u;
}

void PhyRx::process_sample(int16_t si, int16_t sq) {
    float freq_hz = 0.0f;
    if (si == 0 && sq == 0) {
        s_.has_prev = false;
    } else {
        const float fi = static_cast<float>(si);
        const float fq = static_cast<float>(sq);
        const bool had = s_.has_prev;
        if (had)
            freq_hz = fast_atan2f(fq * s_.prev_i - fi * s_.prev_q, fi * s_.prev_i + fq * s_.prev_q) * HZ_PER_RAD;
        s_.prev_i = fi;
        s_.prev_q = fq;
        s_.has_prev = true;
        if (!had && s_.next_sample == 0) return;
    }

    // 33-tap symmetric RRC matched filter
    s_.rrc_hist[s_.rrc_head] = freq_hz;
    float filtered = 0.0f;
    unsigned fwd = s_.rrc_head;
    unsigned bwd = s_.rrc_head + 1u;
    if (bwd == RRC_TAPS) bwd = 0;
    for (unsigned t = 0; t < 16u; ++t) {
        filtered += RRC_HALF_TAPS[t] * (s_.rrc_hist[fwd] + s_.rrc_hist[bwd]);
        fwd = fwd == 0 ? RRC_TAPS - 1u : fwd - 1u;
        if (++bwd == RRC_TAPS) bwd = 0;
    }
    filtered += RRC_HALF_TAPS[16] * s_.rrc_hist[fwd];
    if (++s_.rrc_head == RRC_TAPS) s_.rrc_head = 0;

    const uint32_t sample_index = s_.next_sample++;
    s_.ring[sample_index & RING_MASK] = filtered;
    detect_sync(sample_index);
    emit_ready_bursts(sample_index);
    emit_tracked_bursts(sample_index);
}

}  // namespace dmr
