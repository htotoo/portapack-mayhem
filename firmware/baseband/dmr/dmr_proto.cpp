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

#include "dmr_proto.hpp"
#include <cstring>

namespace dmr {

namespace {

inline uint8_t get_bit(const uint8_t* bytes, unsigned bit) {
    return (bytes[bit >> 3] >> (7u - (bit & 7u))) & 1u;
}

inline void set_bit(uint8_t* bytes, unsigned bit, uint8_t value) {
    if (value)
        bytes[bit >> 3] |= static_cast<uint8_t>(0x80u >> (bit & 7u));
}

uint8_t gf_mul(uint8_t a, uint8_t b) {
    uint8_t r = 0;
    while (b) {
        if (b & 1u) r ^= a;
        const bool hi = (a & 0x80u) != 0;
        a <<= 1;
        if (hi) a ^= 0x1du;
        b >>= 1;
    }
    return r;
}

bool linear_decode(uint32_t received, const uint16_t* parity_rows, unsigned k, unsigned pbits, unsigned max_err, unsigned& best_val) {
    unsigned best_dist = 32u;
    const unsigned limit = 1u << k;
    // Walk the codebook in Gray code order: one row changes per step.
    uint32_t diff = received;
    for (unsigned n = 0;;) {
        const unsigned dist = static_cast<unsigned>(__builtin_popcount(diff));
        if (dist < best_dist) {
            best_dist = dist;
            best_val = n ^ (n >> 1);
        }
        if (++n == limit) break;
        const unsigned bit = static_cast<unsigned>(__builtin_ctz(n));
        diff ^= (1u << (pbits + bit)) ^ parity_rows[k - 1u - bit];
    }
    return best_dist <= max_err;
}

bool hamming16114(uint16_t& row) {
    static constexpr uint16_t h_mask[5] = {0x09af, 0x135e, 0x26bc, 0x44d7, 0x8765};
    unsigned s = 0;
    for (unsigned k = 0; k < 5u; ++k)
        s |= static_cast<unsigned>(__builtin_parity(row & h_mask[k])) << k;
    if (!s) return true;

    static constexpr uint8_t syndrome[16] = {
        0x19, 0x0b, 0x1f, 0x07, 0x0e, 0x15, 0x1a, 0x0d,
        0x13, 0x16, 0x1c, 0x01, 0x02, 0x04, 0x08, 0x10};
    for (unsigned i = 0; i < 16u; ++i) {
        if (s == syndrome[i]) {
            row ^= static_cast<uint16_t>(1u << i);
            return true;
        }
    }
    return false;
}

// AMBE+2 Golay(24,12) / (23,12) helpers
constexpr uint16_t GOLAY_PARITY[12] = {
    0x8eb, 0x93e, 0xa97, 0xdc6, 0x367, 0x6cd, 0xd99, 0x3da, 0x7b4, 0xf68, 0x63b, 0xc75};
constexpr uint16_t GOLAY_INV[12] = {
    0xc75, 0x49f, 0x93e, 0x6e3, 0xdc6, 0xf13, 0xab9, 0x1ed, 0x3da, 0x7b4, 0xf68, 0xa4f};

uint16_t golay_mul(uint16_t val, const uint16_t rows[12]) {
    uint16_t r = 0;
    for (unsigned i = 0; i < 12u; ++i)
        if (val & (1u << i)) r ^= rows[i];
    return r;
}

bool golay24_decode(uint32_t received, uint16_t& data) {
    const uint16_t d = static_cast<uint16_t>(received >> 12);
    uint16_t syn = static_cast<uint16_t>((received & 0xfffu) ^ golay_mul(d, GOLAY_PARITY));

    for (unsigned pass = 0; pass < 2u; ++pass) {
        const uint16_t* tbl = pass ? GOLAY_INV : GOLAY_PARITY;
        if (pass) syn = golay_mul(syn, GOLAY_INV);
        if (__builtin_popcount(syn) <= 3) {
            data = pass ? static_cast<uint16_t>(d ^ syn) : d;
            return true;
        }
        for (unsigned i = 0; i < 12u; ++i) {
            if (__builtin_popcount(syn ^ tbl[i]) <= 2) {
                data = static_cast<uint16_t>(pass ? (d ^ syn ^ tbl[i]) : (d ^ (1u << i)));
                return true;
            }
        }
    }
    return false;
}

uint32_t ambe_unpack(const uint8_t frame[9], unsigned start_idx, unsigned count) {
    uint32_t val = 0;
    for (unsigned i = 0; i < count; ++i) {
        const unsigned k = (start_idx + i) * 4u;
        val = (val << 1) | get_bit(frame, k % 72u + k / 72u);
    }
    return val;
}

}  // namespace

bool slot_type_decode(const Burst& burst, unsigned& color_code, unsigned& data_type) {
    uint32_t received = 0;
    for (unsigned i = 0; i < 20u; ++i)
        received = (received << 1) | burst.get_bit(i < 10u ? 98u + i : 146u + i);
    static constexpr uint16_t parity[8] = {
        0x0f6u, 0xd99u, 0x6cdu, 0x367u, 0xdc6u, 0xa97u, 0x93eu, 0x8ebu};
    unsigned v = 0;
    if (!linear_decode(received, parity, 8u, 12u, 3u, v)) return false;
    color_code = v >> 4;
    data_type = v & 0xfu;
    return true;
}

bool full_lc_decode(const Burst& burst, unsigned data_type, uint8_t lc[9]) {
    if (data_type != DATA_TYPE_VOICE_LC_HEADER && data_type != DATA_TYPE_TERMINATOR_LC) return false;

    uint8_t info[12]{};
    unsigned out = 0;
    for (unsigned row = 0; row < 9u; ++row) {
        for (unsigned col = row ? 0u : 3u; col < 11u; ++col) {
            const unsigned src = ((row * 15u + 1u + col) * 181u) % 196u;
            set_bit(info, out++, burst.get_bit(src < 98u ? src : src + 68u));
        }
    }

    static constexpr uint8_t rs_coeff[9][3] = {
        {0x1c, 0xbc, 0xfd}, {0x89, 0x31, 0x08}, {0xad, 0x41, 0x36}, {0x7d, 0x71, 0x16}, {0xf3, 0xa6, 0x3a}, {0x08, 0x83, 0x7b}, {0x3f, 0x6f, 0x02}, {0x6c, 0x0d, 0xa7}, {0x0e, 0x38, 0x40}};
    uint8_t expected[3]{};
    for (unsigned i = 0; i < 9u; ++i)
        for (unsigned p = 0; p < 3u; ++p)
            expected[p] ^= gf_mul(info[i], rs_coeff[i][p]);

    const uint8_t mask = data_type == DATA_TYPE_VOICE_LC_HEADER ? 0x96u : 0x99u;
    for (unsigned i = 0; i < 3u; ++i)
        if (static_cast<uint8_t>(info[9u + i] ^ mask) != expected[i]) return false;

    std::memcpy(lc, info, 9u);
    return true;
}

bool emb_decode(const Burst& burst, Emb& emb) {
    if (burst.has_sync) return false;

    uint16_t received = 0;
    for (unsigned i = 0; i < 16u; ++i)
        received = static_cast<uint16_t>((received << 1) | burst.get_bit(i < 8u ? 108u + i : 140u + i));

    static constexpr uint16_t qr_parity[7] = {
        0x04fu, 0x11eu, 0x1b7u, 0x1e2u, 0x1c9u, 0x0e5u, 0x073u};
    unsigned value = 0;
    if (!linear_decode(received, qr_parity, 7u, 9u, 2u, value)) return false;

    emb.color_code = static_cast<uint8_t>(value >> 3);
    emb.privacy = ((value >> 2) & 1u) != 0;
    emb.lcss = static_cast<uint8_t>(value & 3u);
    std::memset(emb.fragment, 0, sizeof(emb.fragment));
    for (unsigned i = 0; i < 32u; ++i)
        set_bit(emb.fragment, i, burst.get_bit(116u + i));
    return true;
}

void voice_burst_extract(const Burst& burst, uint8_t frames[27]) {
    std::memset(frames, 0, 27u);
    for (unsigned i = 0; i < 216u; ++i)
        set_bit(frames, i, burst.get_bit(i < 108u ? i : i + 48u));
}

int ambe_decode(const uint8_t channel[9], uint8_t codec[7]) {
    const uint32_t a = ambe_unpack(channel, 0, 24);
    uint32_t b = ambe_unpack(channel, 24, 23);
    const uint32_t c = ambe_unpack(channel, 47, 25);

    uint16_t da = 0, db = 0;
    if (!golay24_decode(a, da)) return -1;

    uint32_t st = static_cast<uint32_t>(da) * 16u;
    uint32_t scram = 0;
    for (unsigned i = 0; i < 24u; ++i) {
        st = (173u * st + 13849u) & 0xffffu;
        scram = (scram << 1) | (st >> 15);
    }
    b ^= scram >> 1;

    if (!golay24_decode(b << 1, db) && !golay24_decode((b << 1) | 1u, db))
        return -1;

    const uint32_t hi = (static_cast<uint32_t>(da) << 20) | (static_cast<uint32_t>(db) << 8) | (c >> 17);
    const uint32_t lo = (c & 0x1ffffu) << 15;
    codec[0] = static_cast<uint8_t>(hi >> 24);
    codec[1] = static_cast<uint8_t>(hi >> 16);
    codec[2] = static_cast<uint8_t>(hi >> 8);
    codec[3] = static_cast<uint8_t>(hi);
    codec[4] = static_cast<uint8_t>(lo >> 24);
    codec[5] = static_cast<uint8_t>(lo >> 16);
    codec[6] = static_cast<uint8_t>(lo >> 8);
    return 0;
}

void CallInfo::reset() {
    std::memset(this, 0, sizeof(*this));
}

void CallInfo::select(uint8_t phase) {
    if (phase_ != phase) reset();
    phase_ = phase;
}

void CallInfo::boundary() {
    emb_state_ = 0;
}

void CallInfo::accept(const uint8_t lc[9]) {
    const unsigned flco = lc[0] & 0x3fu;
    valid = false;
    if ((lc[0] & 0x80u) || lc[1] != 0 || (flco != 0 && flco != 3u)) return;

    destination = (static_cast<uint32_t>(lc[3]) << 16) | (static_cast<uint32_t>(lc[4]) << 8) | lc[5];
    source = (static_cast<uint32_t>(lc[6]) << 16) | (static_cast<uint32_t>(lc[7]) << 8) | lc[8];
    private_call = (flco == 3u);
    valid = true;
}

void CallInfo::header(const Burst& burst, unsigned data_type) {
    uint8_t lc[9];
    if (!full_lc_decode(burst, data_type, lc)) return;

    select(burst.timeslot);
    boundary();
    if (data_type == DATA_TYPE_TERMINATOR_LC) {
        reset();
        return;
    }
    accept(lc);
}

void CallInfo::embedded(const Emb& emb) {
    unsigned part;
    if (emb.lcss == 1u) {
        emb_state_ = 1u;
        part = 0u;
    } else if (emb.lcss == 3u && (emb_state_ == 1u || emb_state_ == 2u)) {
        part = emb_state_++;
    } else if (emb.lcss == 2u && emb_state_ == 3u) {
        part = 3u;
        emb_state_ = 0u;
    } else {
        emb_state_ = 0u;
        return;
    }

    std::memcpy(emb_raw_ + part * 4u, emb.fragment, 4u);
    if (part != 3u) return;

    uint16_t rows[8]{};
    unsigned p = 0;
    for (unsigned i = 0; i < 128u; ++i) {
        if (get_bit(emb_raw_, i))
            rows[p >> 4] |= static_cast<uint16_t>(1u << (p & 15u));
        p += 16u;
        if (p > 127u) p -= 127u;
    }

    uint16_t col_parity = rows[7];
    for (unsigned r = 0; r < 7u; ++r) {
        if (!hamming16114(rows[r])) return;
        col_parity ^= rows[r];
    }
    if (col_parity) return;

    uint8_t lc[9]{};
    unsigned out = 0;
    unsigned crc = 0;
    for (unsigned r = 0; r < 7u; ++r) {
        const unsigned len = r < 2u ? 11u : 10u;
        for (unsigned i = 0; i < len; ++i)
            set_bit(lc, out++, static_cast<uint8_t>((rows[r] >> i) & 1u));
        if (r >= 2u)
            crc = (crc << 1) | ((rows[r] >> 10u) & 1u);
    }

    unsigned sum = 0;
    for (unsigned i = 0; i < 9u; ++i) sum += lc[i];
    if (sum % 31u != crc) return;

    accept(lc);
}

}  // namespace dmr
