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

inline uint32_t get_be32(const uint8_t* bytes) {
    uint32_t value;
    std::memcpy(&value, bytes, sizeof(value));
    return __builtin_bswap32(value);
}

inline void put_be32(uint8_t* bytes, uint32_t value) {
    value = __builtin_bswap32(value);
    std::memcpy(bytes, &value, sizeof(value));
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

[[gnu::noinline]] bool linear_decode(uint32_t received, const uint16_t* parity_rows, unsigned k, unsigned pbits, unsigned max_err, unsigned& best_val) {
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

    // RS(12,9) parity, generator x^3 + 0x0e x^2 + 0x38 x + 0x40.
    uint8_t expected[3]{};
    for (unsigned i = 0; i < 9u; ++i) {
        const uint8_t feedback = info[i] ^ expected[0];
        expected[0] = expected[1] ^ gf_mul(feedback, 0x0eu);
        expected[1] = expected[2] ^ gf_mul(feedback, 0x38u);
        expected[2] = gf_mul(feedback, 0x40u);
    }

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
    // Burst bit 116 is halfway a byte.
    const uint8_t* const middle = burst.data + (CACH_BITS + 116u) / 8u;
    for (unsigned i = 0; i < 4u; ++i)
        emb.fragment[i] = static_cast<uint8_t>((middle[i] << 4) | (middle[i + 1u] >> 4));
    return true;
}

void voice_burst_extract(const Burst& burst, uint8_t frames[27]) {
    // 108 bits on both sides of the sync/EMB. Both halves meet in the middle of byte 13.
    const uint8_t* const first = burst.data + CACH_BITS / 8u;
    const uint8_t* const second = burst.data + (CACH_BITS + 156u) / 8u;
    std::memcpy(frames, first, 14u);
    std::memcpy(frames + 14, second + 1, 13u);
    frames[13] = static_cast<uint8_t>((first[13] & 0xf0u) | (second[0] & 0x0fu));
}

int ambe_decode(const uint8_t channel[9], uint8_t codec[8]) {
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
    put_be32(codec, hi);
    put_be32(codec + 4, lo);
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
    const unsigned flco = lc[0];

    // Talker alias: 4 blocks of 7 bytes, sent in between the call information.
    if (flco >= 4u && flco <= 7u && !lc[1]) {
        const unsigned block = flco - 4u;
        std::memcpy(alias_raw_ + block * 7u, lc + 2, 7u);
        alias_blocks_ |= static_cast<uint8_t>(1u << block);
        return;
    }

    // Other messages (GPS position, vendor specific) say nothing about the IDs.
    if (flco != 0 && flco != 3u) return;
    options = lc[2];
    if (options & 0x40u) encrypted = true;

    destination = get_be32(lc + 2) & 0xffffffu;
    const uint32_t caller = get_be32(lc + 5) & 0xffffffu;
    if (caller != source) alias_blocks_ = 0;
    source = caller;
    private_call = (flco == 3u);
    valid = true;
}

void CallInfo::alias_text(char* out, unsigned size) const {
    const unsigned format = alias_raw_[0] >> 6;  // 0: 7 bit, 1: ISO 8859-1, 2: UTF-8
    const unsigned width = format ? 8u : 7u;
    unsigned length = (alias_raw_[0] >> 1) & 0x1fu;
    unsigned bit = width;
    while (length-- && --size) {
        const unsigned end = bit + width;
        if (end > sizeof(alias_raw_) * 8u) break;
        // Stop at the first block that has not been received yet.
        if (!((alias_blocks_ >> (bit / 56u)) & (alias_blocks_ >> ((end - 1u) / 56u)) & 1u)) break;
        unsigned c = 0;
        while (bit < end) c = (c << 1) | get_bit(alias_raw_, bit++);
        if (!c) break;
        *out++ = (c < 0x20u || c > 0x7eu) ? '?' : static_cast<char>(c);
    }
    *out = 0;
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
