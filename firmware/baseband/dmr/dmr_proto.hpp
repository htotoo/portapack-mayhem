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

#ifndef DMR_PROTO_HPP
#define DMR_PROTO_HPP

#include "dmr_phy.hpp"
#include <cstdint>

namespace dmr {

constexpr unsigned DATA_TYPE_VOICE_LC_HEADER = 1;
constexpr unsigned DATA_TYPE_TERMINATOR_LC = 2;

struct Emb {
    uint8_t color_code;
    bool privacy;
    uint8_t lcss;
    uint8_t fragment[4];
};

bool slot_type_decode(const Burst& burst, unsigned& color_code, unsigned& data_type);
bool full_lc_decode(const Burst& burst, unsigned data_type, uint8_t lc[9]);
bool emb_decode(const Burst& burst, Emb& emb);
void voice_burst_extract(const Burst& burst, uint8_t frames[27]);

// 72 on-air bits -> 49 codec bits (MSB first, zero padded). Returns >= 0 on success, -1 on uncorrectable Golay.
int ambe_decode(const uint8_t channel[9], uint8_t codec[8]);

class CallInfo {
   public:
    void reset();
    void select(uint8_t phase);
    void boundary();
    void header(const Burst& burst, unsigned data_type);
    void embedded(const Emb& emb);
    void alias_text(char* out, unsigned size) const;

    uint32_t source = 0;
    uint32_t destination = 0;
    bool valid = false;
    bool private_call = false;
    bool encrypted = false;
    uint8_t options = 0;  // service options: 0x80 emergency, 0x40 privacy

   private:
    void accept(const uint8_t lc[9]);

    uint8_t phase_ = 0;
    uint8_t emb_state_ = 0;
    uint8_t alias_blocks_ = 0;
    uint8_t emb_raw_[16]{};
    uint8_t alias_raw_[28]{};
};

}  // namespace dmr

#endif
