#include "orbcomm_dsp.hpp"

#include <cstring>

namespace orbcomm {

namespace {

constexpr int32_t kHzToStepQ32 = 111848;
constexpr int32_t kMaxFreqStepQ32 = 4500 * kHzToStepQ32;

constexpr int16_t kPreChHalfTaps[16] = {
    -38, -181, -356, -454, -296, 134, 662, 860,
    342, -761, -1770, -1692, 171, 3575, 7321, 9770};

constexpr int16_t kPostLpfHalfTaps[9] = {
    -52, -61, -38, 138, 578, 1282, 2094, 2750, 3002};

constexpr int16_t kCosQuarter[65] = {
    16384, 16379, 16364, 16340, 16305, 16261, 16207, 16143,
    16069, 15986, 15893, 15791, 15679, 15557, 15426, 15286,
    15137, 14978, 14811, 14635, 14449, 14256, 14053, 13842,
    13623, 13395, 13160, 12916, 12665, 12406, 12140, 11866,
    11585, 11297, 11003, 10702, 10394, 10080, 9760, 9434,
    9102, 8765, 8423, 8076, 7723, 7366, 7005, 6639,
    6270, 5897, 5520, 5139, 4756, 4370, 3981, 3590,
    3196, 2801, 2404, 2006, 1606, 1205, 804, 402,
    0};

inline int32_t iabs32(int32_t v) {
    return (v < 0) ? -v : v;
}

inline int16_t clamp_s16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return static_cast<int16_t>(v);
}

inline int16_t log10_approx_x10(uint32_t val) {
    if (val == 0u) {
        return 0;
    }
    const uint32_t msb = 31u - static_cast<uint32_t>(__builtin_clz(val));
    const uint32_t norm = (msb >= 8u) ? (val >> (msb - 8u)) : (val << (8u - msb));
    const uint32_t frac = norm & 0xFFu;
    const int32_t log2_q8 = static_cast<int32_t>((msb << 8) + frac + ((frac * (256u - frac)) >> 10));
    return static_cast<int16_t>((log2_q8 * 77) >> 8);
}

inline int32_t unpack_ephem_coord(uint8_t b0, uint8_t b1, uint8_t b2) {
    const uint32_t raw = (static_cast<uint32_t>(b0) << 12) |
                         (static_cast<uint32_t>(b1) << 4) |
                         (static_cast<uint32_t>(b2) >> 4);
    return (static_cast<int32_t>(raw) - 0x80000) << 4;
}

}

bool fletcher_ok(const uint8_t* data, size_t len) {
    if (len < 4u) {
        return false;
    }
    uint32_t s1 = 0u;
    uint32_t s2 = 0u;
    for (size_t i = 0u; i < len; ++i) {
        s1 = (s1 + data[i]) & 0xFFu;
        s2 = (s2 + s1) & 0xFFu;
    }
    return (s1 == 0u) && (s2 == 0u);
}

int16_t cos_q14(uint16_t phase) {
    const uint8_t idx = static_cast<uint8_t>(phase >> 8);
    if (idx <= 64u) {
        return kCosQuarter[idx];
    }
    if (idx <= 128u) {
        return static_cast<int16_t>(-kCosQuarter[128u - idx]);
    }
    if (idx <= 192u) {
        return static_cast<int16_t>(-kCosQuarter[idx - 128u]);
    }
    return kCosQuarter[256u - idx];
}

int16_t sin_q14(uint16_t phase) {
    return cos_q14(static_cast<uint16_t>(phase - 16384u));
}

int32_t fast_atan2_deg16(int32_t y, int32_t x) {
    if (x == 0 && y == 0) {
        return 0;
    }
    const int32_t ay = iabs32(y);
    int32_t angle = 0;
    if (x >= 0) {
        const int32_t num = (x - ay) << 12;
        const int32_t den = x + ay;
        const int32_t r = (den != 0) ? (num / den) : 0;
        angle = 8192 - ((8192 * r) >> 12);
    } else {
        const int32_t num = (x + ay) << 12;
        const int32_t den = ay - x;
        const int32_t r = (den != 0) ? (num / den) : 0;
        angle = 24576 - ((8192 * r) >> 12);
    }
    return (y < 0) ? -angle : angle;
}

uint32_t isqrt32(uint32_t n) {
    uint32_t x = n;
    uint32_t r = 0u;
    uint32_t bit = 1u << 30;
    while (bit > x) {
        bit >>= 2;
    }
    while (bit != 0u) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return r;
}

int8_t rssi_dbm_from_power(uint32_t mean_pwr) {
    if (mean_pwr == 0u) {
        return -120;
    }
    const int32_t db_x10 = log10_approx_x10(mean_pwr);
    int32_t dbm = (db_x10 / 10) - 125;
    if (dbm < -120) dbm = -120;
    if (dbm > -20) dbm = -20;
    return static_cast<int8_t>(dbm);
}

void Demodulator::reset() {
    std::memset(ch_ring_, 0, sizeof(ch_ring_));
    ch_wr_ = 0u;
    agc_gain_q8_ = 256;
    phase_acc_q32_ = 0u;
    freq_step_q32_ = 0;
    prev_derot_ = {0, 0};
    coarse_re_ = 0;
    coarse_im_ = 0;
    coarse_pwr_ = 0u;
    coarse_cnt_ = 0u;
    std::memset(lpf_ring_, 0, sizeof(lpf_ring_));
    lpf_wr_ = 0u;
    std::memset(sym_ring_, 0, sizeof(sym_ring_));
    sym_wr_ = 0u;
    std::memset(soft_ring_, 0, sizeof(soft_ring_));
    soft_wr_ = 0u;
    mu_q16_ = 0;
    prev_soft_ = 0;
    pwr_acc_ = 0u;
    pwr_cnt_ = 0u;
    sig_acc_ = 1u;
    err_acc_ = 1u;
    rssi_dbm_ = -120;
    snr_db_ = 0;
    state_ = State::Search;
    invert_ = false;
    lsb_first_ = false;
    sync_sr_ = 0u;
    rx_bytes_ = 0u;
    cur_byte_ = 0u;
    bit_cnt_ = 0u;
    bad_streak_ = 0u;
    last_sat_id_ = 0u;
    last_dcn_ = 0u;
    pkts_ok_ = 0u;
    pkts_bad_ = 0u;
}

void Demodulator::set_callback(PacketCallback cb, void* ctx) {
    cb_ = cb;
    cb_ctx_ = ctx;
}

int32_t Demodulator::doppler_hz() const {
    return freq_step_q32_ / kHzToStepQ32;
}

void Demodulator::process_sample(const complex16_t& s) {
    ch_ring_[ch_wr_] = s;
    ch_wr_ = static_cast<uint8_t>((ch_wr_ + 1u) & 31u);

    int32_t ch_i = 0;
    int32_t ch_q = 0;
    for (uint8_t k = 0u; k < 16u; ++k) {
        const auto& a = ch_ring_[(ch_wr_ + k) & 31u];
        const auto& b = ch_ring_[(ch_wr_ + 31u - k) & 31u];
        const int32_t w = kPreChHalfTaps[k];
        ch_i += (static_cast<int32_t>(a.real()) + static_cast<int32_t>(b.real())) * w;
        ch_q += (static_cast<int32_t>(a.imag()) + static_cast<int32_t>(b.imag())) * w;
    }
    const int32_t fi = clamp_s16(ch_i >> 15);
    const int32_t fq = clamp_s16(ch_q >> 15);

    pwr_acc_ += static_cast<uint64_t>(fi * fi + fq * fq);
    ++pwr_cnt_;
    if (pwr_cnt_ >= 256u) {
        const uint64_t mean64 = pwr_acc_ >> 8;
        const uint32_t mean32 = (mean64 > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(mean64);
        rssi_dbm_ = rssi_dbm_from_power(mean32);
        pwr_acc_ = 0u;
        pwr_cnt_ = 0u;
    }

    const int32_t ai = clamp_s16((fi * agc_gain_q8_) >> 8);
    const int32_t aq = clamp_s16((fq * agc_gain_q8_) >> 8);
    const int32_t env = iabs32(ai) + iabs32(aq);
    if (env > 5120) {
        agc_gain_q8_ -= (agc_gain_q8_ >> 6) + 1;
        if (agc_gain_q8_ < 32) agc_gain_q8_ = 32;
    } else if (env < 3200) {
        agc_gain_q8_ += (agc_gain_q8_ >> 6) + 2;
        if (agc_gain_q8_ > 65536) agc_gain_q8_ = 65536;
    }

    const uint16_t ph = static_cast<uint16_t>(phase_acc_q32_ >> 16);
    const int32_t cs = cos_q14(ph);
    const int32_t sn = sin_q14(ph);
    const int16_t di = clamp_s16((ai * cs + aq * sn) >> 14);
    const int16_t dq = clamp_s16((aq * cs - ai * sn) >> 14);
    phase_acc_q32_ += static_cast<uint32_t>(freq_step_q32_);

    const int32_t p_i = prev_derot_.real() >> 3;
    const int32_t p_q = prev_derot_.imag() >> 3;
    const int32_t c_i = di >> 3;
    const int32_t c_q = dq >> 3;
    coarse_re_ += (p_i * c_i + p_q * c_q) >> 4;
    coarse_im_ += (p_i * c_q - p_q * c_i) >> 4;
    coarse_pwr_ += static_cast<uint32_t>((c_i * c_i + c_q * c_q) >> 4);
    prev_derot_ = {di, dq};
    ++coarse_cnt_;
    if (coarse_cnt_ >= 128u) {
        const uint32_t coh = static_cast<uint32_t>(iabs32(coarse_re_) + iabs32(coarse_im_));
        if (coarse_pwr_ > 64u && coh * 4u > coarse_pwr_) {
            const int32_t ang16 = fast_atan2_deg16(coarse_im_, coarse_re_);
            const int32_t err_hz = (ang16 * 19200) >> 15;
            if (state_ != State::Locked || iabs32(err_hz) > 450) {
                freq_step_q32_ += (err_hz >> 2) * kHzToStepQ32;
                if (freq_step_q32_ > kMaxFreqStepQ32) freq_step_q32_ = kMaxFreqStepQ32;
                if (freq_step_q32_ < -kMaxFreqStepQ32) freq_step_q32_ = -kMaxFreqStepQ32;
            }
        }
        coarse_re_ = 0;
        coarse_im_ = 0;
        coarse_pwr_ = 0u;
        coarse_cnt_ = 0u;
    }

    lpf_ring_[lpf_wr_] = {di, dq};
    lpf_wr_ = static_cast<uint8_t>((lpf_wr_ + 1u) & 31u);

    const uint8_t base17 = static_cast<uint8_t>((lpf_wr_ + 32u - 17u) & 31u);
    const auto& mid_s = lpf_ring_[(base17 + 8u) & 31u];
    int32_t sum_i = static_cast<int32_t>(mid_s.real()) * kPostLpfHalfTaps[8];
    int32_t sum_q = static_cast<int32_t>(mid_s.imag()) * kPostLpfHalfTaps[8];
    for (uint8_t k = 0u; k < 8u; ++k) {
        const auto& a = lpf_ring_[(base17 + k) & 31u];
        const auto& b = lpf_ring_[(base17 + 16u - k) & 31u];
        const int32_t w = kPostLpfHalfTaps[k];
        sum_i += (static_cast<int32_t>(a.real()) + static_cast<int32_t>(b.real())) * w;
        sum_q += (static_cast<int32_t>(a.imag()) + static_cast<int32_t>(b.imag())) * w;
    }
    const complex16_t mf_out{
        clamp_s16(sum_i >> 14),
        clamp_s16(sum_q >> 14)};

    const complex16_t prev_sym = sym_ring_[(sym_wr_ + 16u - kSps) & 15u];
    sym_ring_[sym_wr_] = mf_out;
    sym_wr_ = static_cast<uint8_t>((sym_wr_ + 1u) & 15u);

    const int32_t pi2 = prev_sym.real() >> 2;
    const int32_t pq2 = prev_sym.imag() >> 2;
    const int32_t ci2 = mf_out.real() >> 2;
    const int32_t cq2 = mf_out.imag() >> 2;
    const int32_t dre = (pi2 * ci2 + pq2 * cq2) >> 6;
    const int32_t dim = (pi2 * cq2 - pq2 * ci2) >> 6;

    soft_ring_[soft_wr_] = dim;
    soft_wr_ = static_cast<uint8_t>((soft_wr_ + 1u) & 7u);

    mu_q16_ += 65536;
    if (mu_q16_ >= static_cast<int32_t>(kSps << 16)) {
        mu_q16_ -= static_cast<int32_t>(kSps << 16);

        const int32_t s_cur = dim;
        const int32_t s_mid = soft_ring_[(soft_wr_ + 8u - 5u) & 7u];
        if ((s_cur >= 0) != (prev_soft_ >= 0)) {
            const int32_t ted = (s_cur > prev_soft_) ? s_mid : -s_mid;
            if (ted > 0) {
                mu_q16_ += 4096;
            } else if (ted < 0) {
                mu_q16_ -= 4096;
            }
        }
        prev_soft_ = s_cur;

        const int32_t err_sin = (dim >= 0) ? -dre : dre;
        const int32_t err_cos = iabs32(dim);
        if (err_cos > 8) {
            const int32_t fine_ang16 = fast_atan2_deg16(err_sin, err_cos);
            const int32_t fine_hz = (fine_ang16 * 2400) >> 15;
            freq_step_q32_ += fine_hz * (kHzToStepQ32 >> 4);
            if (freq_step_q32_ > kMaxFreqStepQ32) freq_step_q32_ = kMaxFreqStepQ32;
            if (freq_step_q32_ < -kMaxFreqStepQ32) freq_step_q32_ = -kMaxFreqStepQ32;
        }

        const uint32_t sig_m = static_cast<uint32_t>(iabs32(dim));
        const uint32_t err_m = static_cast<uint32_t>(iabs32(dre));
        sig_acc_ = ((sig_acc_ * 63u) + sig_m + 32u) >> 6;
        err_acc_ = ((err_acc_ * 63u) + err_m + 32u) >> 6;
        int32_t snr = (log10_approx_x10(sig_acc_ + 1u) - log10_approx_x10(err_acc_ + 1u)) * 2 / 10;
        if (snr < 0) snr = 0;
        if (snr > 35) snr = 35;
        snr_db_ = static_cast<int8_t>(snr);

        feed_bit((s_cur >= 0) ? 1u : 0u);
    }
}

void Demodulator::feed_bit(uint8_t raw_bit) {
    if (state_ == State::Search) {
        sync_sr_ = ((sync_sr_ << 1) | (raw_bit & 1u)) & 0xFFFFFFu;
        bool hit = false;
        if (sync_sr_ == 0x65A8F9u) {
            invert_ = false;
            lsb_first_ = false;
            hit = true;
        } else if (sync_sr_ == 0x9A5706u) {
            invert_ = true;
            lsb_first_ = false;
            hit = true;
        } else if (sync_sr_ == 0xA6159Fu) {
            invert_ = false;
            lsb_first_ = true;
            hit = true;
        } else if (sync_sr_ == 0x59EA60u) {
            invert_ = true;
            lsb_first_ = true;
            hit = true;
        }
        if (hit) {
            rx_buf_[0] = 0x65u;
            rx_buf_[1] = 0xA8u;
            rx_buf_[2] = 0xF9u;
            rx_bytes_ = 3u;
            cur_byte_ = 0u;
            bit_cnt_ = 0u;
            state_ = State::CollectSync;
        }
        return;
    }

    const uint8_t bit = static_cast<uint8_t>((raw_bit ^ (invert_ ? 1u : 0u)) & 1u);
    if (lsb_first_) {
        cur_byte_ = static_cast<uint8_t>((cur_byte_ >> 1) | (bit << 7));
    } else {
        cur_byte_ = static_cast<uint8_t>((cur_byte_ << 1) | bit);
    }
    ++bit_cnt_;
    if (bit_cnt_ < 8u) {
        return;
    }
    bit_cnt_ = 0u;
    rx_buf_[rx_bytes_++] = cur_byte_;
    cur_byte_ = 0u;

    if (state_ == State::CollectSync) {
        if (rx_bytes_ == 12u) {
            if (fletcher_ok(rx_buf_, 12u)) {
                state_ = State::Locked;
                bad_streak_ = 0u;
                emit_packet(rx_buf_, 12u);
                rx_bytes_ = 0u;
            }
            return;
        }
        if (rx_bytes_ == 24u) {
            if (fletcher_ok(rx_buf_, 24u)) {
                state_ = State::Locked;
                bad_streak_ = 0u;
                emit_packet(rx_buf_, 24u);
                rx_bytes_ = 0u;
            } else {
                state_ = State::Search;
                sync_sr_ = 0u;
                rx_bytes_ = 0u;
            }
        }
        return;
    }

    if (rx_bytes_ == 12u) {
        if (rx_buf_[0] != kTypeEphemeris && fletcher_ok(rx_buf_, 12u)) {
            bad_streak_ = 0u;
            emit_packet(rx_buf_, 12u);
            rx_bytes_ = 0u;
        }
        return;
    }

    if (rx_bytes_ == 24u) {
        if (fletcher_ok(rx_buf_, 24u)) {
            bad_streak_ = 0u;
            emit_packet(rx_buf_, 24u);
            rx_bytes_ = 0u;
        } else if (fletcher_ok(rx_buf_ + 12u, 12u)) {
            if (pkts_bad_ < 65535u) ++pkts_bad_;
            bad_streak_ = 0u;
            emit_packet(rx_buf_ + 12u, 12u);
            rx_bytes_ = 0u;
        } else {
            if (pkts_bad_ < 65535u) ++pkts_bad_;
            bad_streak_ = static_cast<uint8_t>(bad_streak_ + 2u);
            rx_bytes_ = 0u;
            if (bad_streak_ >= 10u) {
                state_ = State::Search;
                sync_sr_ = 0u;
            }
        }
    }
}

void Demodulator::decode_fields(const uint8_t* raw, uint8_t len, Packet& pkt) const {
    pkt.pkt_type = raw[0];
    pkt.pkt_len = len;
    pkt.sat_id = last_sat_id_;
    pkt.dcn = last_dcn_;
    pkt.doppler_hz = doppler_hz();
    pkt.rssi_dbm = rssi_dbm_;
    pkt.snr_db = snr_db_;
    pkt.flags = static_cast<uint8_t>((invert_ ? kFlagInverted : 0u) |
                                     ((len == 24u) ? kFlagLen24 : 0u));
    std::memcpy(pkt.raw, raw, len);

    if (raw[0] == kTypeSync && raw[1] == 0xA8u && raw[2] == 0xF9u) {
        pkt.sat_id = raw[3];
        pkt.dcn = raw[4];
        pkt.mfc = raw[5];
        if (len >= 12u && raw[6] != 0u && raw[6] != 0xFFu) {
            pkt.mfc = static_cast<uint16_t>((static_cast<uint16_t>(raw[5]) << 8) | raw[6]);
        }
        return;
    }

    if (raw[0] == kTypeEphemeris && len == 24u) {
        if (last_sat_id_ == 0u) {
            const uint8_t ep_sat = (raw[1] == raw[2])
                                       ? raw[1]
                                       : static_cast<uint8_t>(((raw[1] & 0x0Fu) << 4) | (raw[2] & 0x0Fu));
            if (ep_sat != 0u) {
                pkt.sat_id = ep_sat;
            }
        }
        pkt.ephem_ts = (static_cast<uint32_t>(raw[3]) << 16) |
                       (static_cast<uint32_t>(raw[4]) << 8) |
                       static_cast<uint32_t>(raw[5]);

        const int32_t c0 = unpack_ephem_coord(raw[6], raw[7], raw[8]);
        const int32_t c1 = unpack_ephem_coord(raw[9], raw[10], raw[11]);
        const int32_t c2 = unpack_ephem_coord(raw[12], raw[13], raw[14]);

        pkt.pos_x_km = static_cast<int16_t>(c0 / 1000);
        pkt.pos_y_km = static_cast<int16_t>(c1 / 1000);
        pkt.pos_z_km = static_cast<int16_t>(c2 / 1000);
        pkt.flags = static_cast<uint8_t>(pkt.flags | kFlagHasEphem);

        const int32_t xk = pkt.pos_x_km;
        const int32_t yk = pkt.pos_y_km;
        const int32_t zk = pkt.pos_z_km;
        const uint32_t r_km = isqrt32(static_cast<uint32_t>(xk * xk + yk * yk + zk * zk));
        if (r_km >= 6600u && r_km <= 8200u) {
            const uint32_t xy_km = isqrt32(static_cast<uint32_t>(xk * xk + yk * yk));
            const int32_t lat16 = fast_atan2_deg16(zk, static_cast<int32_t>(xy_km));
            const int32_t lon16 = fast_atan2_deg16(yk, xk);
            pkt.alt_km = static_cast<int16_t>(static_cast<int32_t>(r_km) - 6371);
            pkt.lat_deg_x100 = static_cast<int16_t>((lat16 * 18000) >> 15);
            pkt.lon_deg_x100 = static_cast<int16_t>((lon16 * 18000) >> 15);
            pkt.flags = static_cast<uint8_t>(pkt.flags | kFlagHasGeo);
        }
        return;
    }

    if (raw[0] == kTypeUplinkCh || raw[0] == kTypeDownlinkCh) {
        uint8_t cnt = 0u;
        const uint8_t end_i = (len >= 12u) ? 9u : static_cast<uint8_t>(len - 2u);
        for (uint8_t i = 3u; i < end_i && cnt < 6u; ++i) {
            if (raw[i] != 0u) {
                pkt.chan_vals[cnt++] = raw[i];
            }
        }
        pkt.chan_count = cnt;
    }
}

void Demodulator::emit_packet(const uint8_t* raw, uint8_t len) {
    if (pkts_ok_ < 65535u) {
        ++pkts_ok_;
    }
    Packet pkt{};
    decode_fields(raw, len, pkt);
    if (pkt.sat_id != 0u) {
        last_sat_id_ = pkt.sat_id;
    }
    if (raw[0] == kTypeSync) {
        last_dcn_ = pkt.dcn;
    }
    if (cb_ != nullptr) {
        cb_(pkt, cb_ctx_);
    }
}

}
