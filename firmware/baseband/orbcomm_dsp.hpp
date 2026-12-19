#ifndef __ORBCOMM_DSP_HPP__
#define __ORBCOMM_DSP_HPP__

#include <cstddef>
#include <cstdint>

#include "complex.hpp"
#include "orbcomm_defs.hpp"

namespace orbcomm {

bool fletcher_ok(const uint8_t* data, size_t len);
int8_t rssi_dbm_from_power(uint32_t mean_pwr);
uint32_t isqrt32(uint32_t n);
int32_t fast_atan2_deg16(int32_t y, int32_t x);
int16_t cos_q14(uint16_t phase);
int16_t sin_q14(uint16_t phase);

class Demodulator {
   public:
    using PacketCallback = void (*)(const Packet& pkt, void* ctx);

    void reset();
    void set_callback(PacketCallback cb, void* ctx);
    void process_sample(const complex16_t& s);

    int32_t doppler_hz() const;
    int8_t rssi_dbm() const { return rssi_dbm_; }
    int8_t snr_db() const { return snr_db_; }
    uint16_t pkts_ok() const { return pkts_ok_; }
    uint16_t pkts_bad() const { return pkts_bad_; }
    bool is_locked() const { return state_ == State::Locked; }

   private:
    enum class State : uint8_t {
        Search = 0u,
        CollectSync = 1u,
        Locked = 2u,
    };

    void feed_bit(uint8_t raw_bit);
    void emit_packet(const uint8_t* raw, uint8_t len);
    void decode_fields(const uint8_t* raw, uint8_t len, Packet& pkt) const;

    PacketCallback cb_{nullptr};
    void* cb_ctx_{nullptr};

    complex16_t ch_ring_[32]{};
    uint8_t ch_wr_{0u};

    int32_t agc_gain_q8_{256};

    uint32_t phase_acc_q32_{0u};
    int32_t freq_step_q32_{0};

    complex16_t prev_derot_{0, 0};
    int32_t coarse_re_{0};
    int32_t coarse_im_{0};
    uint32_t coarse_pwr_{0u};
    uint16_t coarse_cnt_{0u};

    complex16_t lpf_ring_[32]{};
    uint8_t lpf_wr_{0u};

    complex16_t sym_ring_[16]{};
    uint8_t sym_wr_{0u};

    int32_t soft_ring_[8]{};
    uint8_t soft_wr_{0u};

    int32_t mu_q16_{0};
    int32_t prev_soft_{0};

    uint64_t pwr_acc_{0u};
    uint16_t pwr_cnt_{0u};
    uint32_t sig_acc_{1u};
    uint32_t err_acc_{1u};

    int8_t rssi_dbm_{-120};
    int8_t snr_db_{0};

    State state_{State::Search};
    bool invert_{false};
    bool lsb_first_{false};
    uint32_t sync_sr_{0u};
    uint8_t rx_buf_[24]{};
    uint8_t rx_bytes_{0u};
    uint8_t cur_byte_{0u};
    uint8_t bit_cnt_{0u};
    uint8_t bad_streak_{0u};
    uint8_t last_sat_id_{0u};
    uint8_t last_dcn_{0u};
    uint16_t pkts_ok_{0u};
    uint16_t pkts_bad_{0u};
};

}

#endif
