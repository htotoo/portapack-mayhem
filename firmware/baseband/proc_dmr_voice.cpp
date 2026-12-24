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

// DMR voice receiver: PHY processing on the RX thread, AMBE+2 vocoder on the event loop.

#include "baseband_processor.hpp"
#include "baseband_thread.hpp"
#include "dmr/dmr_phy.hpp"
#include "dmr/dmr_proto.hpp"
#include "dmr/dmr_vocoder.hpp"
#include "dsp_decimate.hpp"
#include "dsp_fir_taps.hpp"
#include "event_m4.hpp"
#include "gpdma.hpp"
#include "i2s.hpp"
#include "portapack_dma.hpp"
#include "portapack_shared_memory.hpp"

#include <algorithm>
#include <cstring>

namespace {

constexpr uint32_t sample_rate = 2457600;
constexpr unsigned pcm_capacity = 640;
constexpr unsigned frame_samples = 160;
constexpr unsigned audio_block = 32;
constexpr unsigned phy_samples_per_buffer = 2048 / 128;
constexpr unsigned max_bridged_buffers = 4;
constexpr int32_t max_gain = 4 * 256;  // Q8

// Symmetric 32-tap decimation filters (half-taps, scaled for Q16 accumulate):
// decim1: 307.2->38.4 kHz (2 * taps_16k0_decim_1[0..15]), channel: 38.4->19.2 kHz.
constexpr int16_t decim1_half_taps[16] = {
    -52,
    -250,
    -360,
    -550,
    -684,
    -718,
    -572,
    -180,
    500,
    1466,
    2674,
    4022,
    5376,
    6578,
    7480,
    7964,
};
constexpr int16_t channel_half_taps[16] = {
    -65,
    -202,
    -151,
    217,
    540,
    131,
    -857,
    -1050,
    504,
    2253,
    1206,
    -2807,
    -4874,
    725,
    13200,
    23858,
};

constexpr auto& audio_channel = lpc43xx::gpdma::channels[portapack::i2s0_tx_gpdma_channel_number];

struct FirState {
    alignas(4) complex16_t hist[32]{};
    unsigned pos{0};
};

// Grouped in one struct so Thumb-2 accesses all audio/queue/FIR fields from a single base pointer.
struct AudioState {
    uint32_t audio_epoch{0};
    uint32_t decoder_epoch{0};
    uint16_t q_head{0};
    uint16_t q_tail{0};
    uint16_t pcm_head{0};
    uint16_t pcm_tail{0};
    uint16_t pcm_count{0};
    uint16_t pcm_consumed{0};
    uint8_t pcm_phase{0};
    bool pcm_playing{false};
    bool pcm_wake{false};
    int32_t pcm_prev{0};
    int32_t pcm_next{0};
    int32_t gain_cut{0};  // how far the audio gain is below max_gain
    alignas(4) lpc43xx::gpdma::channel::LLI lli[2]{};
    alignas(4) uint32_t dma_buf[2][audio_block]{};
    uint8_t ambe_queue[16][9]{};
    alignas(4) int16_t pcm_ring[pcm_capacity]{};
    alignas(4) complex16_t decim_scratch[256]{};
    FirState decim1{};
    FirState chan{};
} aud{};

dmr::PhyRx phy_rx;

size_t decim_sym32(const complex16_t* in, size_t count, unsigned stride, FirState& st, const int16_t half_taps[16], complex16_t* out) {
    size_t n = 0;
    unsigned pos = st.pos;
    for (size_t i = 0; i < count; ++i) {
        st.hist[pos] = in[i];
        if ((i & (stride - 1u)) == (stride - 1u)) {
            int32_t acc_i = 16384;
            int32_t acc_q = 16384;
            unsigned fwd = pos;
            unsigned bwd = (pos + 1u) & 31u;
            for (unsigned t = 0; t < 16u; ++t) {
                const int32_t tap = half_taps[t];
                acc_i += (tap * (static_cast<int32_t>(st.hist[fwd].real()) + st.hist[bwd].real())) >> 1;
                acc_q += (tap * (static_cast<int32_t>(st.hist[fwd].imag()) + st.hist[bwd].imag())) >> 1;
                fwd = (fwd - 1u) & 31u;
                bwd = (bwd + 1u) & 31u;
            }
            out[n++] = {static_cast<int16_t>(__SSAT(acc_i >> 15, 16)),
                        static_cast<int16_t>(__SSAT(acc_q >> 15, 16))};
        }
        pos = (pos + 1u) & 31u;
    }
    st.pos = pos;
    return n;
}

void on_audio_irq() {
    auto& a = aud;
    uint32_t* out = a.dma_buf[audio_channel.next_lli() - &a.lli[0]];
    for (unsigned i = 0; i < audio_block; ++i) {
        if (a.pcm_phase == 0) {
            if (!a.pcm_playing && a.pcm_count == pcm_capacity) a.pcm_playing = true;
            a.pcm_prev = a.pcm_next;
            if (a.pcm_playing && a.pcm_count) {
                a.pcm_next = a.pcm_ring[a.pcm_tail];
                if (++a.pcm_tail == pcm_capacity) a.pcm_tail = 0;
                --a.pcm_count;
                if (++a.pcm_consumed == frame_samples) {
                    a.pcm_consumed = 0;
                    a.pcm_wake = true;
                }
            } else {
                a.pcm_next = 0;
                a.pcm_playing = false;
            }
        }
        const int16_t val = static_cast<int16_t>(
            a.pcm_prev + (a.pcm_next - a.pcm_prev) * static_cast<int32_t>(a.pcm_phase + 1u) / 3);
        if (++a.pcm_phase == 3u) a.pcm_phase = 0;
        out[i] = static_cast<uint16_t>(val) * 0x10001u;
    }
    if (a.pcm_wake) {
        a.pcm_wake = false;
        EventDispatcher::events_flag_isr(EVT_MASK_SPECTRUM);
    }
}

void on_audio_error() {
    audio_channel.disable();
}

class DmrVoiceProcessor : public BasebandProcessor {
   public:
    DmrVoiceProcessor() {
        aud.decoder_epoch = ~0u;
        dmr_vocoder::init();
        decim0_.configure(taps_16k0_decim_0.taps);
        phy_rx.init(on_burst_cb, this);

        const lpc43xx::gpdma::channel::Control ctrl{
            .transfersize = audio_block, .sbsize = 4, .dbsize = 4, .swidth = 2, .dwidth = 2, .s = 0, .d = 1, .si = 1, .di = 0, .prot1 = 0, .prot2 = 0, .prot3 = 0, .i = 1};
        for (unsigned i = 0; i < 2u; ++i) {
            aud.lli[i].srcaddr = reinterpret_cast<uint32_t>(aud.dma_buf[i]);
            aud.lli[i].destaddr = reinterpret_cast<uint32_t>(&LPC_I2S0->TXFIFO);
            aud.lli[i].lli = reinterpret_cast<uint32_t>(&aud.lli[1u - i]);
            aud.lli[i].control = ctrl;
        }
        const lpc43xx::gpdma::channel::Config cfg{
            .e = 0, .srcperipheral = 0xa, .destperipheral = 0xa, .flowcntrl = lpc43xx::gpdma::FlowControl::MemoryToPeripheral_DMAControl, .ie = 1, .itc = 1, .l = 0, .a = 0, .h = 0};
        audio_channel.set_handlers(on_audio_irq, on_audio_error);
        audio_channel.configure(aud.lli[0], cfg);
        audio_channel.enable();

        baseband_thread_.start();
    }

    ~DmrVoiceProcessor() {
        audio_channel.disable();
        lpc43xx::i2s::i2s0::tx_mute();
    }

    void on_message(const Message* message) override {
        if (message->id == Message::ID::UpdateSpectrum) service_vocoder();
        if (message->id == Message::ID::DmrVoiceConfigure) reset_requested_ = true;
    }

    void execute(const buffer_c8_t& buffer) override {
        chSysLock();
        const bool do_reset = reset_requested_;
        reset_requested_ = false;
        chSysUnlock();
        if (do_reset) {
            reset_all();
            report_samples_ = 0;
            settling_ = sample_rate / 50;
        }

        // A late buffer costs 16 PHY samples. Fill the gap to keep the timeslot
        // timing: the FEC copes with four lost symbols, a full reset loses the call.
        const uint16_t missed = shared_memory.m4_buffer_missed;
        const uint16_t lost = missed - previous_missed_;
        previous_missed_ = missed;
        if (lost > max_bridged_buffers)
            reset_all();
        else if (!settling_)
            for (unsigned i = 0; i < lost * phy_samples_per_buffer; ++i)
                phy_rx.process_sample(0, 0);

        const buffer_c16_t dst{aud.decim_scratch, 256};
        const auto a = decim0_.execute(buffer, dst);
        const size_t b_count = decim_sym32(a.p, a.count, 8u, aud.decim1, decim1_half_taps, aud.decim_scratch);
        const size_t c_count = decim_sym32(aud.decim_scratch, b_count, 2u, aud.chan, channel_half_taps, aud.decim_scratch);

        if (silence_samples_ < sample_rate / 2) {
            silence_samples_ += buffer.count;
            if (silence_samples_ >= sample_rate / 2) reset_voice();
        }
        age_ = age_ < sample_rate ? age_ + buffer.count : sample_rate;

        if (settling_)
            settling_ = settling_ > buffer.count ? settling_ - buffer.count : 0;
        else
            for (size_t i = 0; i < c_count; ++i)
                phy_rx.process_sample(aud.decim_scratch[i].real(), aud.decim_scratch[i].imag());

        report_samples_ += buffer.count;
        chSysLock();
        const bool audio_active = aud.q_head != aud.q_tail || aud.pcm_count || aud.pcm_playing || aud.pcm_prev || aud.pcm_next;
        chSysUnlock();

        if (report_samples_ >= sample_rate / 2 || audio_active != last_audio_active_) {
            if (report_samples_ >= sample_rate / 2) report_samples_ -= sample_rate / 2;
            last_audio_active_ = audio_active;

            DmrVoiceStatusMessage status;
            status.ready = true;
            if (age_ >= sample_rate / 2) color_code_ = -1;
            status.recent = color_code_ >= 0;
            status.color_code = color_code_;
            status.kind = kind_;
            status.ids_valid = call_.valid && status.recent;
            status.source_id = call_.source;
            status.destination_id = call_.destination;
            status.private_call = call_.private_call;
            status.audio_active = audio_active;
            status.encrypted = call_.encrypted;
            status.options = call_.options;
            if (selected_phase_ && !(kind_ & 1u)) status.slot = slot_votes_ < 0 ? selected_phase_ ^ 3u : selected_phase_;
            call_.alias_text(status.alias, sizeof(status.alias));
            shared_memory.application_queue.push(status);
        }
    }

   private:
    void reset_audio() {
        chSysLock();
        auto& a = aud;
        ++a.audio_epoch;
        a.q_head = a.q_tail = 0;
        a.pcm_head = a.pcm_tail = a.pcm_count = a.pcm_consumed = 0;
        a.pcm_phase = 0;
        a.pcm_playing = a.pcm_wake = false;
        a.pcm_prev = a.pcm_next = 0;
        std::memset(a.dma_buf, 0, sizeof(a.dma_buf));
        selected_phase_ = 0;
        chSysUnlock();
    }

    void reset_voice() {
        call_.reset();
        silence_samples_ = sample_rate / 2;
        reset_audio();
    }

    void reset_all() {
        phy_rx.reset();
        reset_voice();
        age_ = sample_rate;
        color_code_ = -1;
        kind_ = 0;
    }

    static void on_burst_cb(void* ctx, const dmr::Burst& b) {
        auto& self = *static_cast<DmrVoiceProcessor*>(ctx);
        // During a call, do not let the other timeslot overwrite the status.
        if (b.has_sync && (!self.selected_phase_ || self.selected_phase_ == b.timeslot)) self.kind_ = b.sync_kind;
        self.age_ = 0;

        // The receiver numbers the timeslots in the order it finds them, the CACH of a
        // repeater tells which one is really slot 1. Take a vote to ride out bit errors.
        if (b.cach_bit(4) == b.timeslot - 1u) {
            if (self.slot_votes_ < 8) ++self.slot_votes_;
        } else {
            if (self.slot_votes_ > -8) --self.slot_votes_;
        }

        const bool voice_sync = b.has_sync && (b.sync_kind == dmr::SYNC_MS_VOICE || b.sync_kind == dmr::SYNC_BS_VOICE);
        if (b.has_sync && !voice_sync) {
            unsigned cc = 0, type = 0;
            const bool slot_ok = dmr::slot_type_decode(b, cc, type);
            if (slot_ok) self.color_code_ = static_cast<int16_t>(cc);
            if (self.selected_phase_ && self.selected_phase_ != b.timeslot) return;
            self.reset_voice();
            if (slot_ok) self.call_.header(b, type);
            if (self.call_.valid) {
                self.selected_phase_ = b.timeslot;
                self.last_sample_ = b.first_sample_index;
            }
            self.silence_samples_ = 0;
            return;
        }

        dmr::Emb emb{};
        const bool emb_ok = !b.has_sync && dmr::emb_decode(b, emb);
        if (emb_ok) self.color_code_ = emb.color_code;

        if (voice_sync && (!self.selected_phase_ || (self.call_.encrypted && self.selected_phase_ != b.timeslot) || (b.first_sample_index - self.last_sample_) > 2304u)) {
            if (self.selected_phase_) self.call_.reset();
            self.reset_audio();
            self.selected_phase_ = b.timeslot;
            self.call_.select(self.selected_phase_);
        }

        if (!self.selected_phase_ || self.selected_phase_ != b.timeslot) return;
        if (voice_sync) self.call_.boundary();

        if (!b.has_sync) {
            if (!emb_ok) {
                self.call_.boundary();
                return;
            }
            self.call_.embedded(emb);
            if (emb.privacy) self.call_.encrypted = true;
        }

        self.silence_samples_ = 0;
        self.last_sample_ = b.first_sample_index;
        if (self.call_.encrypted) return;  // only noise without the key

        uint8_t payload[27];
        dmr::voice_burst_extract(b, payload);
        chSysLock();
        if (static_cast<uint16_t>(aud.q_head - aud.q_tail) <= 6u) {
            for (unsigned i = 0; i < 3u; ++i)
                std::memcpy(aud.ambe_queue[(aud.q_head++) & 15u], payload + i * 9u, 9u);
        }
        chSysUnlock();
        EventDispatcher::events_flag(EVT_MASK_SPECTRUM);
    }

    static void service_vocoder() {
        auto& a = aud;
        while (true) {
            uint8_t frame[9];
            chSysLock();
            if (a.q_head == a.q_tail || (pcm_capacity - a.pcm_count) < frame_samples) {
                chSysUnlock();
                return;
            }
            const uint32_t gen = a.audio_epoch;
            std::memcpy(frame, a.ambe_queue[(a.q_tail++) & 15u], 9u);
            chSysUnlock();

            if (a.decoder_epoch != gen) {
                dmr_vocoder::reset();
                a.decoder_epoch = gen;
                a.gain_cut = 0;
            }

            uint8_t bits[8];
            int16_t samples[frame_samples]{};
            if (dmr::ambe_decode(frame, bits) >= 0) {
                dmr_vocoder::decode(bits, samples);
                // Up to 4x gain. Cut at once for loud speech so that it does not clip, and
                // recover over seconds so that pauses do not pump the level.
                int32_t peak = 1;
                for (const int32_t s : samples) peak = std::max(peak, s < 0 ? -s : s);
                const int32_t gain = std::min(max_gain - std::max<int32_t>(a.gain_cut - 4, 0), 30000 * 256 / peak);
                a.gain_cut = max_gain - gain;
                for (auto& s : samples) s = static_cast<int16_t>((s * gain) >> 8);
            } else {
                a.decoder_epoch = ~0u;
            }

            chSysLock();
            if (gen == a.audio_epoch && (pcm_capacity - a.pcm_count) >= frame_samples) {
                for (unsigned i = 0; i < frame_samples; ++i) {
                    a.pcm_ring[a.pcm_head] = samples[i];
                    if (++a.pcm_head == pcm_capacity) a.pcm_head = 0;
                }
                a.pcm_count += frame_samples;
            }
            chSysUnlock();
        }
    }

    volatile bool reset_requested_{true};
    int16_t color_code_ = -1;
    uint8_t kind_ = 0;
    uint8_t selected_phase_ = 0;
    int8_t slot_votes_ = 0;  // below 0: timeslot 1 and 2 are the other way around
    bool last_audio_active_ = false;
    uint16_t previous_missed_ = 0;
    uint32_t report_samples_ = 0;
    uint32_t age_ = sample_rate;
    uint32_t settling_ = 0;
    uint32_t last_sample_ = 0;
    unsigned silence_samples_ = sample_rate / 2;
    dmr::CallInfo call_{};
    dsp::decimate::FIRC8xR16x24FS4Decim8 decim0_{};
    BasebandThread baseband_thread_{sample_rate, this, baseband::Direction::Receive, false};
};

}  // namespace

int main() {
    EventDispatcher dispatcher{std::make_unique<DmrVoiceProcessor>()};
    dispatcher.run();
    return 0;
}
