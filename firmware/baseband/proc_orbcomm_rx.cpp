#include "proc_orbcomm_rx.hpp"

#include "dsp_fir_taps.hpp"
#include "event_m4.hpp"
#include "portapack_shared_memory.hpp"

namespace {

alignas(8) uint8_t orbcomm_processor_storage[sizeof(OrbcommRxProcessor)];

}

void* OrbcommRxProcessor::operator new(size_t) {
    return orbcomm_processor_storage;
}

void OrbcommRxProcessor::operator delete(void*) noexcept {
}

OrbcommRxProcessor::OrbcommRxProcessor() {
    decim_0.configure(taps_12k5_decim_0.taps);
    decim_1.configure(taps_12k5_decim_1.taps);
    demod.reset();
    demod.set_callback(&OrbcommRxProcessor::on_packet_cb, this);
    baseband_thread.start();
}

void OrbcommRxProcessor::on_packet_cb(const orbcomm::Packet& pkt, void* ctx) {
    static_cast<OrbcommRxProcessor*>(ctx)->handle_packet(pkt);
}

void OrbcommRxProcessor::handle_packet(const orbcomm::Packet& pkt) {
    if (!configured) {
        return;
    }
    const OrbcommPacketMessage msg{pkt, tune_gen};
    shared_memory.application_queue.push(msg);
}

void OrbcommRxProcessor::execute(const buffer_c8_t& buffer) {
    if (!configured) {
        return;
    }

    const auto decim_0_out = decim_0.execute(buffer, dst_buffer);
    const auto decim_1_out = decim_1.execute(decim_0_out, dst_buffer);

    for (size_t i = 0u; i < decim_1_out.count; ++i) {
        demod.process_sample(decim_1_out.p[i]);
    }

    ++telemetry_blocks;
    if (telemetry_blocks >= 180u) {
        telemetry_blocks = 0u;
        publish_telemetry();
    }
}

void OrbcommRxProcessor::on_message(const Message* const message) {
    if (message->id == Message::ID::RxFs4Config) {
        const auto dir = static_cast<const RxFs4ConfigMessage*>(message)->direction;
        if (dir != fs4_dir_) {
            fs4_dir_ = dir;
            using Shift = dsp::decimate::FIRC8xR16x24FS4Decim8::Shift;
            decim_0.configure(
                taps_12k5_decim_0.taps,
                dsp::decimate::c8_to_c32_sat_scalar,
                (dir == RxFs4Direction::Up) ? Shift::Up : Shift::Down);
        }
    } else if (message->id == Message::ID::OrbcommRxConfigure) {
        const auto& cfg = *reinterpret_cast<const OrbcommRxConfigureMessage*>(message);
        squelch_dbm = cfg.squelch_dbm;
        tune_gen = cfg.tune_gen;
        if (cfg.reset_sync || !configured) {
            demod.reset();
            demod.set_callback(&OrbcommRxProcessor::on_packet_cb, this);
            configured = true;
        }
    }
}

void OrbcommRxProcessor::publish_telemetry() {
    const OrbcommTelemetryMessage msg{
        demod.doppler_hz(),
        demod.pkts_ok(),
        demod.pkts_bad(),
        tune_gen,
        demod.rssi_dbm(),
        demod.snr_db(),
        static_cast<uint8_t>(demod.is_locked() ? 1u : 0u)};
    shared_memory.application_queue.push(msg);
}

int main() {
    EventDispatcher event_dispatcher{std::make_unique<OrbcommRxProcessor>()};
    event_dispatcher.run();
    return 0;
}
