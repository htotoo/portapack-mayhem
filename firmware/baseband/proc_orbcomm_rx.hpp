#ifndef __PROC_ORBCOMM_RX_HPP__
#define __PROC_ORBCOMM_RX_HPP__

#include <array>
#include <cstddef>
#include <cstdint>

#include "baseband_processor.hpp"
#include "baseband_thread.hpp"
#include "dsp_decimate.hpp"
#include "message.hpp"
#include "orbcomm_defs.hpp"
#include "orbcomm_dsp.hpp"

class OrbcommRxProcessor : public BasebandProcessor {
   public:
    OrbcommRxProcessor();

    OrbcommRxProcessor(const OrbcommRxProcessor&) = delete;
    OrbcommRxProcessor& operator=(const OrbcommRxProcessor&) = delete;

    static void* operator new(size_t size);
    static void operator delete(void* ptr) noexcept;

    void execute(const buffer_c8_t& buffer) override;
    void on_message(const Message* const message) override;

   private:
    static constexpr size_t baseband_fs = orbcomm::kFs;

    static void on_packet_cb(const orbcomm::Packet& pkt, void* ctx);
    void handle_packet(const orbcomm::Packet& pkt);
    void publish_telemetry();

    std::array<complex16_t, 512> dst{};
    const buffer_c16_t dst_buffer{
        dst.data(),
        dst.size()};

    dsp::decimate::FIRC8xR16x24FS4Decim8 decim_0{};
    dsp::decimate::FIRC16xR16x32Decim8 decim_1{};
    orbcomm::Demodulator demod{};

    int8_t squelch_dbm{-116};
    uint16_t tune_gen{0u};
    uint32_t telemetry_blocks{0u};
    bool configured{false};
    RxFs4Direction fs4_dir_{RxFs4Direction::Down};

    BasebandThread baseband_thread{
        baseband_fs,
        this,
        baseband::Direction::Receive,
        false};
};

#endif
