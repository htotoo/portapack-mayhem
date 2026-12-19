#ifndef __UI_ORBCOMM_RX_HPP__
#define __UI_ORBCOMM_RX_HPP__

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

#include "app_settings.hpp"
#include "baseband_api.hpp"
#include "event_m0.hpp"
#include "file.hpp"
#include "file_path.hpp"
#include "message.hpp"
#include "orbcomm_defs.hpp"
#include "radio_state.hpp"
#include "recent_entries.hpp"
#include "rtc_time.hpp"
#include "ui_freq_field.hpp"
#include "ui_navigation.hpp"
#include "ui_receiver.hpp"
#include "ui_widget.hpp"

namespace ui::external_app::orbcomm_rx {

struct OrbcommEntry {
    using Key = uint16_t;
    static constexpr Key invalid_key = 0xFFFFu;

    Key entry_key{0u};
    uint32_t freq_hz{orbcomm::kDefaultFreqHz};
    int32_t doppler_hz{0};
    uint32_t ephem_ts{0u};
    int16_t pos_x_km{0};
    int16_t pos_y_km{0};
    int16_t pos_z_km{0};
    int16_t alt_km{0};
    int16_t lat_deg_x100{0};
    int16_t lon_deg_x100{0};
    uint16_t mfc{0u};
    uint16_t age_sec{0u};
    uint16_t total_pkts{0u};
    uint16_t cnt_sync{0u};
    uint16_t cnt_ephem{0u};
    uint16_t cnt_dl{0u};
    uint16_t cnt_ul{0u};
    uint16_t cnt_msg{0u};
    uint16_t cnt_fill{0u};
    uint8_t sat_id{0u};
    uint8_t dcn{0u};
    int8_t rssi_dbm{-120};
    int8_t snr_db{0};
    uint8_t last_type{0u};
    uint8_t last_len{0u};
    uint8_t flags{0u};
    uint8_t dl_count{0u};
    uint8_t dl_vals[6]{};
    uint8_t ul_count{0u};
    uint8_t ul_vals[6]{};
    uint8_t last_raw[24]{};

    OrbcommEntry()
        : OrbcommEntry{0u} {}

    explicit OrbcommEntry(Key k)
        : entry_key{k} {}

    Key key() const {
        return entry_key;
    }

    static constexpr Key make_key(uint8_t sat_id, uint8_t ch_idx) {
        return (sat_id != 0u)
                   ? static_cast<uint16_t>(sat_id)
                   : static_cast<uint16_t>(0x100u | ch_idx);
    }
};

using OrbcommEntries = RecentEntries<OrbcommEntry>;
using OrbcommEntriesView = RecentEntriesView<OrbcommEntries>;

class OrbcommSignalBar : public Widget {
   public:
    explicit OrbcommSignalBar(Rect parent_rect)
        : Widget{parent_rect} {}

    void set_rssi(int8_t dbm);
    void reset_peak();
    void paint(Painter& painter) override;

   private:
    int8_t rssi_dbm_{-120};
    int8_t peak_dbm_{-120};
    uint8_t peak_hold_{0u};
};

class OrbcommDetailView : public View {
   public:
    std::function<void(void)> on_close{};
    std::function<void(const OrbcommEntry&)> on_log_entry{};

    explicit OrbcommDetailView(NavigationView& nav);
    OrbcommDetailView(const OrbcommDetailView&) = delete;
    OrbcommDetailView& operator=(const OrbcommDetailView&) = delete;

    void set_entry(const OrbcommEntry& entry, bool reset_bar);
    void update_signal(int8_t rssi_dbm, int32_t doppler_hz, int8_t snr_db, bool locked);
    const OrbcommEntry& entry() const { return entry_; }

    void focus() override;

   private:
    void refresh_fields();

    NavigationView& nav_;
    OrbcommEntry entry_{};
    bool live_locked_{false};

    Text text_hdr{{UI_POS_X(0), 0, UI_POS_MAXWIDTH, 16}, ""};
    Text text_rf{{UI_POS_X(0), 18, UI_POS_MAXWIDTH, 16}, ""};
    Text text_xyz{{UI_POS_X(0), 34, UI_POS_MAXWIDTH, 16}, ""};
    Text text_geo{{UI_POS_X(0), 50, UI_POS_MAXWIDTH, 16}, ""};
    Text text_dl{{UI_POS_X(0), 66, UI_POS_MAXWIDTH, 16}, ""};
    Text text_ul{{UI_POS_X(0), 82, UI_POS_MAXWIDTH, 16}, ""};
    Text text_cnt{{UI_POS_X(0), 100, UI_POS_MAXWIDTH, 16}, ""};
    Text text_last{{UI_POS_X(0), 116, UI_POS_MAXWIDTH, 16}, ""};
    Text text_hex1{{UI_POS_X(0), 132, UI_POS_MAXWIDTH, 16}, ""};
    Text text_hex2{{UI_POS_X(0), 148, UI_POS_MAXWIDTH, 16}, ""};

    OrbcommSignalBar signal_bar{
        {UI_POS_X(0), 170, UI_POS_MAXWIDTH, 14}};

    Text text_info{{UI_POS_X(0), 192, UI_POS_MAXWIDTH, 16}, "SDPSK 4800bps Fletcher-16"};

    Button button_log{
        {UI_POS_X(0), 236, UI_POS_WIDTH(12), 28},
        "Log CSV"};

    Button button_back{
        {UI_POS_X(18), 236, UI_POS_WIDTH(12), 28},
        "Back"};
};

class OrbcommRxView : public View {
   public:
    explicit OrbcommRxView(NavigationView& nav);
    ~OrbcommRxView();

    OrbcommRxView(const OrbcommRxView&) = delete;
    OrbcommRxView& operator=(const OrbcommRxView&) = delete;

    void set_parent_rect(const Rect new_parent_rect) override;
    void paint(Painter& painter) override;
    void focus() override;

    std::string title() const override { return "ORBCOMM RX"; }

   private:
    static constexpr size_t kMaxEntries = 48u;
    static constexpr Dim kHeaderHeight = 4 * 16;

    void configure_baseband(bool reset_sync);
    void tune_freq(uint32_t hz);
    void advance_scan();
    void update_status_bar();
    void sort_entries();
    void log_entry_csv(const OrbcommEntry& entry);
    void set_list_hidden(bool hide);

    void on_orbcomm_packet(const orbcomm::Packet& pkt);
    void on_telemetry(const OrbcommTelemetryMessage& msg);
    void on_tick_second();
    void on_show_list();
    void on_show_detail(const OrbcommEntry& entry);

    NavigationView& nav_;

    RxRadioState radio_state_{
        orbcomm::kDefaultFreqHz,
        orbcomm::kBw,
        orbcomm::kFs,
        ReceiverModel::Mode::NarrowbandFMAudio};

    uint8_t chan_idx_{0u};
    uint8_t sort_idx_{0u};
    bool logging_enabled_{false};
    int8_t squelch_dbm_{-116};

    app_settings::SettingsManager settings_{
        "rx_orbcomm",
        app_settings::Mode::RX,
        {
            {"chan"sv, &chan_idx_},
            {"sort"sv, &sort_idx_},
            {"log"sv, &logging_enabled_},
        }};

    bool locked_detail_{false};
    bool syncing_freq_{false};
    bool header_written_{false};
    bool scan_active_{true};
    uint8_t scan_ch_{0u};
    uint8_t scan_dwell_{0u};
    uint16_t tune_gen_{0u};
    uint32_t cur_freq_hz_{orbcomm::kDefaultFreqHz};

    int8_t live_rssi_dbm_{-120};
    int8_t live_snr_db_{0};
    bool live_locked_{false};
    uint16_t pkts_ok_{0u};
    uint16_t pkts_bad_{0u};
    int32_t live_doppler_hz_{0};
    char last_status_buf_[28]{};
    SignalToken signal_token_tick_second_{};

    OrbcommEntries entries_{};
    RecentEntriesColumns columns_{{
        {"SAT", 3},
        {"FREQ", 7},
        {"TP", 4},
        {"PKT", 4},
        {"RSSI", 4},
        {"AG", 3},
    }};
    OrbcommEntriesView recent_entries_view{columns_, entries_};
    OrbcommDetailView detail_view{nav_};

    OptionsField field_chan{
        {UI_POS_X(0), UI_POS_Y(0)},
        5,
        {
            {"SCAN ", 0},
            {"CH01 ", 1},
            {"CH02 ", 2},
            {"CH03 ", 3},
            {"CH04 ", 4},
            {"CH05 ", 5},
            {"CH06 ", 6},
            {"CH07 ", 7},
            {"CH08 ", 8},
            {"CH09 ", 9},
            {"CH10 ", 10},
            {"CH11 ", 11},
            {"CH12 ", 12},
            {"CH13 ", 13},
        }};

    RFAmpField field_rf_amp{
        {UI_POS_X(6), UI_POS_Y(0)}};
    LNAGainField field_lna{
        {UI_POS_X(9), UI_POS_Y(0)}};
    VGAGainField field_vga{
        {UI_POS_X(13), UI_POS_Y(0)}};

    Text label_sq{
        {UI_POS_X(18), UI_POS_Y(0), UI_POS_WIDTH(2), UI_POS_HEIGHT(1)},
        "SQ"};
    NumberField field_squelch{
        {UI_POS_X(20), UI_POS_Y(0)},
        4,
        {-120, -40},
        4,
        ' '};

    RxFrequencyField field_freq{
        {UI_POS_X(0), UI_POS_Y(1)},
        nav_};
    Text text_doppler{
        {UI_POS_X(11), UI_POS_Y(1), UI_POS_WIDTH(19), UI_POS_HEIGHT(1)},
        ""};

    OptionsField field_sort{
        {UI_POS_X(0), UI_POS_Y(2)},
        4,
        {
            {"Age", 0},
            {"SAT", 1},
            {"RSSI", 2},
        }};
    Button button_log{
        {UI_POS_X(6), UI_POS_Y(2), UI_POS_WIDTH(6), UI_POS_HEIGHT(1)},
        "Log:N"};
    Button button_clear{
        {UI_POS_X(14), UI_POS_Y(2), UI_POS_WIDTH(7), UI_POS_HEIGHT(1)},
        "Clear"};

    Text text_status{
        {UI_POS_X(0), UI_POS_Y(3), UI_POS_WIDTH(22), UI_POS_HEIGHT(1)},
        ""};
    OrbcommSignalBar status_bar{
        {UI_POS_X(22), UI_POS_Y(3) + 3, UI_POS_WIDTH(8), 10}};

    MessageHandlerRegistration message_handler_pkt{
        Message::ID::OrbcommPacket,
        [this](const Message* const p) {
            const auto& msg = *reinterpret_cast<const OrbcommPacketMessage*>(p);
            if (msg.tune_gen == tune_gen_) {
                on_orbcomm_packet(msg.pkt);
            }
        }};

    MessageHandlerRegistration message_handler_telem{
        Message::ID::OrbcommTelemetry,
        [this](const Message* const p) {
            const auto& msg = *reinterpret_cast<const OrbcommTelemetryMessage*>(p);
            if (msg.tune_gen == tune_gen_) {
                on_telemetry(msg);
            }
        }};
};

}  // namespace ui::external_app::orbcomm_rx

#endif
