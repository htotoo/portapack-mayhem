#include "ui_orbcomm_rx.hpp"

#include <cstring>

#include "lpc43xx_cpp.hpp"
#include "portapack.hpp"
#include "portapack_persistent_memory.hpp"
#include "portapack_shared_memory.hpp"
#include "spi_image.hpp"

using namespace portapack;

namespace ui::external_app::orbcomm_rx {

namespace {

constexpr uint8_t kNumChannels = 13u;

constexpr uint32_t kOrbcommFreqs[kNumChannels] = {
    137200000u,
    137225000u,
    137250000u,
    137287500u,
    137312500u,
    137440000u,
    137460000u,
    137560000u,
    137662500u,
    137687500u,
    137712500u,
    137737500u,
    137800000u,
};

[[gnu::noinline]] void set_text_cstr(Text& widget, const char* str) {
    widget.set(str);
}

[[gnu::noinline]] void set_btn_cstr(Button& widget, const char* str) {
    widget.set_text(str);
}

char* append_str(char* dst, const char* src) {
    while (*src != '\0') {
        *dst++ = *src++;
    }
    *dst = '\0';
    return dst;
}

char* append_uint(char* dst, uint32_t val, uint8_t min_width = 0u, char pad = ' ') {
    char tmp[12];
    uint8_t len = 0u;
    do {
        tmp[len++] = static_cast<char>('0' + (val % 10u));
        val /= 10u;
    } while (val > 0u && len < 11u);
    while (len < min_width) {
        *dst++ = pad;
        --min_width;
    }
    while (len > 0u) {
        *dst++ = tmp[--len];
    }
    *dst = '\0';
    return dst;
}

char* append_int(char* dst, int32_t val, uint8_t min_width = 0u, bool show_plus = false) {
    char tmp[14];
    char* q = tmp;
    if (val < 0) {
        *q++ = '-';
        val = -val;
    } else if (show_plus) {
        *q++ = '+';
    }
    q = append_uint(q, static_cast<uint32_t>(val));
    uint8_t len = static_cast<uint8_t>(q - tmp);
    while (len < min_width) {
        *dst++ = ' ';
        --min_width;
    }
    return append_str(dst, tmp);
}

char* append_hex8(char* dst, uint8_t val) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    *dst++ = kHex[(val >> 4) & 0xFu];
    *dst++ = kHex[val & 0xFu];
    *dst = '\0';
    return dst;
}

char* append_hex24(char* dst, uint32_t val) {
    dst = append_hex8(dst, static_cast<uint8_t>((val >> 16) & 0xFFu));
    dst = append_hex8(dst, static_cast<uint8_t>((val >> 8) & 0xFFu));
    return append_hex8(dst, static_cast<uint8_t>(val & 0xFFu));
}

char* append_deg_x100(char* dst, int16_t deg_x100) {
    if (deg_x100 < 0) {
        *dst++ = '-';
        deg_x100 = static_cast<int16_t>(-deg_x100);
    } else {
        *dst++ = '+';
    }
    const uint32_t v = static_cast<uint32_t>(deg_x100);
    dst = append_uint(dst, v / 100u);
    *dst++ = '.';
    return append_uint(dst, v % 100u, 2u, '0');
}

char* append_freq_mhz3(char* dst, uint32_t hz) {
    const uint32_t khz = hz / 1000u;
    dst = append_uint(dst, khz / 1000u, 3u, ' ');
    *dst++ = '.';
    return append_uint(dst, khz % 1000u, 3u, '0');
}

char* append_freq_mhz4(char* dst, uint32_t hz) {
    const uint32_t h100 = hz / 100u;
    dst = append_uint(dst, h100 / 10000u, 3u, ' ');
    *dst++ = '.';
    return append_uint(dst, h100 % 10000u, 4u, '0');
}

const char* type_tag4(uint8_t t) {
    switch (t) {
        case orbcomm::kTypeSync:
            return "SYNC";
        case orbcomm::kTypeEphemeris:
            return "EPHM";
        case orbcomm::kTypeDownlinkCh:
            return "DLCH";
        case orbcomm::kTypeUplinkCh:
            return "ULCH";
        case orbcomm::kTypePoll:
            return "POLL";
        case orbcomm::kTypeMessage:
            return "MSG ";
        case orbcomm::kTypeFill:
        case orbcomm::kTypeFillAlt:
            return "FILL";
        default:
            return "PKT ";
    }
}

uint8_t nearest_channel_idx(uint32_t hz) {
    uint8_t best = 0u;
    uint32_t best_diff = 0xFFFFFFFFu;
    for (uint8_t i = 0u; i < kNumChannels; ++i) {
        const uint32_t diff = (hz >= kOrbcommFreqs[i]) ? (hz - kOrbcommFreqs[i]) : (kOrbcommFreqs[i] - hz);
        if (diff < best_diff) {
            best_diff = diff;
            best = i;
        }
    }
    return best;
}

}  // namespace

void OrbcommSignalBar::set_rssi(int8_t dbm) {
    if (dbm < -120) dbm = -120;
    if (dbm > -30) dbm = -30;
    const int8_t prev_rssi = rssi_dbm_;
    const int8_t prev_peak = peak_dbm_;
    rssi_dbm_ = dbm;
    if (dbm >= peak_dbm_) {
        peak_dbm_ = dbm;
        peak_hold_ = 12u;
    } else if (peak_hold_ > 0u) {
        --peak_hold_;
    } else if (peak_dbm_ > dbm) {
        --peak_dbm_;
    }
    if (rssi_dbm_ != prev_rssi || peak_dbm_ != prev_peak) {
        set_dirty();
    }
}

void OrbcommSignalBar::reset_peak() {
    rssi_dbm_ = -120;
    peak_dbm_ = -120;
    peak_hold_ = 0u;
    set_dirty();
}

void OrbcommSignalBar::paint(Painter& painter) {
    const auto r = screen_rect();
    painter.draw_rectangle(r, Color::dark_grey());

    const Dim inner_w = r.width() - 2;
    const Dim inner_h = r.height() - 2;
    if (inner_w <= 2 || inner_h <= 0) {
        return;
    }

    int32_t clamped = rssi_dbm_;
    if (clamped < -120) clamped = -120;
    if (clamped > -30) clamped = -30;
    const Dim fill_w = static_cast<Dim>(((clamped + 120) * inner_w) / 90);

    Color bar_col = Color::red();
    if (clamped >= -75) {
        bar_col = Color::green();
    } else if (clamped >= -95) {
        bar_col = Color::yellow();
    }

    const Coord ix = r.left() + 1;
    const Coord iy = r.top() + 1;
    if (fill_w > 0) {
        painter.fill_rectangle({ix, iy, fill_w, inner_h}, bar_col);
    }
    if (fill_w < inner_w) {
        painter.fill_rectangle({ix + fill_w, iy, inner_w - fill_w, inner_h}, Color::black());
    }

    int32_t peak_c = peak_dbm_;
    if (peak_c < -120) peak_c = -120;
    if (peak_c > -30) peak_c = -30;
    const Dim pk_x = static_cast<Dim>(((peak_c + 120) * (inner_w - 2)) / 90);
    painter.fill_rectangle({ix + pk_x, iy, 2, inner_h}, Color::white());
}

OrbcommDetailView::OrbcommDetailView(NavigationView& nav)
    : nav_{nav} {
    add_children({
        &text_hdr,
        &text_rf,
        &text_xyz,
        &text_geo,
        &text_dl,
        &text_ul,
        &text_cnt,
        &text_last,
        &text_hex1,
        &text_hex2,
        &signal_bar,
        &text_info,
        &button_log,
        &button_back,
    });

    text_hdr.set_style(Theme::getInstance()->fg_cyan);
    text_last.set_style(Theme::getInstance()->fg_yellow);
    text_info.set_style(Theme::getInstance()->fg_medium);

    button_log.on_select = [this](Button&) {
        if (on_log_entry) {
            on_log_entry(entry_);
        }
    };

    button_back.on_select = [this](Button&) {
        if (on_close) {
            on_close();
        }
    };
}

void OrbcommDetailView::focus() {
    button_back.focus();
}

void OrbcommDetailView::set_entry(const OrbcommEntry& entry, bool reset_bar) {
    entry_ = entry;
    if (reset_bar) {
        signal_bar.reset_peak();
    }
    signal_bar.set_rssi(entry_.rssi_dbm);
    refresh_fields();
}

void OrbcommDetailView::update_signal(int8_t rssi_dbm, int32_t doppler_hz, int8_t snr_db, bool locked) {
    live_locked_ = locked;
    signal_bar.set_rssi(rssi_dbm);
    char buf[34];
    char* p = append_str(buf, "MFC:");
    p = append_uint(p, entry_.mfc);
    p = append_str(p, " DOP:");
    p = append_int(p, doppler_hz, 0u, true);
    p = append_str(p, " SNR:");
    p = append_int(p, snr_db);
    append_str(p, locked ? "dB*" : "dB");
    set_text_cstr(text_rf, buf);
}

void OrbcommDetailView::refresh_fields() {
    char buf[36];
    const auto& e = entry_;

    char* p = append_str(buf, "SAT:");
    p = append_uint(p, e.sat_id, 3u, '0');
    *p++ = ' ';
    p = append_freq_mhz4(p, e.freq_hz);
    p = append_str(p, "M DCN:");
    append_uint(p, e.dcn);
    set_text_cstr(text_hdr, buf);

    p = append_str(buf, "MFC:");
    p = append_uint(p, e.mfc);
    p = append_str(p, " DOP:");
    p = append_int(p, e.doppler_hz, 0u, true);
    p = append_str(p, " SNR:");
    p = append_int(p, e.snr_db);
    append_str(p, live_locked_ ? "dB*" : "dB");
    set_text_cstr(text_rf, buf);

    if ((e.flags & orbcomm::kFlagHasEphem) != 0u) {
        p = append_str(buf, "X:");
        p = append_int(p, e.pos_x_km, 0u, true);
        p = append_str(p, " Y:");
        p = append_int(p, e.pos_y_km, 0u, true);
        p = append_str(p, " Z:");
        p = append_int(p, e.pos_z_km, 0u, true);
        set_text_cstr(text_xyz, buf);

        if ((e.flags & orbcomm::kFlagHasGeo) != 0u) {
            p = append_str(buf, "ALT:");
            p = append_int(p, e.alt_km);
            p = append_str(p, "km ");
            p = append_deg_x100(p, e.lat_deg_x100);
            *p++ = ',';
            append_deg_x100(p, e.lon_deg_x100);
            set_text_cstr(text_geo, buf);
        } else {
            p = append_str(buf, "EPHEM TS: 0x");
            append_hex24(p, e.ephem_ts);
            set_text_cstr(text_geo, buf);
        }
    } else {
        set_text_cstr(text_xyz, "EPHEM: waiting for 0x22...");
        set_text_cstr(text_geo, "");
    }

    if (e.dl_count > 0u) {
        p = append_str(buf, "DL:");
        const uint8_t show = (e.dl_count > 3u) ? 3u : e.dl_count;
        for (uint8_t i = 0u; i < show; ++i) {
            *p++ = ' ';
            const uint32_t dl_hz = 137000000u + static_cast<uint32_t>(e.dl_vals[i]) * 2500u;
            p = append_freq_mhz3(p, dl_hz);
        }
        set_text_cstr(text_dl, buf);
    } else {
        set_text_cstr(text_dl, "DL: --");
    }

    if (e.ul_count > 0u) {
        p = append_str(buf, "UL:");
        const uint8_t show = (e.ul_count > 6u) ? 6u : e.ul_count;
        for (uint8_t i = 0u; i < show; ++i) {
            *p++ = ' ';
            p = append_hex8(p, e.ul_vals[i]);
        }
        set_text_cstr(text_ul, buf);
    } else {
        set_text_cstr(text_ul, "UL: --");
    }

    p = append_str(buf, "S:");
    p = append_uint(p, e.cnt_sync);
    p = append_str(p, " E:");
    p = append_uint(p, e.cnt_ephem);
    p = append_str(p, " D:");
    p = append_uint(p, e.cnt_dl);
    p = append_str(p, " U:");
    p = append_uint(p, e.cnt_ul);
    p = append_str(p, " M:");
    p = append_uint(p, e.cnt_msg);
    p = append_str(p, " F:");
    append_uint(p, e.cnt_fill);
    set_text_cstr(text_cnt, buf);

    p = append_str(buf, "LAST 0x");
    p = append_hex8(p, e.last_type);
    *p++ = ' ';
    p = append_str(p, type_tag4(e.last_type));
    p = append_str(p, " ");
    p = append_uint(p, e.last_len);
    p = append_str(p, "B ");
    p = append_int(p, e.rssi_dbm);
    append_str(p, "dBm");
    set_text_cstr(text_last, buf);

    p = buf;
    const uint8_t n1 = (e.last_len > 9u) ? 9u : e.last_len;
    for (uint8_t i = 0u; i < n1; ++i) {
        if (i > 0u) *p++ = ' ';
        p = append_hex8(p, e.last_raw[i]);
    }
    *p = '\0';
    set_text_cstr(text_hex1, buf);

    p = buf;
    if (e.last_len > 9u) {
        const uint8_t n2 = (e.last_len > 18u) ? 18u : e.last_len;
        for (uint8_t i = 9u; i < n2; ++i) {
            if (i > 9u) *p++ = ' ';
            p = append_hex8(p, e.last_raw[i]);
        }
    }
    *p = '\0';
    set_text_cstr(text_hex2, buf);
}

OrbcommRxView::OrbcommRxView(NavigationView& nav)
    : nav_{nav} {
    baseband::run_image(portapack::spi_flash::image_tag_orbcomm_rx);

    add_children({
        &field_chan,
        &field_rf_amp,
        &field_lna,
        &field_vga,
        &label_sq,
        &field_squelch,
        &field_freq,
        &text_doppler,
        &field_sort,
        &button_log,
        &button_clear,
        &text_status,
        &status_bar,
        &recent_entries_view,
        &detail_view,
    });

    detail_view.hidden(true);

    label_sq.set_style(Theme::getInstance()->fg_medium);
    text_status.set_style(Theme::getInstance()->fg_cyan);

    if (chan_idx_ > kNumChannels) chan_idx_ = 0u;
    if (sort_idx_ > 2u) sort_idx_ = 0u;

    field_chan.set_selected_index(chan_idx_, false);
    field_sort.set_selected_index(sort_idx_, false);
    field_squelch.set_value(squelch_dbm_, false);
    set_btn_cstr(button_log, logging_enabled_ ? "Log:Y" : "Log:N");

    field_chan.on_change = [this](size_t idx, OptionsField::value_t) {
        chan_idx_ = static_cast<uint8_t>(idx);
        if (chan_idx_ == 0u) {
            scan_active_ = true;
            scan_dwell_ = 0u;
            tune_freq(kOrbcommFreqs[scan_ch_]);
        } else {
            scan_active_ = false;
            tune_freq(kOrbcommFreqs[chan_idx_ - 1u]);
        }
    };

    field_squelch.on_change = [this](int32_t v) {
        squelch_dbm_ = static_cast<int8_t>(v);
        configure_baseband(false);
    };

    field_freq.set_step(2500);
    field_freq.updated = [this](rf::Frequency f) {
        if (syncing_freq_) {
            return;
        }
        scan_active_ = false;
        tune_freq(static_cast<uint32_t>(f));
    };

    field_sort.on_change = [this](size_t idx, OptionsField::value_t) {
        sort_idx_ = static_cast<uint8_t>(idx);
        sort_entries();
    };

    button_log.on_select = [this](Button&) {
        logging_enabled_ = !logging_enabled_;
        set_btn_cstr(button_log, logging_enabled_ ? "Log:Y" : "Log:N");
    };

    button_clear.on_select = [this](Button&) {
        entries_.clear();
        recent_entries_view.set_dirty();
        update_status_bar();
    };

    recent_entries_view.on_select = [this](const OrbcommEntry& entry) {
        on_show_detail(entry);
    };

    detail_view.on_close = [this]() {
        on_show_list();
    };

    detail_view.on_log_entry = [this](const OrbcommEntry& entry) {
        log_entry_csv(entry);
    };

    receiver_model.set_modulation(ReceiverModel::Mode::NarrowbandFMAudio);
    receiver_model.set_sampling_rate(orbcomm::kFs);
    receiver_model.set_baseband_bandwidth(orbcomm::kBw);
    receiver_model.enable();

    if (chan_idx_ == 0u) {
        scan_active_ = true;
        scan_ch_ = 0u;
        tune_freq(kOrbcommFreqs[0]);
    } else {
        scan_active_ = false;
        tune_freq(kOrbcommFreqs[chan_idx_ - 1u]);
    }

    signal_token_tick_second_ = rtc_time::signal_tick_second += [this]() {
        on_tick_second();
    };
}

OrbcommRxView::~OrbcommRxView() {
    rtc_time::signal_tick_second -= signal_token_tick_second_;
    receiver_model.disable();
    baseband::shutdown();
}

void OrbcommRxView::set_parent_rect(const Rect new_parent_rect) {
    View::set_parent_rect(new_parent_rect);
    const Rect list_rect{
        0,
        kHeaderHeight,
        new_parent_rect.width(),
        new_parent_rect.height() - kHeaderHeight};
    const Rect detail_rect{
        0,
        16,
        new_parent_rect.width(),
        new_parent_rect.height() - 16};
    recent_entries_view.set_parent_rect(list_rect);
    detail_view.set_parent_rect(detail_rect);
}

void OrbcommRxView::paint(Painter& painter) {
    const Rect r = screen_rect();
    if (locked_detail_) {
        painter.fill_rectangle({r.left(), r.top(), r.width(), 16}, style().background);
    } else {
        painter.fill_rectangle(r, style().background);
    }
}

void OrbcommRxView::focus() {
    if (locked_detail_) {
        detail_view.focus();
    } else {
        field_chan.focus();
    }
}

void OrbcommRxView::configure_baseband(bool reset_sync) {
    const OrbcommRxConfigureMessage msg{
        squelch_dbm_,
        tune_gen_,
        reset_sync};
    shared_memory.baseband_message = &msg;
    lpc43xx::creg::m0apptxevent::assert_event();
#ifdef PRALINE
    auto count = 200000000u;
#else
    auto count = UINT32_MAX;
#endif
    while (shared_memory.baseband_message && --count) {
    }
}

void OrbcommRxView::tune_freq(uint32_t hz) {
    ++tune_gen_;
    cur_freq_hz_ = hz;
    scan_dwell_ = 0u;
    live_locked_ = false;
    syncing_freq_ = true;
    field_freq.set_value(hz);
    syncing_freq_ = false;
    receiver_model.set_target_frequency(hz);
    configure_baseband(true);
    update_status_bar();
}

void OrbcommRxView::advance_scan() {
    scan_ch_ = static_cast<uint8_t>((scan_ch_ + 1u) % kNumChannels);
    tune_freq(kOrbcommFreqs[scan_ch_]);
}

void OrbcommRxView::update_status_bar() {
    char buf[28];
    char* p = append_str(buf, live_locked_ ? "LK " : (scan_active_ ? "SC " : "RX "));
    p = append_int(p, live_rssi_dbm_, 4u);
    p = append_str(p, " P:");
    p = append_uint(p, pkts_ok_);
    const uint32_t tot = static_cast<uint32_t>(pkts_ok_) + static_cast<uint32_t>(pkts_bad_);
    if (tot > 0u) {
        p = append_str(p, " ");
        p = append_uint(p, (static_cast<uint32_t>(pkts_ok_) * 100u) / tot);
        *p++ = '%';
        *p = '\0';
    }
    if (std::strcmp(buf, last_status_buf_) != 0) {
        std::strcpy(last_status_buf_, buf);
        set_text_cstr(text_status, buf);
    }

    char dbuf[22];
    char* q = append_str(dbuf, "DOP:");
    q = append_int(q, live_doppler_hz_, 0u, true);
    q = append_str(q, " S:");
    q = append_int(q, live_snr_db_);
    append_str(q, "dB");
    set_text_cstr(text_doppler, dbuf);
}

void OrbcommRxView::sort_entries() {
    entries_.sort([this](const OrbcommEntry& a, const OrbcommEntry& b) {
        if (sort_idx_ == 1u) {
            return a.sat_id < b.sat_id;
        }
        if (sort_idx_ == 2u) {
            return a.rssi_dbm > b.rssi_dbm;
        }
        return a.age_sec < b.age_sec;
    });
    recent_entries_view.set_dirty();
}

void OrbcommRxView::log_entry_csv(const OrbcommEntry& entry) {
    File log_file;
    const auto err = log_file.append(u"/LOGS/ORBCOMM.CSV");
    if (err.is_valid()) {
        return;
    }
    if (!header_written_ && log_file.size() == 0u) {
        log_file.write_line("TIME,FREQ_HZ,SAT,DCN,MFC,TYPE,LEN,DOPPLER_HZ,RSSI,SNR,X_KM,Y_KM,Z_KM,ALT_KM,LAT,LON,RAW_HEX");
        header_written_ = true;
    }

    rtc::RTC dt{};
    rtcGetTime(&RTCD1, &dt);

    char line[180];
    char* p = append_uint(line, dt.hour(), 2u, '0');
    *p++ = ':';
    p = append_uint(p, dt.minute(), 2u, '0');
    *p++ = ':';
    p = append_uint(p, dt.second(), 2u, '0');
    *p++ = ',';
    p = append_uint(p, entry.freq_hz);
    *p++ = ',';
    p = append_uint(p, entry.sat_id);
    *p++ = ',';
    p = append_uint(p, entry.dcn);
    *p++ = ',';
    p = append_uint(p, entry.mfc);
    *p++ = ',';
    p = append_str(p, "0x");
    p = append_hex8(p, entry.last_type);
    *p++ = ',';
    p = append_uint(p, entry.last_len);
    *p++ = ',';
    p = append_int(p, entry.doppler_hz);
    *p++ = ',';
    p = append_int(p, entry.rssi_dbm);
    *p++ = ',';
    p = append_int(p, entry.snr_db);
    *p++ = ',';
    if ((entry.flags & orbcomm::kFlagHasEphem) != 0u) {
        p = append_int(p, entry.pos_x_km);
        *p++ = ',';
        p = append_int(p, entry.pos_y_km);
        *p++ = ',';
        p = append_int(p, entry.pos_z_km);
        *p++ = ',';
        if ((entry.flags & orbcomm::kFlagHasGeo) != 0u) {
            p = append_int(p, entry.alt_km);
            *p++ = ',';
            p = append_deg_x100(p, entry.lat_deg_x100);
            *p++ = ',';
            p = append_deg_x100(p, entry.lon_deg_x100);
        } else {
            p = append_str(p, ",,");
        }
    } else {
        p = append_str(p, ",,,,,");
    }
    *p++ = ',';
    const uint8_t n = (entry.last_len > 24u) ? 24u : entry.last_len;
    for (uint8_t i = 0u; i < n; ++i) {
        p = append_hex8(p, entry.last_raw[i]);
    }
    *p = '\0';
    log_file.write_line(line);
}

void OrbcommRxView::on_orbcomm_packet(const orbcomm::Packet& pkt) {
    live_doppler_hz_ = pkt.doppler_hz;
    live_snr_db_ = pkt.snr_db;
    const uint8_t ch_idx = nearest_channel_idx(cur_freq_hz_);
    const auto key = OrbcommEntry::make_key(pkt.sat_id, ch_idx);
    auto& e = ::on_packet(entries_, key);

    e.freq_hz = cur_freq_hz_;
    e.doppler_hz = pkt.doppler_hz;
    e.rssi_dbm = pkt.rssi_dbm;
    e.snr_db = pkt.snr_db;
    e.age_sec = 0u;
    if (pkt.sat_id != 0u) {
        e.sat_id = pkt.sat_id;
    }
    if (pkt.pkt_type == orbcomm::kTypeSync) {
        e.dcn = pkt.dcn;
        e.mfc = pkt.mfc;
        if (e.cnt_sync < 65535u) ++e.cnt_sync;
    } else if (pkt.pkt_type == orbcomm::kTypeEphemeris) {
        e.ephem_ts = pkt.ephem_ts;
        e.pos_x_km = pkt.pos_x_km;
        e.pos_y_km = pkt.pos_y_km;
        e.pos_z_km = pkt.pos_z_km;
        e.alt_km = pkt.alt_km;
        e.lat_deg_x100 = pkt.lat_deg_x100;
        e.lon_deg_x100 = pkt.lon_deg_x100;
        e.flags = static_cast<uint8_t>(e.flags | (pkt.flags & (orbcomm::kFlagHasEphem | orbcomm::kFlagHasGeo)));
        if (e.cnt_ephem < 65535u) ++e.cnt_ephem;
    } else if (pkt.pkt_type == orbcomm::kTypeDownlinkCh) {
        e.dl_count = pkt.chan_count;
        std::memcpy(e.dl_vals, pkt.chan_vals, 6u);
        if (e.cnt_dl < 65535u) ++e.cnt_dl;
    } else if (pkt.pkt_type == orbcomm::kTypeUplinkCh) {
        e.ul_count = pkt.chan_count;
        std::memcpy(e.ul_vals, pkt.chan_vals, 6u);
        if (e.cnt_ul < 65535u) ++e.cnt_ul;
    } else if (pkt.pkt_type == orbcomm::kTypeFill || pkt.pkt_type == orbcomm::kTypeFillAlt) {
        if (e.cnt_fill < 65535u) ++e.cnt_fill;
    } else {
        if (e.cnt_msg < 65535u) ++e.cnt_msg;
    }

    if (e.total_pkts < 65535u) {
        ++e.total_pkts;
    }

    const bool is_fill = (pkt.pkt_type == orbcomm::kTypeFill || pkt.pkt_type == orbcomm::kTypeFillAlt);
    if (!is_fill || e.last_len == 0u) {
        e.last_type = pkt.pkt_type;
        e.last_len = pkt.pkt_len;
        std::memcpy(e.last_raw, pkt.raw, 24u);
    }

    if (entries_.size() > kMaxEntries) {
        entries_.pop_back();
    }

    if (logging_enabled_ && !is_fill) {
        log_entry_csv(e);
    }

    if (locked_detail_ && detail_view.entry().key() == key) {
        detail_view.set_entry(e, false);
    } else if (!locked_detail_) {
        sort_entries();
        update_status_bar();
    }
}

void OrbcommRxView::on_telemetry(const OrbcommTelemetryMessage& msg) {
    live_rssi_dbm_ = msg.rssi_dbm;
    live_snr_db_ = msg.snr_db;
    live_doppler_hz_ = msg.doppler_hz;
    live_locked_ = (msg.locked != 0u);
    pkts_ok_ = msg.pkts_ok;
    pkts_bad_ = msg.pkts_bad;

    if (locked_detail_) {
        detail_view.update_signal(live_rssi_dbm_, live_doppler_hz_, live_snr_db_, live_locked_);
        return;
    }

    status_bar.set_rssi(live_rssi_dbm_);
    update_status_bar();

    if (scan_active_) {
        ++scan_dwell_;
        if (live_locked_) {
            if (scan_dwell_ >= 36u) {
                advance_scan();
            }
        } else if (live_rssi_dbm_ >= squelch_dbm_) {
            if (scan_dwell_ >= 18u) {
                advance_scan();
            }
        } else {
            if (scan_dwell_ >= 3u) {
                advance_scan();
            }
        }
    }
}

void OrbcommRxView::on_tick_second() {
    if (entries_.empty()) {
        return;
    }
    for (auto& e : entries_) {
        if (e.age_sec < 9999u) {
            ++e.age_sec;
        }
    }
    if (!locked_detail_) {
        recent_entries_view.set_dirty();
    }
}

void OrbcommRxView::set_list_hidden(bool hide) {
    Widget* const widgets[] = {
        &field_chan,
        &field_rf_amp,
        &field_lna,
        &field_vga,
        &label_sq,
        &field_squelch,
        &field_freq,
        &text_doppler,
        &field_sort,
        &button_log,
        &button_clear,
        &text_status,
        &status_bar,
        &recent_entries_view,
    };
    for (auto* w : widgets) {
        w->hidden(hide);
    }
}

void OrbcommRxView::on_show_list() {
    locked_detail_ = false;
    detail_view.hidden(true);
    set_list_hidden(false);
    last_status_buf_[0] = '\0';
    if (chan_idx_ == 0u) {
        scan_active_ = true;
    }
    update_status_bar();
    set_dirty();
    recent_entries_view.focus();
}

void OrbcommRxView::on_show_detail(const OrbcommEntry& entry) {
    locked_detail_ = true;
    scan_active_ = false;
    if (entry.freq_hz != cur_freq_hz_) {
        tune_freq(entry.freq_hz);
    }
    set_list_hidden(true);
    detail_view.hidden(false);
    detail_view.set_entry(entry, true);
    detail_view.focus();
}

}  // namespace ui::external_app::orbcomm_rx

namespace ui {

template <>
void RecentEntriesTable<ui::external_app::orbcomm_rx::OrbcommEntries>::draw(
    const Entry& entry,
    const Rect& target_rect,
    Painter& painter,
    const Style& style,
    RecentEntriesColumns&) {
    using namespace ui::external_app::orbcomm_rx;
    char buf[36];
    char* p = buf;

    if (entry.sat_id != 0u) {
        p = append_uint(p, entry.sat_id, 3u, ' ');
    } else {
        p = append_str(p, " --");
    }
    *p++ = ' ';
    p = append_freq_mhz3(p, entry.freq_hz);
    *p++ = ' ';
    if ((entry.flags & orbcomm::kFlagHasEphem) != 0u) {
        p = append_str(p, "EPHM");
    } else {
        p = append_str(p, type_tag4(entry.last_type));
    }
    *p++ = ' ';
    const uint32_t pk = (entry.total_pkts > 9999u) ? 9999u : entry.total_pkts;
    p = append_uint(p, pk, 4u, ' ');
    *p++ = ' ';
    p = append_int(p, entry.rssi_dbm, 4u);
    *p++ = ' ';

    if (entry.age_sec < 60u) {
        p = append_uint(p, entry.age_sec, 2u, ' ');
        *p++ = 's';
    } else {
        uint32_t mins = entry.age_sec / 60u;
        if (mins > 99u) mins = 99u;
        p = append_uint(p, mins, 2u, ' ');
        *p++ = 'm';
    }
    while (p < buf + 30) {
        *p++ = ' ';
    }
    *p = '\0';

    Color fg = style.foreground;
    if (!has_focus() || style.background.v == Theme::getInstance()->bg_darkest->background.v) {
        if (entry.age_sec <= 20u) {
            fg = ((entry.flags & orbcomm::kFlagHasEphem) != 0u)
                     ? Theme::getInstance()->fg_green->foreground
                     : Theme::getInstance()->fg_cyan->foreground;
        } else if (entry.age_sec > 60u) {
            fg = Theme::getInstance()->fg_medium->foreground;
        }
    }
    const Style row_style{style.font, style.background, fg};
    painter.draw_string(target_rect.location(), row_style, buf);
}

}  // namespace ui
