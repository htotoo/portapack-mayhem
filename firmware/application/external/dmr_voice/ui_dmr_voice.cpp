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

#include "ui_dmr_voice.hpp"
#include "baseband_api.hpp"
#include "audio.hpp"
#include <cstdio>

using namespace portapack;

namespace ui::external_app::dmr_voice {

void DmrVoiceView::reset_display(const char* status_text) {
    status.set(status_text);
    color.set("CC --");
    source.set("SRC --");
    destination.set("DST --");
}

DmrVoiceView::DmrVoiceView(NavigationView& nav)
    : nav_{nav} {
    add_children({&field_frequency, &field_rf_amp, &field_lna, &field_vga,
                  &volume, &status, &color, &source, &destination});
    reset_display("Starting...");
    baseband::run_image(portapack::spi_flash::image_tag_dmr_voice);
    field_frequency.set_value(frequency);

    field_frequency.updated = [this](rf::Frequency value) {
        frequency = value;
        baseband::configure_dmr_voice();
        reset_display("Searching...");
        audio::output::mute();
        output_enabled = false;
    };

    receiver_model.set_sampling_rate(2457600);
    receiver_model.set_baseband_bandwidth(1750000);
    audio::set_rate(audio::Rate::Hz_24000);
    audio::output::start();
    audio::output::mute();
    receiver_model.enable();
    baseband::configure_dmr_voice();
}

DmrVoiceView::~DmrVoiceView() {
    audio::output::stop();
    receiver_model.disable();
    baseband::shutdown();
}

void DmrVoiceView::on_stats(const DmrVoiceStatusMessage& r) {
    if (r.audio_active != output_enabled) {
        output_enabled = r.audio_active;
        if (output_enabled)
            audio::output::unmute();
        else
            audio::output::mute();
    }

    static constexpr const char* kinds[4] = {"BS voice", "MS voice", "BS data", "MS data"};
    status.set(!r.ready ? "RX allocation failed" : r.recent ? kinds[r.kind & 3u]
                                                            : "Searching...");
    char buf[28];
    if (r.recent && r.color_code >= 0) {
        std::snprintf(buf, sizeof(buf), "CC %u", static_cast<unsigned>(r.color_code));
        color.set(buf);
    } else {
        color.set("CC --");
    }

    if (r.ids_valid) {
        std::snprintf(buf, sizeof(buf), "SRC %lu", static_cast<unsigned long>(r.source_id));
        source.set(buf);
        std::snprintf(buf, sizeof(buf), "DST %lu %s", static_cast<unsigned long>(r.destination_id),
                      r.private_call ? "Private" : "Group");
        destination.set(buf);
    } else {
        source.set("SRC --");
        destination.set("DST --");
    }
}

}  // namespace ui::external_app::dmr_voice
