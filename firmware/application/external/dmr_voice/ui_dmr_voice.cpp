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

void DmrVoiceView::reset_display() {
    status.set("Searching...");
    source.set("SRC --");
    destination.set("DST --");
    alias.set("");
}

DmrVoiceView::DmrVoiceView(NavigationView& nav)
    : nav_{nav} {
    add_children({&field_frequency, &field_rf_amp, &field_lna, &field_vga,
                  &volume, &status, &source, &destination, &alias});
    reset_display();
    baseband::run_image(portapack::spi_flash::image_tag_dmr_voice);
    field_frequency.set_value(frequency);

    field_frequency.updated = [this](rf::Frequency value) {
        frequency = value;
        baseband::configure_dmr_voice();
        reset_display();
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

    if (!r.recent) {
        reset_display();
        return;
    }

    char buf[40];
    std::snprintf(buf, sizeof(buf), r.slot ? "%s %s  CC %d  slot %u" : "%s %s  CC %d",
                  r.kind & 1u ? "MS" : "BS", r.kind & 2u ? "data" : "voice", r.color_code, r.slot);
    status.set(buf);

    std::snprintf(buf, sizeof(buf), r.ids_valid ? "SRC %lu" : "SRC --", static_cast<unsigned long>(r.source_id));
    source.set(buf);

    std::snprintf(buf, sizeof(buf), r.ids_valid ? "DST %lu %s %s" : "DST --", static_cast<unsigned long>(r.destination_id),
                  r.private_call ? "Private" : "Group", r.options & 0x80u ? "EMERGENCY" : "");
    destination.set(buf);

    alias.set(r.encrypted ? "Encrypted" : r.alias);
}

}  // namespace ui::external_app::dmr_voice
