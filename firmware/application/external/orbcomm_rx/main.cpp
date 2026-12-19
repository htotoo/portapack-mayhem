#include "ui_orbcomm_rx.hpp"
#include "ui_navigation.hpp"
#include "external_app.hpp"

namespace ui::external_app::orbcomm_rx {

void initialize_app(ui::NavigationView& nav) {
    nav.push<OrbcommRxView>();
}

}  // namespace ui::external_app::orbcomm_rx

extern "C" {

__attribute__((section(".external_app.app_orbcomm_rx.application_information"), used)) application_information_t _application_information_orbcomm_rx = {
    (uint8_t*)0x00000000,
    ui::external_app::orbcomm_rx::initialize_app,
    CURRENT_HEADER_VERSION,
    VERSION_MD5,
    "Orbcomm RX",
    {0x00, 0x00, 0x03, 0xC0, 0x0F, 0xF0, 0x1C, 0x38,
     0x38, 0x1C, 0x71, 0x8E, 0x63, 0xC6, 0x67, 0xE6,
     0x67, 0xE6, 0x63, 0xC6, 0x71, 0x8E, 0x38, 0x1C,
     0x1C, 0x38, 0x0F, 0xF0, 0x03, 0xC0, 0x00, 0x00},
    ui::Color::orange().v,
    app_location_t::RX,
    -1,
    {'P', 'O', 'R', 'B'},
    0x00000000,
};
}
