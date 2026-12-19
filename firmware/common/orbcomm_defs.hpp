#ifndef __ORBCOMM_DEFS_HPP__
#define __ORBCOMM_DEFS_HPP__

#include <cstdint>

namespace orbcomm {

constexpr uint32_t kFs = 2457600u;
constexpr uint32_t kBw = 1750000u;
constexpr uint32_t kDecimFs = 38400u;
constexpr uint32_t kSymRate = 4800u;
constexpr uint32_t kSps = 8u;
constexpr uint32_t kDefaultFreqHz = 137287500u;

constexpr uint8_t kTypePoll = 0x1Au;
constexpr uint8_t kTypeUplinkCh = 0x1Bu;
constexpr uint8_t kTypeDownlinkCh = 0x1Cu;
constexpr uint8_t kTypeMessage = 0x1Du;
constexpr uint8_t kTypeFill = 0x1Eu;
constexpr uint8_t kTypeFillAlt = 0x1Fu;
constexpr uint8_t kTypeEphemeris = 0x22u;
constexpr uint8_t kTypeSync = 0x65u;

constexpr uint8_t kFlagInverted = 0x01u;
constexpr uint8_t kFlagHasEphem = 0x02u;
constexpr uint8_t kFlagHasGeo = 0x04u;
constexpr uint8_t kFlagLen24 = 0x08u;

struct Packet {
    int32_t doppler_hz{0};
    uint32_t ephem_ts{0u};
    int16_t pos_x_km{0};
    int16_t pos_y_km{0};
    int16_t pos_z_km{0};
    int16_t alt_km{0};
    int16_t lat_deg_x100{0};
    int16_t lon_deg_x100{0};
    uint16_t mfc{0u};
    uint8_t pkt_type{0u};
    uint8_t pkt_len{0u};
    uint8_t sat_id{0u};
    uint8_t dcn{0u};
    int8_t rssi_dbm{-120};
    int8_t snr_db{0};
    uint8_t flags{0u};
    uint8_t chan_count{0u};
    uint8_t chan_vals[6]{};
    uint8_t raw[24]{};
};

}  // namespace orbcomm

#endif
