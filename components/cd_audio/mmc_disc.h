#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "usb_bot.h"

namespace esphome::cd_audio {
    static constexpr size_t kCdSectorBytes = 2352; // 588 frames s16le stereo @ 44.1 kHz

    struct CdTrack {
        uint8_t track_num{0};
        bool is_data{false};
        uint32_t start_lba{0};
        uint32_t end_lba{0};
        std::string title;
        std::string artist;
    };

    struct DriveInfo {
        std::string vendor;
        std::string model;
        std::string serial;
    };

    struct DiscToc {
        std::vector<CdTrack> tracks;
        std::string album_title;
        std::string album_artist;
    };

    class MmcDisc {
    public:
        explicit MmcDisc(UsbBotTransport &bot) : bot_(bot) {
        }

        DriveInfo read_drive_info() const;

        bool test_unit_ready(uint32_t timeout_ms = 1000) const;

        bool read_disc_toc(DiscToc &out) const;

        bool read_sectors(uint32_t lba, uint8_t count, uint8_t *dst) const;

        bool eject() const;

    private:
        void populate_cd_text(DiscToc &toc) const;

        UsbBotTransport &bot_;
    };
} // namespace esphome::cd_audio
