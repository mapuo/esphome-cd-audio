#include "mmc_disc.h"

#include <algorithm>
#include <cstring>

namespace esphome::cd_audio {
    namespace {
        uint32_t read_be32(const uint8_t *p) {
            return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
                   (uint32_t(p[2]) << 8) | uint32_t(p[3]);
        }

        std::string trim_ascii(const uint8_t *src, size_t len) {
            std::string out;
            out.reserve(len);
            for (size_t i = 0; i < len; ++i) {
                const uint8_t c = src[i];
                if (c == 0x00) {
                    break;
                }
                if (c >= 0x20 && c <= 0x7E) {
                    out.push_back(static_cast<char>(c));
                }
            }
            while (!out.empty() && out.back() == ' ') {
                out.pop_back();
            }
            size_t start = 0;
            while (start < out.size() && out[start] == ' ') {
                ++start;
            }
            return out.substr(start);
        }

        void append_latin1_as_utf8(std::string &dst, uint8_t ch) {
            if (ch < 0x80) {
                dst.push_back(static_cast<char>(ch));
            } else {
                dst.push_back(static_cast<char>(0xC0 | (ch >> 6)));
                dst.push_back(static_cast<char>(0x80 | (ch & 0x3F)));
            }
        }

        void parse_cd_text_packs(const uint8_t *raw, size_t total, DiscToc &toc) {
            std::string titles[100];
            std::string artists[100];

            for (size_t off = 4; off + 18 <= total; off += 18) {
                const uint8_t *p = raw + off;
                const uint8_t type = p[0];
                if (type != 0x80 && type != 0x81) {
                    continue;
                }
                if ((p[3] & 0x80) != 0) {
                    continue; // Skip double-byte character sets
                }
                uint8_t trk = p[1] & 0x7F;
                std::string *table = (type == 0x80) ? titles : artists;
                for (int i = 0; i < 12; ++i) {
                    const uint8_t ch = p[4 + i];
                    if (ch == 0x00) {
                        if (trk < 99) {
                            ++trk;
                        }
                    } else if (ch == 0x09 && trk > 0) {
                        table[trk] = table[trk - 1];
                    } else if (trk < 100 && ch >= 0x20) {
                        append_latin1_as_utf8(table[trk], ch);
                    }
                }
            }

            toc.album_title = std::move(titles[0]);
            toc.album_artist = std::move(artists[0]);
            for (auto &t: toc.tracks) {
                if (t.track_num < 100) {
                    t.title = std::move(titles[t.track_num]);
                    t.artist = std::move(artists[t.track_num]);
                }
            }
        }
    } // namespace

    DriveInfo MmcDisc::read_drive_info() const {
        DriveInfo info{};

        uint8_t std_inq[64]{};
        const uint8_t std_cdb[12]{0x12, 0x00, 0x00, 0x00, 36, 0x00, 0, 0, 0, 0, 0, 0};
        if (this->bot_.command_in(std_cdb, std_inq, sizeof(std_inq), 3000)) {
            info.vendor = trim_ascii(std_inq + 8, 8);
            info.model = trim_ascii(std_inq + 16, 16);
        }

        uint8_t vpd[64]{};
        const uint8_t vpd_cdb[12]{0x12, 0x01, 0x80, 0x00, sizeof(vpd), 0x00, 0, 0, 0, 0, 0, 0};
        if (this->bot_.command_in(vpd_cdb, vpd, sizeof(vpd), 3000) && vpd[1] == 0x80) {
            const size_t slen = std::min<size_t>(vpd[3], sizeof(vpd) - 4);
            info.serial = trim_ascii(vpd + 4, slen);
        }

        if (info.serial.empty()) {
            info.serial = this->bot_.usb_serial_string();
        }
        return info;
    }

    bool MmcDisc::test_unit_ready(uint32_t timeout_ms) const {
        const uint8_t cdb[12]{0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        return this->bot_.command_in(cdb, nullptr, 0, timeout_ms);
    }

    bool MmcDisc::read_disc_toc(DiscToc &out) const {
        out = DiscToc{};
        uint8_t buf[804]{};
        const uint8_t cdb[12]{
            0x43, 0x00, 0x00, 0, 0, 0, 0,
            uint8_t(sizeof(buf) >> 8), uint8_t(sizeof(buf) & 0xFF),
            0, 0, 0,
        };
        if (!this->bot_.command_in(cdb, buf, sizeof(buf), 4000)) {
            return false;
        }

        const uint16_t toc_len = (uint16_t(buf[0]) << 8) | buf[1];
        if (toc_len < 10) {
            return false;
        }
        const size_t avail = std::min<size_t>(size_t(toc_len) + 2U, sizeof(buf));
        if (avail < 12) {
            return false;
        }

        const size_t desc_bytes = avail - 4U;
        const size_t count = desc_bytes / 8U;
        if (count < 2) {
            return false;
        }

        for (size_t i = 0; i < count; ++i) {
            const uint8_t *d = buf + 4U + i * 8U;
            const uint8_t trk_num = d[2];
            const uint32_t lba = read_be32(d + 4);
            if (trk_num == 0xAA) {
                if (!out.tracks.empty()) {
                    out.tracks.back().end_lba = lba;
                }
                break;
            }
            if (!out.tracks.empty()) {
                out.tracks.back().end_lba = lba;
            }
            CdTrack tr{};
            tr.track_num = trk_num;
            tr.is_data = (d[1] & 0x04) != 0;
            tr.start_lba = lba;
            out.tracks.push_back(std::move(tr));
        }

        if (out.tracks.empty()) {
            return false;
        }
        this->populate_cd_text(out);
        return true;
    }

    void MmcDisc::populate_cd_text(DiscToc &toc) const {
        uint8_t hdr[64]{};
        const uint8_t hdr_cdb[12]{0x43, 0x00, 0x05, 0, 0, 0, 0, 0x00, 0x04, 0, 0, 0};
        if (!this->bot_.command_in(hdr_cdb, hdr, sizeof(hdr), 4000)) {
            return;
        }
        const uint16_t data_len = (uint16_t(hdr[0]) << 8) | hdr[1];
        if (data_len <= 2) {
            return;
        }
        const uint16_t total = std::min<uint16_t>(uint16_t(data_len + 2), 4608);
        std::vector<uint8_t> raw(total, 0);
        const uint8_t cdb[12]{
            0x43, 0x00, 0x05, 0, 0, 0, 0,
            uint8_t(total >> 8), uint8_t(total & 0xFF),
            0, 0, 0,
        };
        if (this->bot_.command_in(cdb, raw.data(), total, 5000)) {
            parse_cd_text_packs(raw.data(), total, toc);
        }
    }

    bool MmcDisc::read_sectors(uint32_t lba, uint8_t count, uint8_t *dst) const {
        if (count == 0) {
            return true;
        }
        // MMC READ CD (0xBE): expected sector type = CD-DA (0x04), user data = 0x10 (2,352 bytes)
        const uint8_t cdb[12]{
            0xBE,
            0x04,
            uint8_t((lba >> 24) & 0xFF),
            uint8_t((lba >> 16) & 0xFF),
            uint8_t((lba >> 8) & 0xFF),
            uint8_t(lba & 0xFF),
            0x00,
            0x00,
            count,
            0x10,
            0x00,
            0x00,
        };
        return this->bot_.command_in(cdb, dst, uint32_t(count) * kCdSectorBytes, 4000);
    }

    bool MmcDisc::eject() const {
        const uint8_t cdb[12]{0x1B, 0, 0, 0, 0x02, 0, 0, 0, 0, 0, 0, 0};
        return this->bot_.command_in(cdb, nullptr, 0, 4000);
    }
} // namespace esphome::cd_audio
