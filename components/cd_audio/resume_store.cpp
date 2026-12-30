#include "resume_store.h"

#include "nvs.h"

namespace esphome::cd_audio {
    namespace {
        class NvsGuard {
        public:
            explicit NvsGuard(const char *ns) {
                if (nvs_open(ns, NVS_READWRITE, &this->handle_) == ESP_OK) {
                    this->open_ = true;
                }
            }

            ~NvsGuard() {
                if (this->open_) {
                    nvs_close(this->handle_);
                }
            }

            NvsGuard(const NvsGuard &) = delete;

            NvsGuard &operator=(const NvsGuard &) = delete;

            explicit operator bool() const { return this->open_; }
            nvs_handle_t get() const { return this->handle_; }

        private:
            nvs_handle_t handle_{0};
            bool open_{false};
        };
    } // namespace

    void ResumeStore::save(const ResumePoint &point) const {
        if (point.track_num == 0) {
            return;
        }
        NvsGuard nvs(this->ns_);
        if (!nvs) {
            return;
        }
        nvs_set_u8(nvs.get(), "valid", 1);
        nvs_set_u8(nvs.get(), "track", point.track_num);
        nvs_set_u32(nvs.get(), "offset", point.sector_offset);
        nvs_set_u8(nvs.get(), "paused", point.was_paused ? 1 : 0);
        nvs_commit(nvs.get());
    }

    std::optional<ResumePoint> ResumeStore::consume() const {
        NvsGuard nvs(this->ns_);
        if (!nvs) {
            return std::nullopt;
        }
        uint8_t valid = 0;
        if (nvs_get_u8(nvs.get(), "valid", &valid) != ESP_OK || valid != 1) {
            return std::nullopt;
        }

        ResumePoint out{};
        uint8_t paused = 0;
        nvs_get_u8(nvs.get(), "track", &out.track_num);
        nvs_get_u32(nvs.get(), "offset", &out.sector_offset);
        nvs_get_u8(nvs.get(), "paused", &paused);
        out.was_paused = (paused != 0);

        // Erase immediately so subsequent normal boots start from Track 1
        nvs_erase_all(nvs.get());
        nvs_commit(nvs.get());

        if (out.track_num == 0) {
            return std::nullopt;
        }
        return out;
    }

    void ResumeStore::clear() const {
        NvsGuard nvs(this->ns_);
        if (!nvs) {
            return;
        }
        nvs_erase_all(nvs.get());
        nvs_commit(nvs.get());
    }
} // namespace esphome::cd_audio
