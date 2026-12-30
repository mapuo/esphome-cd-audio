#pragma once

#include <cstdint>
#include <optional>

namespace esphome::cd_audio {
    struct ResumePoint {
        uint8_t track_num{0};
        uint32_t sector_offset{0};
        bool was_paused{false};
    };

    class ResumeStore {
    public:
        explicit ResumeStore(const char *ns = "cd_resume") : ns_(ns) {
        }

        void save(const ResumePoint &point) const;

        std::optional<ResumePoint> consume() const;

        void clear() const;

    private:
        const char *ns_;
    };
} // namespace esphome::cd_audio
