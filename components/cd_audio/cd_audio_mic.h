#pragma once

#include <atomic>
#include <cstdint>
#include <vector>
#include <mutex>
#include <string>

#include "esphome/components/microphone/microphone.h"
#include "esphome/components/usb_host/usb_host.h"
#include "esphome/core/component.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "usb/usb_host.h"

namespace esphome::cd_audio {
    static constexpr size_t kCdSectorBytes = 2352; // 588 frames s16le stereo @ 44.1 kHz

    enum class RepeatMode : uint8_t {
        OFF = 0,
        ONE = 1,
        ALL = 2,
    };

    struct CdTrack {
        uint8_t track_num{0};
        bool is_data{false};
        uint32_t start_lba{0};
        uint32_t end_lba{0};
        std::string title;
        std::string artist;
    };

    class CdAudioMicrophone : public Component, public microphone::Microphone {
    public:
        void set_usb_host(usb_host::USBHost *host) { this->host_ = host; }

        void setup() override;

        void dump_config() override;

        float get_setup_priority() const override { return setup_priority::AFTER_CONNECTION; }

        void start() override;

        void stop() override;

        // Transport helpers callable from ESPHome lambdas / template buttons
        void next_track();

        void prev_track();

        void eject();

        bool is_playing() const { return this->want_play_.load(); }
        uint32_t elapsed_sec() const { return this->elapsed_sec_.load(); }

        uint8_t current_track() const { return this->current_track_.load(); }
        uint8_t total_tracks() const { return this->total_tracks_.load(); }

        bool disc_loaded() const { return this->disc_loaded_.load(); }
        bool dev_connected() const { return this->dev_connected_.load(); }
        const char *usb_status() const { return this->usb_status_; }

        std::string current_title() const;

        std::string current_artist() const;

        std::string current_album() const;

        std::string track_picker_options() const;

        uint8_t audio_track_at_index(size_t index) const;

        void pause_playback();

        void resume_playback();

        bool is_paused() const { return this->user_paused_.load(); }

        bool signal_active() const {
            return this->disc_loaded_.load() && !this->user_paused_.load();
        }

        void select_track(uint8_t track_num);

        void set_repeat_mode(RepeatMode mode) { this->repeat_mode_.store(static_cast<uint8_t>(mode)); }

        void cycle_repeat_mode();

        RepeatMode repeat_mode() const { return static_cast<RepeatMode>(this->repeat_mode_.load()); }

        const char *repeat_mode_str() const;

        std::string drive_vendor() const;

        std::string drive_model() const;

        std::string drive_serial() const;

        uint32_t track_duration_sec() const;

        uint32_t disc_elapsed_sec() const;

        uint32_t disc_total_sec() const;

        uint8_t disc_progress_permille() const; // 0..1000 for the top bar

        void prepare_for_ota();

        void cancel_ota();

        void set_ota_progress(int pct) { this->ota_progress_.store(pct); }
        int ota_progress() const { return this->ota_progress_.load(); }

    protected:
        static void reader_task_trampoline(void *arg);

        void reader_task();

        void on_shutdown() override;

        bool attach_optical_device(uint8_t addr);

        void detach_optical_device();

        bool bot_command_in(const uint8_t cdb[12], uint8_t *data_in, uint32_t len, uint32_t timeout_ms);

        bool read_toc();

        bool read_cd_sectors(uint32_t lba, uint8_t count, uint8_t *dst);

        char usb_status_[64]{"waiting_for_usb"};

        void read_cd_text();

        void update_now_playing_text(size_t track_idx);

        void read_drive_inquiry();

        void save_resume_to_nvs(uint8_t track_num, uint32_t sector_offset, bool was_paused);

        bool consume_resume_from_nvs(uint8_t &track_num, uint32_t &sector_offset, bool &was_paused);

        std::atomic<uint32_t> current_sector_offset_{0};
        std::atomic<bool> ota_active_{false};
        std::atomic<int> ota_progress_{-1};

        void sync_playback_counters(uint64_t disc_sector_pos);


        mutable std::mutex meta_mutex_;
        std::string album_title_;
        std::string album_artist_;
        std::string cur_title_;
        std::string cur_artist_;

        RingbufHandle_t pcm_rb_{nullptr};
        TaskHandle_t usb_task_{nullptr};

        usb_host::USBHost *host_{nullptr};
        usb_host_client_handle_t client_{nullptr};
        usb_device_handle_t dev_{nullptr};
        uint8_t iface_num_{0};
        uint8_t ep_in_{0};
        uint8_t ep_out_{0};
        uint32_t tag_{1};

        TaskHandle_t task_{nullptr};
        std::atomic<bool> shutting_down_{false};
        std::vector<CdTrack> tracks_;
        std::atomic<uint32_t> elapsed_sec_{0};
        std::atomic<bool> flush_rb_{false};
        std::atomic<bool> dev_connected_{false};
        std::atomic<uint8_t> pending_attach_addr_{0};
        std::atomic<bool> pending_detach_{false};
        std::atomic<bool> disc_loaded_{false};
        std::atomic<bool> want_play_{false};
        std::atomic<bool> eject_req_{false};
        std::atomic<int> track_skip_{0};
        std::atomic<uint8_t> current_track_{0};
        std::atomic<uint8_t> total_tracks_{0};
        std::atomic<uint32_t> disc_gen_{1};
        std::atomic<bool> user_paused_{false};
        std::atomic<uint8_t> target_track_{0}; // 0 = no pending direct jump
        std::atomic<uint8_t> repeat_mode_{static_cast<uint8_t>(RepeatMode::OFF)};
        std::string drive_vendor_;
        std::string drive_model_;
        std::string drive_serial_;
    };
} // namespace esphome::cd_audio
