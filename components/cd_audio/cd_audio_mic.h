#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "esphome/components/microphone/microphone.h"
#include "esphome/core/component.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "mmc_disc.h"
#include "resume_store.h"
#include "usb_bot.h"

namespace esphome::cd_audio {
    enum class RepeatMode : uint8_t {
        OFF = 0,
        ONE = 1,
        ALL = 2,
    };

    enum class PlaybackState : uint8_t {
        STOPPED = 0,
        PLAYING = 1,
        PAUSED = 2,
        OTA_HOLD = 3,
    };

    enum class CmdKind : uint8_t {
        SKIP = 0,
        JUMP = 1,
        STOP_REWIND = 2,
        EJECT = 3,
    };

    struct PlayerCmd {
        CmdKind kind{CmdKind::SKIP};
        int8_t value{0};
    };

    struct DiscSession {
        std::vector<CdTrack> tracks;
        std::string album_title;
        std::string album_artist;
        std::string cur_title;
        std::string cur_artist;
        uint8_t current_track{0};
        uint8_t total_tracks{0};
        uint32_t sector_offset{0};
        uint32_t elapsed_sec{0};
    };

    class CdAudioMicrophone : public Component, public microphone::Microphone {
    public:
        void set_usb_host(void *host) { (void) host; }

        void setup() override;

        void on_shutdown() override;

        void start() override;

        void stop() override;

        void pause_playback();

        void resume_playback();

        void stop_playback();

        void next_track();

        void prev_track();

        void select_track(uint8_t track_num);

        void eject();

        void set_repeat_mode(RepeatMode mode) { this->repeat_mode_.store(mode); }

        void cycle_repeat_mode();

        RepeatMode repeat_mode() const { return this->repeat_mode_.load(); }

        const char *repeat_mode_str() const;

        void prepare_for_ota();

        void cancel_ota();

        void set_ota_progress(int pct) { this->ota_progress_.store(pct); }
        int ota_progress() const { return this->ota_progress_.load(); }

        bool dev_connected() const { return this->dev_connected_.load(); }
        bool disc_loaded() const { return this->disc_loaded_.load(); }
        bool is_playing() const { return this->playback_state_.load() == PlaybackState::PLAYING; }
        bool is_paused() const { return this->playback_state_.load() == PlaybackState::PAUSED; }

        bool is_stopped() const {
            return !this->disc_loaded_.load() || this->playback_state_.load() == PlaybackState::STOPPED;
        }

        bool signal_active() const {
            const PlaybackState s = this->playback_state_.load();
            return this->disc_loaded_.load() && s != PlaybackState::PAUSED &&
                   s != PlaybackState::OTA_HOLD;
        }

        uint8_t current_track() const;

        uint8_t total_tracks() const;

        uint32_t elapsed_sec() const;

        uint32_t track_duration_sec() const;

        uint32_t disc_elapsed_sec() const;

        uint32_t disc_total_sec() const;

        uint8_t disc_progress_permille() const;

        std::string current_title() const;

        std::string current_artist() const;

        std::string current_album() const;

        std::string track_picker_options() const;

        uint8_t audio_track_at_index(size_t index) const;

        std::string drive_vendor() const;

        std::string drive_model() const;

        std::string drive_serial() const;

        const char *usb_status() const { return this->bot_.status(); }

    protected:
        static void reader_task_trampoline(void *arg);

        void reader_task();

        void producer_loop();

        void enqueue_cmd(CmdKind kind, int8_t value = 0);

        bool attach_optical_device(uint8_t addr);

        void detach_optical_device();

        void clear_disc_session();

        void update_now_playing_locked(size_t track_idx);

        void sync_playback_counters(uint64_t disc_sector_pos);

        uint64_t current_disc_sector() const;

        std::atomic<bool> shutting_down_{false};
        std::atomic<bool> dev_connected_{false};
        std::atomic<bool> disc_loaded_{false};
        std::atomic<bool> flush_rb_{false};
        std::atomic<uint8_t> pending_attach_addr_{0};
        std::atomic<bool> pending_detach_{false};
        std::atomic<uint32_t> disc_gen_{1};
        std::atomic<int> ota_progress_{-1};
        std::atomic<RepeatMode> repeat_mode_{RepeatMode::OFF};
        std::atomic<PlaybackState> playback_state_{PlaybackState::STOPPED};
        std::atomic<PlaybackState> pre_ota_state_{PlaybackState::STOPPED};

        ResumeStore resume_store_{};
        UsbBotTransport bot_{this->shutting_down_};
        MmcDisc disc_{this->bot_};

        RingbufHandle_t pcm_rb_{nullptr};
        QueueHandle_t cmd_queue_{nullptr};
        TaskHandle_t task_{nullptr};
        TaskHandle_t usb_task_{nullptr};

        mutable std::mutex meta_mutex_;
        DiscSession session_{};
        std::string drive_vendor_;
        std::string drive_model_;
        std::string drive_serial_;
    };
} // namespace esphome::cd_audio
