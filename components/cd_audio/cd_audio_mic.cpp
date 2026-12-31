#include "cd_audio_mic.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <span>

#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esphome/core/log.h"

namespace esphome::cd_audio {
    namespace {
        constexpr const char *TAG = "cd_audio";
        constexpr uint8_t kSectorsPerRead = 16; // 37,632 bytes (~213.3 ms) bulk read-ahead
        constexpr size_t kRbBytes = kCdSectorBytes * 120; // ~1.6 s cushion in octal PSRAM
        constexpr size_t kPrebufferBytes = kCdSectorBytes * 30; // ~400 ms startup cushion
        constexpr uint32_t kFadeInFrames = 441; // 10 ms @ 44.1 kHz
        constexpr int64_t kTurIntervalUs = 200000; // 200 ms tray-open check

        void drain_ringbuf(RingbufHandle_t rb) {
            if (rb == nullptr) {
                return;
            }
            size_t drop_sz = 0;
            while (void *old = xRingbufferReceiveUpTo(rb, &drop_sz, 0, kCdSectorBytes * kSectorsPerRead)) {
                vRingbufferReturnItem(rb, old);
            }
        }

        size_t find_first_audio_index(const std::vector<CdTrack> &tracks) {
            for (size_t i = 0; i < tracks.size(); ++i) {
                if (!tracks[i].is_data) {
                    return i;
                }
            }
            return tracks.size();
        }

        size_t find_next_audio_index(const std::vector<CdTrack> &tracks, size_t from) {
            for (size_t i = from + 1; i < tracks.size(); ++i) {
                if (!tracks[i].is_data) {
                    return i;
                }
            }
            return tracks.size();
        }
    } // namespace

    void CdAudioMicrophone::setup() {
        this->audio_stream_info_ = audio::AudioStreamInfo(16, 2, 44100);

        this->pcm_rb_ = xRingbufferCreateWithCaps(
            kRbBytes, RINGBUF_TYPE_BYTEBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (this->pcm_rb_ == nullptr) {
            ESP_LOGE(TAG, "PSRAM ring buffer allocation failed");
            this->mark_failed();
            return;
        }

        this->cmd_queue_ = xQueueCreate(8, sizeof(PlayerCmd));
        if (this->cmd_queue_ == nullptr) {
            ESP_LOGE(TAG, "Command queue allocation failed");
            this->mark_failed();
            return;
        }

        usb_host_client_config_t cfg{};
        cfg.is_synchronous = false;
        cfg.max_num_event_msg = 8;
        cfg.async.client_event_callback = [](const usb_host_client_event_msg_t *msg, void *arg) {
            auto *self = static_cast<CdAudioMicrophone *>(arg);
            if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
                self->pending_attach_addr_.store(msg->new_dev.address);
            } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
                self->pending_detach_.store(true);
            }
        };
        cfg.async.callback_arg = this;

        usb_host_client_handle_t client = nullptr;
        if (usb_host_client_register(&cfg, &client) != ESP_OK) {
            ESP_LOGE(TAG, "usb_host_client_register failed");
            this->mark_failed();
            return;
        }
        this->bot_.set_client(client);

        xTaskCreatePinnedToCore(CdAudioMicrophone::reader_task_trampoline,
                                "cd_audio", 16384, this, 6, &this->task_, 1);
    }

    void CdAudioMicrophone::on_shutdown() {
        this->playback_state_.store(PlaybackState::STOPPED);
        this->shutting_down_.store(true);
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    void CdAudioMicrophone::start() {
        const PlaybackState cur = this->playback_state_.load();
        if (cur == PlaybackState::PAUSED || cur == PlaybackState::OTA_HOLD) {
            return;
        }
        this->state_ = microphone::STATE_RUNNING;
        if (!this->disc_loaded_.load()) {
            return;
        }
        this->playback_state_.store(PlaybackState::PLAYING);
    }

    void CdAudioMicrophone::stop() {
        const PlaybackState cur = this->playback_state_.load();
        if (cur == PlaybackState::PAUSED || cur == PlaybackState::OTA_HOLD) {
            return;
        }
        this->playback_state_.store(PlaybackState::STOPPED);
        this->state_ = microphone::STATE_STOPPED;
    }

    void CdAudioMicrophone::pause_playback() {
        this->playback_state_.store(PlaybackState::PAUSED);
        this->state_ = microphone::STATE_STOPPED;
    }

    void CdAudioMicrophone::resume_playback() {
        this->playback_state_.store(PlaybackState::PLAYING);
        this->state_ = microphone::STATE_RUNNING;
    }

    void CdAudioMicrophone::stop_playback() {
        this->playback_state_.store(PlaybackState::STOPPED);
        this->state_ = microphone::STATE_STOPPED;
        {
            std::lock_guard<std::mutex> lock(this->meta_mutex_);
            this->session_.sector_offset = 0;
            this->session_.elapsed_sec = 0;
        }
        this->enqueue_cmd(CmdKind::STOP_REWIND, 0);
    }

    void CdAudioMicrophone::next_track() {
        this->playback_state_.store(PlaybackState::PLAYING);
        this->state_ = microphone::STATE_RUNNING;
        this->enqueue_cmd(CmdKind::SKIP, 1);
    }

    void CdAudioMicrophone::prev_track() {
        this->playback_state_.store(PlaybackState::PLAYING);
        this->state_ = microphone::STATE_RUNNING;
        this->enqueue_cmd(CmdKind::SKIP, -1);
    }

    void CdAudioMicrophone::select_track(uint8_t track_num) {
        if (track_num == 0) {
            return;
        }
        this->playback_state_.store(PlaybackState::PLAYING);
        this->state_ = microphone::STATE_RUNNING;
        this->enqueue_cmd(CmdKind::JUMP, static_cast<int8_t>(track_num));
    }

    void CdAudioMicrophone::eject() {
        this->playback_state_.store(PlaybackState::STOPPED);
        this->state_ = microphone::STATE_STOPPED;
        this->enqueue_cmd(CmdKind::EJECT, 0);
    }

    void CdAudioMicrophone::cycle_repeat_mode() {
        const auto next = static_cast<RepeatMode>((static_cast<uint8_t>(this->repeat_mode_.load()) + 1) % 3);
        this->repeat_mode_.store(next);
    }

    const char *CdAudioMicrophone::repeat_mode_str() const {
        switch (this->repeat_mode()) {
            case RepeatMode::ONE:
                return "One";
            case RepeatMode::ALL:
                return "All";
            default:
                return "Off";
        }
    }

    void CdAudioMicrophone::prepare_for_ota() {
        const PlaybackState prev = this->playback_state_.exchange(PlaybackState::OTA_HOLD);
        this->pre_ota_state_.store(prev);
        this->state_ = microphone::STATE_STOPPED;
        vTaskDelay(pdMS_TO_TICKS(120));

        uint8_t trk = 0;
        uint32_t off = 0;
        {
            std::lock_guard<std::mutex> lock(this->meta_mutex_);
            trk = this->session_.current_track;
            off = this->session_.sector_offset;
        }
        if (this->disc_loaded_.load() && trk > 0) {
            this->resume_store_.save(ResumePoint{trk, off, prev == PlaybackState::PAUSED});
        }
    }

    void CdAudioMicrophone::cancel_ota() {
        (void) this->resume_store_.consume();
        const PlaybackState restore = this->disc_loaded_.load()
                                          ? this->pre_ota_state_.load()
                                          : PlaybackState::STOPPED;
        this->playback_state_.store(restore);
        this->state_ =
                (restore == PlaybackState::PLAYING) ? microphone::STATE_RUNNING : microphone::STATE_STOPPED;
    }

    uint8_t CdAudioMicrophone::current_track() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->session_.current_track;
    }

    uint8_t CdAudioMicrophone::total_tracks() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->session_.total_tracks;
    }

    uint32_t CdAudioMicrophone::elapsed_sec() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->session_.elapsed_sec;
    }

    uint32_t CdAudioMicrophone::track_duration_sec() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        for (const auto &t: this->session_.tracks) {
            if (!t.is_data && t.track_num == this->session_.current_track && t.end_lba > t.start_lba) {
                return (t.end_lba - t.start_lba) / 75U;
            }
        }
        return 0;
    }

    uint32_t CdAudioMicrophone::disc_total_sec() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        if (this->repeat_mode() == RepeatMode::ONE) {
            for (const auto &t: this->session_.tracks) {
                if (!t.is_data && t.track_num == this->session_.current_track && t.end_lba > t.start_lba) {
                    return (t.end_lba - t.start_lba) / 75U;
                }
            }
            return 0;
        }
        uint64_t sectors = 0;
        for (const auto &t: this->session_.tracks) {
            if (!t.is_data && t.end_lba > t.start_lba) {
                sectors += (t.end_lba - t.start_lba);
            }
        }
        return static_cast<uint32_t>(sectors / 75ULL);
    }

    uint32_t CdAudioMicrophone::disc_elapsed_sec() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        if (this->repeat_mode() == RepeatMode::ONE) {
            return this->session_.elapsed_sec;
        }
        uint64_t prior_sectors = 0;
        for (const auto &t: this->session_.tracks) {
            if (t.is_data) {
                continue;
            }
            if (t.track_num == this->session_.current_track) {
                break;
            }
            if (t.end_lba > t.start_lba) {
                prior_sectors += (t.end_lba - t.start_lba);
            }
        }
        return static_cast<uint32_t>(prior_sectors / 75ULL) + this->session_.elapsed_sec;
    }

    uint8_t CdAudioMicrophone::disc_progress_permille() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        if (!this->disc_loaded_.load()) {
            return 0;
        }
        size_t total_audio = 0;
        size_t cur_pos = 0;
        uint32_t cur_dur = 0;
        bool found = false;

        for (const auto &t: this->session_.tracks) {
            if (t.is_data) {
                continue;
            }
            if (t.track_num == this->session_.current_track) {
                cur_pos = total_audio;
                cur_dur = (t.end_lba > t.start_lba) ? (t.end_lba - t.start_lba) / 75U : 0;
                found = true;
            }
            ++total_audio;
        }
        if (!found || total_audio == 0) {
            return 0;
        }
        const float frac =
                (cur_dur > 0)
                    ? std::min(1.0f, static_cast<float>(this->session_.elapsed_sec) / cur_dur)
                    : 0.0f;
        const float overall = (static_cast<float>(cur_pos) + frac) / static_cast<float>(total_audio);
        return static_cast<uint8_t>(std::clamp(overall * 100.0f, 0.0f, 100.0f));
    }

    std::string CdAudioMicrophone::current_title() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->session_.cur_title;
    }

    std::string CdAudioMicrophone::current_artist() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->session_.cur_artist;
    }

    std::string CdAudioMicrophone::current_album() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->session_.album_title;
    }

    std::string CdAudioMicrophone::track_picker_options() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        std::string out;
        for (const auto &t: this->session_.tracks) {
            if (t.is_data) {
                continue;
            }
            if (!out.empty()) {
                out.push_back('\n');
            }
            char prefix[16];
            if (!t.title.empty()) {
                std::snprintf(prefix, sizeof(prefix), "%02u - ", t.track_num);
                out += prefix;
                out += t.title;
            } else {
                std::snprintf(prefix, sizeof(prefix), "Track %02u", t.track_num);
                out += prefix;
            }
        }
        return out.empty() ? std::string("No Disc") : out;
    }

    uint8_t CdAudioMicrophone::audio_track_at_index(size_t index) const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        size_t seen = 0;
        for (const auto &t: this->session_.tracks) {
            if (t.is_data) {
                continue;
            }
            if (seen == index) {
                return t.track_num;
            }
            ++seen;
        }
        return 0;
    }

    std::string CdAudioMicrophone::drive_vendor() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->drive_vendor_;
    }

    std::string CdAudioMicrophone::drive_model() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->drive_model_;
    }

    std::string CdAudioMicrophone::drive_serial() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->drive_serial_;
    }

    void CdAudioMicrophone::enqueue_cmd(CmdKind kind, int8_t value) {
        if (this->cmd_queue_ == nullptr) {
            return;
        }
        const PlayerCmd cmd{kind, value};
        xQueueSend(this->cmd_queue_, &cmd, 0);
    }

    bool CdAudioMicrophone::attach_optical_device(uint8_t addr) {
        if (!this->bot_.attach(addr)) {
            return false;
        }
        this->dev_connected_.store(true);
        DriveInfo info = this->disc_.read_drive_info();
        {
            std::lock_guard<std::mutex> lock(this->meta_mutex_);
            this->drive_vendor_ = std::move(info.vendor);
            this->drive_model_ = std::move(info.model);
            this->drive_serial_ = std::move(info.serial);
        }
        ESP_LOGI(TAG, "USB optical drive attached (addr=%u, %s)", addr, this->bot_.status());
        return true;
    }

    void CdAudioMicrophone::detach_optical_device() {
        this->dev_connected_.store(false);
        this->clear_disc_session();
        this->bot_.detach();
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        this->drive_vendor_.clear();
        this->drive_model_.clear();
        this->drive_serial_.clear();
    }

    void CdAudioMicrophone::clear_disc_session() {
        this->disc_gen_.fetch_add(1);
        this->disc_loaded_.store(false);
        this->playback_state_.store(PlaybackState::STOPPED);
        this->state_ = microphone::STATE_STOPPED;
        {
            std::lock_guard<std::mutex> lock(this->meta_mutex_);
            this->session_ = DiscSession{};
        }
        this->flush_rb_.store(true);
    }

    void CdAudioMicrophone::update_now_playing_locked(size_t track_idx) {
        if (track_idx >= this->session_.tracks.size()) {
            this->session_.cur_title.clear();
            this->session_.cur_artist.clear();
            return;
        }
        const auto &t = this->session_.tracks[track_idx];
        this->session_.cur_title = !t.title.empty() ? t.title : this->session_.album_title;
        this->session_.cur_artist = !t.artist.empty() ? t.artist : this->session_.album_artist;
    }

    void CdAudioMicrophone::sync_playback_counters(uint64_t disc_sector_pos) {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        uint64_t cursor = 0;
        for (size_t i = 0; i < this->session_.tracks.size(); ++i) {
            const auto &t = this->session_.tracks[i];
            if (t.is_data || t.end_lba <= t.start_lba) {
                continue;
            }
            const uint64_t len = t.end_lba - t.start_lba;
            if (disc_sector_pos < cursor + len || i + 1 == this->session_.tracks.size()) {
                const uint32_t trk_off =
                        static_cast<uint32_t>(std::min<uint64_t>(disc_sector_pos - cursor, len - 1));
                const uint8_t prev_trk = this->session_.current_track;
                this->session_.current_track = t.track_num;
                this->session_.sector_offset = trk_off;
                this->session_.elapsed_sec = trk_off / 75U;
                if (prev_trk != t.track_num) {
                    this->update_now_playing_locked(i);
                }
                return;
            }
            cursor += len;
        }
    }

    uint64_t CdAudioMicrophone::current_disc_sector() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        uint64_t prior = 0;
        for (const auto &t: this->session_.tracks) {
            if (t.is_data || t.end_lba <= t.start_lba) {
                continue;
            }
            if (t.track_num == this->session_.current_track) {
                break;
            }
            prior += (t.end_lba - t.start_lba);
        }
        return prior + this->session_.sector_offset;
    }

    void CdAudioMicrophone::producer_loop() {
        std::vector<uint8_t> chunk(kSectorsPerRead * kCdSectorBytes);
        std::vector<CdTrack> local_tracks;
        size_t idx = 0;
        uint32_t lba = 0;
        int64_t last_tur_us = 0;

        while (!this->shutting_down_.load()) {
            const PlaybackState pstate = this->playback_state_.load();
            if (pstate == PlaybackState::OTA_HOLD) {
                usb_host_client_handle_events(this->bot_.client(), 0);
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }

            usb_host_client_handle_events(this->bot_.client(),
                                          pstate == PlaybackState::PLAYING ? 0 : pdMS_TO_TICKS(10));

            if (this->pending_detach_.exchange(false)) {
                this->detach_optical_device();
                local_tracks.clear();
            }
            const uint8_t new_addr = this->pending_attach_addr_.exchange(0);
            if (new_addr != 0 && !this->bot_.is_attached()) {
                this->attach_optical_device(new_addr);
            }
            if (!this->dev_connected_.load()) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }

            PlayerCmd cmd{};
            while (xQueueReceive(this->cmd_queue_, &cmd, 0) == pdTRUE) {
                if (cmd.kind == CmdKind::EJECT) {
                    this->disc_.eject();
                    this->clear_disc_session();
                    local_tracks.clear();
                } else if (cmd.kind == CmdKind::STOP_REWIND && !local_tracks.empty()) {
                    const size_t first = find_first_audio_index(local_tracks);
                    if (first < local_tracks.size()) {
                        idx = first;
                        lba = local_tracks[idx].start_lba;
                        std::lock_guard<std::mutex> lock(this->meta_mutex_);
                        this->session_.current_track = local_tracks[idx].track_num;
                        this->session_.sector_offset = 0;
                        this->session_.elapsed_sec = 0;
                        this->update_now_playing_locked(idx);
                    }
                    this->flush_rb_.store(true);
                } else if (cmd.kind == CmdKind::SKIP && !local_tracks.empty()) {
                    const int next =
                            std::clamp<int>(static_cast<int>(idx) + cmd.value, 0,
                                            static_cast<int>(local_tracks.size()) - 1);
                    idx = static_cast<size_t>(next);
                    lba = local_tracks[idx].start_lba;
                    {
                        std::lock_guard<std::mutex> lock(this->meta_mutex_);
                        this->session_.current_track = local_tracks[idx].track_num;
                        this->session_.sector_offset = 0;
                        this->session_.elapsed_sec = 0;
                        this->update_now_playing_locked(idx);
                    }
                    this->flush_rb_.store(true);
                } else if (cmd.kind == CmdKind::JUMP && !local_tracks.empty()) {
                    const auto target = static_cast<uint8_t>(cmd.value);
                    for (size_t i = 0; i < local_tracks.size(); ++i) {
                        if (!local_tracks[i].is_data && local_tracks[i].track_num == target) {
                            idx = i;
                            lba = local_tracks[idx].start_lba;
                            {
                                std::lock_guard<std::mutex> lock(this->meta_mutex_);
                                this->session_.current_track = local_tracks[idx].track_num;
                                this->session_.sector_offset = 0;
                                this->session_.elapsed_sec = 0;
                                this->update_now_playing_locked(idx);
                            }
                            this->flush_rb_.store(true);
                            break;
                        }
                    }
                }
            }

            const int64_t now_us = esp_timer_get_time();
            if (this->disc_loaded_.load() && (now_us - last_tur_us) >= kTurIntervalUs) {
                last_tur_us = now_us;
                if (!this->disc_.test_unit_ready(1000)) {
                    this->clear_disc_session();
                    local_tracks.clear();
                    continue;
                }
            }

            if (!this->disc_loaded_.load()) {
                if (!this->disc_.test_unit_ready(1500)) {
                    vTaskDelay(pdMS_TO_TICKS(400));
                    continue;
                }
                DiscToc toc{};
                if (!this->disc_.read_disc_toc(toc)) {
                    vTaskDelay(pdMS_TO_TICKS(500));
                    continue;
                }
                const size_t first = find_first_audio_index(toc.tracks);
                if (first >= toc.tracks.size()) {
                    vTaskDelay(pdMS_TO_TICKS(500));
                    continue;
                }

                uint8_t audio_count = 0;
                for (const auto &tr: toc.tracks) {
                    if (!tr.is_data) {
                        ++audio_count;
                    }
                }

                idx = first;
                uint32_t start_off = 0;
                PlaybackState next_state = PlaybackState::PLAYING;
                if (const auto saved = this->resume_store_.consume()) {
                    for (size_t i = 0; i < toc.tracks.size(); ++i) {
                        const auto &cand = toc.tracks[i];
                        if (!cand.is_data && cand.track_num == saved->track_num) {
                            const uint32_t max_off =
                                    (cand.end_lba > cand.start_lba) ? (cand.end_lba - cand.start_lba - 1) : 0;
                            start_off = std::min(saved->sector_offset, max_off);
                            idx = i;
                            next_state = saved->was_paused ? PlaybackState::PAUSED : PlaybackState::PLAYING;
                            break;
                        }
                    }
                }

                lba = toc.tracks[idx].start_lba + start_off;
                local_tracks = toc.tracks;
                {
                    std::lock_guard<std::mutex> lock(this->meta_mutex_);
                    this->session_.tracks = std::move(toc.tracks);
                    this->session_.album_title = std::move(toc.album_title);
                    this->session_.album_artist = std::move(toc.album_artist);
                    this->session_.current_track = local_tracks[idx].track_num;
                    this->session_.total_tracks = audio_count;
                    this->session_.sector_offset = start_off;
                    this->session_.elapsed_sec = start_off / 75U;
                    this->update_now_playing_locked(idx);
                }

                this->disc_gen_.fetch_add(1);
                this->playback_state_.store(next_state);
                this->state_ = (next_state == PlaybackState::PLAYING)
                                   ? microphone::STATE_RUNNING
                                   : microphone::STATE_STOPPED;
                this->flush_rb_.store(true);
                this->disc_loaded_.store(true);
                ESP_LOGI(TAG, "Disc ready: %u audio tracks", unsigned(audio_count));
                continue;
            }

            if (this->playback_state_.load() != PlaybackState::PLAYING || idx >= local_tracks.size()) {
                vTaskDelay(pdMS_TO_TICKS(30));
                continue;
            }

            const auto &t = local_tracks[idx];
            if (t.is_data || lba >= t.end_lba) {
                const RepeatMode mode = this->repeat_mode();
                if (!t.is_data && mode == RepeatMode::ONE) {
                    lba = t.start_lba;
                    continue;
                }
                const size_t next_idx = find_next_audio_index(local_tracks, idx);
                if (next_idx < local_tracks.size()) {
                    idx = next_idx;
                    lba = local_tracks[idx].start_lba;
                } else if (mode == RepeatMode::ALL) {
                    const size_t first = find_first_audio_index(local_tracks);
                    if (first < local_tracks.size()) {
                        idx = first;
                        lba = local_tracks[idx].start_lba;
                    } else {
                        this->playback_state_.store(PlaybackState::STOPPED);
                    }
                } else {
                    this->playback_state_.store(PlaybackState::STOPPED);
                }
                continue;
            }

            const uint8_t n = static_cast<uint8_t>(std::min<uint32_t>(kSectorsPerRead, t.end_lba - lba));
            const size_t need_bytes = static_cast<size_t>(n) * kCdSectorBytes;
            if (xRingbufferGetCurFreeSize(this->pcm_rb_) < need_bytes) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

            if (this->disc_.read_sectors(lba, n, chunk.data())) {
                xRingbufferSend(this->pcm_rb_, chunk.data(), need_bytes, pdMS_TO_TICKS(200));
                lba += n;
            } else {
                this->clear_disc_session();
                local_tracks.clear();
                vTaskDelay(pdMS_TO_TICKS(300));
            }
        }
    }

    void CdAudioMicrophone::reader_task_trampoline(void *arg) {
        static_cast<CdAudioMicrophone *>(arg)->reader_task();
        vTaskDelete(nullptr);
    }

    void CdAudioMicrophone::reader_task() {
        xTaskCreatePinnedToCore(
            [](void *arg) {
                static_cast<CdAudioMicrophone *>(arg)->producer_loop();
                vTaskDelete(nullptr);
            },
            "cd_usb", 12288, this, 6, &this->usb_task_, 0);

        uint8_t sector[kCdSectorBytes];
        int64_t pace_start_us = 0;
        uint64_t paced_sectors = 0;
        uint64_t track_sectors = 0;
        uint32_t fade_in_frames = 0;
        bool prebuffering = true;

        while (!this->shutting_down_.load()) {
            if (this->flush_rb_.exchange(false)) {
                drain_ringbuf(this->pcm_rb_);
                pace_start_us = 0;
                paced_sectors = 0;
                track_sectors = this->current_disc_sector();
                prebuffering = true;
                fade_in_frames = kFadeInFrames;
                continue;
            }

            if (!this->disc_loaded_.load() || this->playback_state_.load() != PlaybackState::PLAYING) {
                pace_start_us = 0;
                paced_sectors = 0;
                prebuffering = true;
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }

            if (prebuffering) {
                const size_t used = kRbBytes - xRingbufferGetCurFreeSize(this->pcm_rb_);
                if (used < kPrebufferBytes) {
                    vTaskDelay(pdMS_TO_TICKS(15));
                    continue;
                }
                prebuffering = false;
                pace_start_us = esp_timer_get_time();
                paced_sectors = 0;
            }

            const uint32_t sector_gen = this->disc_gen_.load();
            size_t got = 0;
            while (got < kCdSectorBytes && !this->shutting_down_.load()) {
                size_t part = 0;
                auto *p = static_cast<uint8_t *>(
                    xRingbufferReceiveUpTo(this->pcm_rb_, &part, pdMS_TO_TICKS(50), kCdSectorBytes - got));
                if (p == nullptr) {
                    break;
                }
                std::memcpy(sector + got, p, part);
                vRingbufferReturnItem(this->pcm_rb_, p);
                got += part;
            }

            if (sector_gen != this->disc_gen_.load() || this->flush_rb_.load()) {
                pace_start_us = 0;
                paced_sectors = 0;
                prebuffering = true;
                continue;
            }

            if (got != kCdSectorBytes) {
                prebuffering = true;
                continue;
            }

            if (fade_in_frames > 0) {
                auto *samples = reinterpret_cast<int16_t *>(sector);
                constexpr size_t kFramesPerSector = kCdSectorBytes / 4;
                for (size_t f = 0; f < kFramesPerSector && fade_in_frames > 0; ++f) {
                    const float gain = 1.0f - (static_cast<float>(fade_in_frames) / kFadeInFrames);
                    samples[2 * f] = static_cast<int16_t>(samples[2 * f] * gain);
                    samples[2 * f + 1] = static_cast<int16_t>(samples[2 * f + 1] * gain);
                    --fade_in_frames;
                }
            }

            this->publish_audio_(std::span<uint8_t>(sector, kCdSectorBytes), this->audio_stream_info_);
            paced_sectors += 1;
            track_sectors += 1;

            if (this->repeat_mode() == RepeatMode::ONE) {
                const uint32_t trk_len = this->track_duration_sec() * 75U;
                const uint64_t disc_pos = this->current_disc_sector();
                uint32_t off = 0;
                {
                    std::lock_guard<std::mutex> lock(this->meta_mutex_);
                    off = this->session_.sector_offset;
                }
                const uint64_t base = (disc_pos >= off) ? (disc_pos - off) : 0;
                if (trk_len > 0 && track_sectors >= base + trk_len) {
                    track_sectors = base;
                }
            } else if (this->repeat_mode() == RepeatMode::ALL) {
                const uint64_t total_sectors = static_cast<uint64_t>(this->disc_total_sec()) * 75ULL;
                if (total_sectors > 0 && track_sectors >= total_sectors) {
                    track_sectors = 0;
                }
            }
            this->sync_playback_counters(track_sectors);

            const int64_t target_us =
                    pace_start_us + static_cast<int64_t>((paced_sectors * 40000ULL) / 3ULL);
            const int64_t wait_us = target_us - esp_timer_get_time();
            if (wait_us > 1000) {
                vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(wait_us / 1000)));
            }
        }
    }
} // namespace esphome::cd_audio
