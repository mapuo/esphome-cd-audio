#include "esp_system.h"
#include "esp_timer.h"
#include "cd_audio_mic.h"

#include <algorithm>
#include <cstring>

#include "esphome/core/log.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"

namespace esphome::cd_audio {
    static const char *const TAG = "cd_audio";
    static constexpr uint32_t kCbwSig = 0x43425355;
    static constexpr uint32_t kCswSig = 0x53425355;
    static constexpr uint8_t kSectorsPerRead = 16; // 37,632 bytes (~213.3 ms) bulk read-ahead
    static constexpr size_t kRbBytes = kCdSectorBytes * 120; // ~1.6 s cushion in PSRAM

    struct __attribute__((packed)) Cbw {
        uint32_t sig{kCbwSig};
        uint32_t tag{0};
        uint32_t data_len{0};
        uint8_t flags{0};
        uint8_t lun{0};
        uint8_t cdb_len{12};
        uint8_t cdb[16]{};
    };

    struct __attribute__((packed)) Csw {
        uint32_t sig{0};
        uint32_t tag{0};
        uint32_t residue{0};
        uint8_t status{0};
    };

    static uint32_t be32(const uint8_t *p) {
        return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
    }

    struct BulkWait {
        bool done{false};
    };

    static void xfer_done(usb_transfer_t *x) {
        static_cast<BulkWait *>(x->context)->done = true;
    }

    static bool sync_bulk(usb_host_client_handle_t client, usb_device_handle_t dev,
                          uint8_t ep, uint8_t *buf, size_t len, uint32_t timeout_ms) {
        const bool is_in = (ep & 0x80) != 0;
        const size_t xfer_len = is_in ? ((len + 63) & ~size_t(63)) : len;
        if (xfer_len == 0)
            return true;

        usb_transfer_t *x = nullptr;
        if (usb_host_transfer_alloc(xfer_len, 0, &x) != ESP_OK)
            return false;

        BulkWait wait{};
        x->device_handle = dev;
        x->bEndpointAddress = ep;
        x->num_bytes = xfer_len;
        x->timeout_ms = timeout_ms;
        x->callback = xfer_done;
        x->context = &wait;
        if (!is_in && len > 0)
            std::memcpy(x->data_buffer, buf, len);

        bool ok = false;
        if (usb_host_transfer_submit(x) == ESP_OK) {
            const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms + 500);
            while (!wait.done && static_cast<int32_t>(deadline - xTaskGetTickCount()) > 0) {
                usb_host_client_handle_events(client, pdMS_TO_TICKS(10));
            }
            if (wait.done && x->status == USB_TRANSFER_STATUS_COMPLETED) {
                if (is_in && len > 0)
                    std::memcpy(buf, x->data_buffer, std::min<size_t>(len, x->actual_num_bytes));
                ok = true;
            }
        }
        usb_host_transfer_free(x);
        return ok;
    }

    void CdAudioMicrophone::setup() {
        ESP_LOGW(TAG, "Last reset reason: %d", static_cast<int>(esp_reset_reason()));
        this->audio_stream_info_ = audio::AudioStreamInfo(16, 2, 44100);

        this->pcm_rb_ = xRingbufferCreateWithCaps(
            kRbBytes, RINGBUF_TYPE_BYTEBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!this->pcm_rb_) {
            ESP_LOGE(TAG, "PSRAM ring buffer allocation failed");
            this->mark_failed();
            return;
        }

        usb_host_client_config_t cfg{};
        cfg.is_synchronous = false;
        cfg.max_num_event_msg = 6;
        cfg.async.callback_arg = this;
        cfg.async.client_event_callback = [](const usb_host_client_event_msg_t *msg, void *arg) {
            auto *self = static_cast<CdAudioMicrophone *>(arg);
            if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
                self->pending_attach_addr_.store(msg->new_dev.address);
            } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
                self->pending_detach_.store(true);
            }
        };

        if (usb_host_client_register(&cfg, &this->client_) != ESP_OK) {
            ESP_LOGE(TAG, "usb_host_client_register failed");
            this->mark_failed();
            return;
        }
        xTaskCreatePinnedToCore(reader_task_trampoline, "cd_audio", 16384, this, 6, &this->task_, 1);
    }

    void CdAudioMicrophone::dump_config() {
        ESP_LOGCONFIG(TAG, "CD-DA USB Optical Microphone (44100 Hz, 16-bit, 2 ch)");
    }

    void CdAudioMicrophone::start() {
        if (this->user_paused_.load()) {
            return;
        }
        this->want_play_.store(true);
        this->state_ = microphone::STATE_RUNNING;
    }

    void CdAudioMicrophone::pause_playback() {
        this->user_paused_.store(true);
        this->want_play_.store(false);
        this->state_ = microphone::STATE_STOPPED;
    }

    void CdAudioMicrophone::resume_playback() {
        this->user_paused_.store(false);
        this->want_play_.store(true);
        this->state_ = microphone::STATE_RUNNING;
    }

    void CdAudioMicrophone::stop() {
        this->want_play_.store(false);
        this->state_ = microphone::STATE_STOPPED;
    }

    void CdAudioMicrophone::next_track() {
        this->track_skip_.fetch_add(1);
        this->user_paused_.store(false);
    }

    void CdAudioMicrophone::prev_track() {
        this->track_skip_.fetch_sub(1);
        this->user_paused_.store(false);
    }

    void CdAudioMicrophone::eject() {
        this->eject_req_.store(true);
        this->user_paused_.store(false);
    }

    void CdAudioMicrophone::select_track(uint8_t track_num) {
        if (track_num == 0)
            return;
        this->user_paused_.store(false);
        this->want_play_.store(true);
        this->state_ = microphone::STATE_RUNNING;
        this->target_track_.store(track_num);
    }

    void CdAudioMicrophone::cycle_repeat_mode() {
        const uint8_t next = (this->repeat_mode_.load() + 1) % 3;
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

    std::string CdAudioMicrophone::track_picker_options() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        std::string out;
        for (const auto &t: this->tracks_) {
            if (t.is_data)
                continue;
            if (!out.empty())
                out.push_back('\n');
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
        for (const auto &t: this->tracks_) {
            if (t.is_data)
                continue;
            if (seen == index)
                return t.track_num;
            ++seen;
        }
        return 0;
    }

    static std::string trim_ascii(const uint8_t *src, size_t len) {
        std::string out;
        out.reserve(len);
        for (size_t i = 0; i < len; ++i) {
            const uint8_t c = src[i];
            if (c == 0x00)
                break;
            if (c >= 0x20 && c <= 0x7E)
                out.push_back(static_cast<char>(c));
        }
        while (!out.empty() && out.back() == ' ')
            out.pop_back();
        size_t start = 0;
        while (start < out.size() && out[start] == ' ')
            ++start;
        return out.substr(start);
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

    void CdAudioMicrophone::read_drive_inquiry() {
        std::string vendor;
        std::string model;
        std::string serial;

        // Standard 36-byte INQUIRY (64-byte buffer for Full-Speed Bulk-IN alignment)
        uint8_t std_inq[64]{};
        uint8_t std_cdb[12]{0x12, 0x00, 0x00, 0x00, 36, 0x00, 0, 0, 0, 0, 0, 0};
        if (this->bot_command_in(std_cdb, std_inq, sizeof(std_inq), 3000)) {
            vendor = trim_ascii(std_inq + 8, 8);
            model = trim_ascii(std_inq + 16, 16);
        }

        // VPD page 0x80: Unit Serial Number (EVPD = 1)
        uint8_t vpd[64]{};
        uint8_t vpd_cdb[12]{0x12, 0x01, 0x80, 0x00, sizeof(vpd), 0x00, 0, 0, 0, 0, 0, 0};
        if (this->bot_command_in(vpd_cdb, vpd, sizeof(vpd), 3000) && vpd[1] == 0x80) {
            const size_t slen = std::min<size_t>(vpd[3], sizeof(vpd) - 4);
            serial = trim_ascii(vpd + 4, slen);
        }
        // Fallback: read the USB bridge's iSerialNumber string descriptor cached by USB Host
        if (serial.empty() && this->dev_ != nullptr) {
            usb_device_info_t dev_info{};
            if (usb_host_device_info(this->dev_, &dev_info) == ESP_OK &&
                dev_info.str_desc_serial_num != nullptr) {
                const usb_str_desc_t *sd = dev_info.str_desc_serial_num;
                if (sd->bLength > 2) {
                    const size_t chars = (sd->bLength - 2) / 2;
                    for (size_t i = 0; i < chars; ++i) {
                        const uint16_t wc = sd->wData[i];
                        if (wc >= 0x20 && wc <= 0x7E) {
                            serial.push_back(static_cast<char>(wc));
                        }
                    }
                }
            }
        }

        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        this->drive_vendor_ = std::move(vendor);
        this->drive_model_ = std::move(model);
        this->drive_serial_ = std::move(serial);
    }

    bool CdAudioMicrophone::attach_optical_device(uint8_t addr) {
        std::snprintf(this->usb_status_, sizeof(this->usb_status_), "new_dev_seen");
        if (usb_host_device_open(this->client_, addr, &this->dev_) != ESP_OK) {
            std::snprintf(this->usb_status_, sizeof(this->usb_status_), "open_failed");
            return false;
        }
        const usb_config_desc_t *cfg = nullptr;
        if (usb_host_get_active_config_descriptor(this->dev_, &cfg) != ESP_OK) {
            std::snprintf(this->usb_status_, sizeof(this->usb_status_), "cfg_desc_failed");
            this->detach_optical_device();
            return false;
        }

        int offset = 0;
        const auto *desc = reinterpret_cast<const usb_standard_desc_t *>(cfg);
        while ((desc = usb_parse_next_descriptor(desc, cfg->wTotalLength, &offset)) != nullptr) {
            if (desc->bDescriptorType != USB_B_DESCRIPTOR_TYPE_INTERFACE)
                continue;
            const auto *intf = reinterpret_cast<const usb_intf_desc_t *>(desc);
            if (intf->bInterfaceClass != 0x08)
                continue;

            uint8_t found_in = 0;
            uint8_t found_out = 0;
            int ep_off = offset;
            const usb_standard_desc_t *sub = desc;
            while ((sub = usb_parse_next_descriptor(sub, cfg->wTotalLength, &ep_off)) != nullptr) {
                if (sub->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE)
                    break;
                if (sub->bDescriptorType != USB_B_DESCRIPTOR_TYPE_ENDPOINT)
                    continue;
                const auto *ep = reinterpret_cast<const usb_ep_desc_t *>(sub);
                if ((ep->bmAttributes & 0x03) != USB_BM_ATTRIBUTES_XFER_BULK)
                    continue;
                if (ep->bEndpointAddress & 0x80)
                    found_in = ep->bEndpointAddress;
                else
                    found_out = ep->bEndpointAddress;
            }

            if (found_in && found_out) {
                this->iface_num_ = intf->bInterfaceNumber;
                this->ep_in_ = found_in;
                this->ep_out_ = found_out;
                break;
            }
        }

        if (!this->ep_in_ || !this->ep_out_) {
            this->detach_optical_device();
            return false;
        }
        if (usb_host_interface_claim(this->client_, this->dev_, this->iface_num_, 0) != ESP_OK) {
            std::snprintf(this->usb_status_, sizeof(this->usb_status_), "claim_failed");
            this->detach_optical_device();
            return false;
        }
        std::snprintf(this->usb_status_, sizeof(this->usb_status_),
                      "attached in=0x%02X out=0x%02X", this->ep_in_, this->ep_out_);
        this->read_drive_inquiry();
        this->dev_connected_.store(true);
        ESP_LOGI(TAG, "USB optical drive attached (addr=%u, %s)", addr, this->usb_status_);
        return true;
    }

    void CdAudioMicrophone::detach_optical_device() {
        this->dev_connected_.store(false);
        this->disc_loaded_.store(false);
        this->current_track_.store(0);
        this->target_track_.store(0);
        this->tracks_.clear();
        this->update_now_playing_text(SIZE_MAX);
        this->flush_rb_.store(true);
        this->disc_gen_.fetch_add(1);
        this->user_paused_.store(false);
        if (this->dev_) {
            usb_host_interface_release(this->client_, this->dev_, this->iface_num_);
            usb_host_device_close(this->client_, this->dev_);
            this->dev_ = nullptr;
        }
        this->ep_in_ = 0;
        this->ep_out_ = 0;

        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        this->drive_vendor_.clear();
        this->drive_model_.clear();
        this->drive_serial_.clear();
    }

    void CdAudioMicrophone::on_shutdown() {
        this->want_play_.store(false);
        this->shutting_down_.store(true);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    bool CdAudioMicrophone::bot_command_in(const uint8_t cdb[12], uint8_t *data_in,
                                           uint32_t len, uint32_t timeout_ms) {
        if (!this->dev_)
            return false;
        Cbw cbw{};
        cbw.tag = this->tag_++;
        cbw.data_len = len;
        cbw.flags = (len > 0) ? 0x80 : 0x00;
        std::memcpy(cbw.cdb, cdb, 12);
        if (!sync_bulk(this->client_, this->dev_, this->ep_out_,
                       reinterpret_cast<uint8_t *>(&cbw), sizeof(cbw), timeout_ms))
            return false;
        if (len > 0 && !sync_bulk(this->client_, this->dev_, this->ep_in_, data_in, len, timeout_ms))
            return false;
        Csw csw{};
        return sync_bulk(this->client_, this->dev_, this->ep_in_,
                         reinterpret_cast<uint8_t *>(&csw), sizeof(csw), timeout_ms) &&
               csw.sig == kCswSig && csw.tag == cbw.tag && csw.status == 0;
    }

    bool CdAudioMicrophone::read_toc() {
        this->tracks_.clear();
        uint8_t toc[804]{};
        uint8_t cdb[12]{0x43, 0x00, 0x00, 0, 0, 0, 1, 0x03, 0x24, 0, 0, 0};
        if (!this->bot_command_in(cdb, toc, sizeof(toc), 5000))
            return false;
        const uint16_t dlen = (uint16_t(toc[0]) << 8) | toc[1];
        if (dlen < 2)
            return false;
        const size_t n = (dlen - 2) / 8;
        for (size_t i = 0; i < n; ++i) {
            const uint8_t *d = toc + 4 + i * 8;
            const uint32_t lba = be32(d + 4);
            if (!this->tracks_.empty())
                this->tracks_.back().end_lba = lba;
            if (d[2] == 0xAA)
                break;
            this->tracks_.push_back({d[2], (d[1] & 0x04) != 0, lba, 0});
        }
        return !this->tracks_.empty();
    }

    bool CdAudioMicrophone::read_cd_sectors(uint32_t lba, uint8_t count, uint8_t *dst) {
        uint8_t cdb[12]{
            0xBE, 0x04,
            uint8_t(lba >> 24), uint8_t(lba >> 16), uint8_t(lba >> 8), uint8_t(lba),
            0x00, 0x00, count, 0x10, 0x00, 0x00,
        };
        return this->bot_command_in(cdb, dst, uint32_t(count) * kCdSectorBytes, 8000);
    }

    void CdAudioMicrophone::reader_task_trampoline(void *arg) {
        static_cast<CdAudioMicrophone *>(arg)->reader_task();
        vTaskDelete(nullptr);
    }

    void CdAudioMicrophone::reader_task() {
        // Producer task: owns USB host client events, TOC, eject, and read-ahead into pcm_rb_
        xTaskCreatePinnedToCore(
            [](void *arg) {
                auto *self = static_cast<CdAudioMicrophone *>(arg);
                std::vector<uint8_t> chunk(kSectorsPerRead * kCdSectorBytes);
                size_t idx = 0;
                uint32_t lba = 0;

                while (!self->shutting_down_.load()) {
                    usb_host_client_handle_events(self->client_, self->want_play_.load() ? 0 : pdMS_TO_TICKS(10));

                    if (self->pending_detach_.exchange(false)) {
                        self->detach_optical_device();
                    }
                    const uint8_t new_addr = self->pending_attach_addr_.exchange(0);
                    if (new_addr != 0 && self->dev_ == nullptr) {
                        self->attach_optical_device(new_addr);
                    }
                    if (!self->dev_connected_.load()) {
                        vTaskDelay(pdMS_TO_TICKS(100));
                        continue;
                    }
                    static int64_t last_tur_us = 0;
                    const int64_t now_us = esp_timer_get_time();
                    if (self->disc_loaded_.load() && (now_us - last_tur_us) >= 200000) {
                        last_tur_us = now_us;
                        uint8_t tur_cdb[12]{0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; // TEST UNIT READY
                        if (!self->bot_command_in(tur_cdb, nullptr, 0, 1000)) {
                            // Physical eject button pressed or tray opened
                            self->disc_gen_.fetch_add(1);
                            self->disc_loaded_.store(false);
                            self->tracks_.clear();
                            self->current_track_.store(0);
                            self->target_track_.store(0);
                            self->elapsed_sec_.store(0);
                            self->update_now_playing_text(SIZE_MAX);
                            self->flush_rb_.store(true);
                            self->user_paused_.store(false);
                            continue;
                        }
                    }

                    if (self->eject_req_.exchange(false)) {
                        uint8_t cdb[12]{0x1B, 0, 0, 0, 0x02, 0, 0, 0, 0, 0, 0, 0};
                        self->bot_command_in(cdb, nullptr, 0, 4000);
                        self->disc_loaded_.store(false);
                        self->tracks_.clear();
                        self->current_track_.store(0);
                        self->target_track_.store(0);
                        self->update_now_playing_text(SIZE_MAX);
                        self->flush_rb_.store(true);
                        self->disc_gen_.fetch_add(1);
                        continue;
                    }

                    if (!self->disc_loaded_.load()) {
                        if (self->read_toc()) {
                            self->disc_gen_.fetch_add(1);
                            self->user_paused_.store(false);
                            self->flush_rb_.store(true);
                            self->total_tracks_.store(self->tracks_.size());
                            idx = 0;
                            while (idx < self->tracks_.size() && self->tracks_[idx].is_data)
                                ++idx;
                            if (idx < self->tracks_.size()) {
                                lba = self->tracks_[idx].start_lba;
                                self->current_track_.store(self->tracks_[idx].track_num);
                                self->read_cd_text();
                                self->update_now_playing_text(idx);
                                self->disc_loaded_.store(true);
                                ESP_LOGI(TAG, "Disc ready: %u tracks", unsigned(self->tracks_.size()));
                            } else {
                                self->disc_loaded_.store(false);
                            }
                        } else {
                            vTaskDelay(pdMS_TO_TICKS(500));
                        }
                        continue;
                    }

                    const int skip = self->track_skip_.exchange(0);
                    if (skip != 0 && !self->tracks_.empty()) {
                        const int next = std::clamp<int>(int(idx) + skip, 0, int(self->tracks_.size()) - 1);
                        idx = size_t(next);
                        lba = self->tracks_[idx].start_lba;
                        self->current_track_.store(self->tracks_[idx].track_num);
                        self->update_now_playing_text(idx);
                        self->elapsed_sec_.store(0);
                        self->flush_rb_.store(true);
                    }

                    const uint8_t jump = self->target_track_.exchange(0);
                    if (jump != 0 && !self->tracks_.empty()) {
                        for (size_t i = 0; i < self->tracks_.size(); ++i) {
                            if (self->tracks_[i].track_num == jump && !self->tracks_[i].is_data) {
                                idx = i;
                                lba = self->tracks_[idx].start_lba;
                                self->current_track_.store(self->tracks_[idx].track_num);
                                self->elapsed_sec_.store(0);
                                self->update_now_playing_text(idx);
                                self->flush_rb_.store(true);
                                break;
                            }
                        }
                    }

                    if (!self->want_play_.load() || idx >= self->tracks_.size()) {
                        vTaskDelay(pdMS_TO_TICKS(30));
                        continue;
                    }

                    const auto &t = self->tracks_[idx];
                    if (t.is_data || lba >= t.end_lba) {
                        const RepeatMode mode = self->repeat_mode();
                        if (!t.is_data && mode == RepeatMode::ONE) {
                            lba = t.start_lba;
                            self->elapsed_sec_.store(0);
                            self->flush_rb_.store(true);
                            continue;
                        }

                        // Advance to next audio track (skipping data tracks)
                        size_t next_idx = idx + 1;
                        while (next_idx < self->tracks_.size() && self->tracks_[next_idx].is_data) {
                            ++next_idx;
                        }

                        if (next_idx < self->tracks_.size()) {
                            idx = next_idx;
                            lba = self->tracks_[idx].start_lba;
                            self->current_track_.store(self->tracks_[idx].track_num);
                            self->update_now_playing_text(idx);
                            self->flush_rb_.store(true);
                        } else if (mode == RepeatMode::ALL) {
                            size_t first_audio = 0;
                            while (first_audio < self->tracks_.size() && self->tracks_[first_audio].is_data) {
                                ++first_audio;
                            }
                            if (first_audio < self->tracks_.size()) {
                                idx = first_audio;
                                lba = self->tracks_[idx].start_lba;
                                self->current_track_.store(self->tracks_[idx].track_num);
                                self->update_now_playing_text(idx);
                                self->flush_rb_.store(true);
                            } else {
                                self->want_play_.store(false);
                                self->current_track_.store(0);
                            }
                        } else {
                            self->want_play_.store(false);
                            self->current_track_.store(0);
                        }
                        continue;
                    }

                    const uint8_t n = uint8_t(std::min<uint32_t>(kSectorsPerRead, t.end_lba - lba));
                    const size_t need_bytes = size_t(n) * kCdSectorBytes;
                    if (xRingbufferGetCurFreeSize(self->pcm_rb_) < need_bytes) {
                        vTaskDelay(pdMS_TO_TICKS(10));
                        continue;
                    }

                    if (self->read_cd_sectors(lba, n, chunk.data())) {
                        xRingbufferSend(self->pcm_rb_, chunk.data(), need_bytes, pdMS_TO_TICKS(200));
                        lba += n;
                    } else {
                        self->disc_loaded_.store(false);
                        self->flush_rb_.store(true);
                        vTaskDelay(pdMS_TO_TICKS(300));
                    }
                }
                vTaskDelete(nullptr);
            },
            "cd_usb", 12288, this, 6, &this->usb_task_, 0);

        // Consumer task (Core 1): pure 1x timed feed into Sendspin with zero USB blocking
        uint8_t sector[kCdSectorBytes];
        int64_t pace_start_us = 0;
        uint64_t paced_sectors = 0;
        uint64_t track_sectors = 0;
        bool prebuffering = true;
        uint32_t fade_in_frames = 0;

        while (!this->shutting_down_.load()) {
            if (this->flush_rb_.exchange(false)) {
                size_t drop_sz = 0;
                while (void *old = xRingbufferReceiveUpTo(this->pcm_rb_, &drop_sz, 0, kCdSectorBytes * 16)) {
                    vRingbufferReturnItem(this->pcm_rb_, old);
                }
                pace_start_us = 0;
                paced_sectors = 0;
                track_sectors = 0;
                this->elapsed_sec_.store(0);
                prebuffering = true;
                fade_in_frames = 441;
                continue;
            }

            if (!this->disc_loaded_.load()) {
                pace_start_us = 0;
                paced_sectors = 0;
                track_sectors = 0;
                this->elapsed_sec_.store(0);
                prebuffering = true;
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }

            if (!this->want_play_.load()) {
                // Hold track_sectors and elapsed_sec_ steady while paused
                pace_start_us = 0;
                paced_sectors = 0;
                prebuffering = true;
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }

            // Wait for ~400 ms cushion before starting the 1x clock
            const size_t used = kRbBytes - xRingbufferGetCurFreeSize(this->pcm_rb_);
            if (prebuffering) {
                if (used < kCdSectorBytes * 30) {
                    vTaskDelay(pdMS_TO_TICKS(15));
                    continue;
                }
                prebuffering = false;
                pace_start_us = esp_timer_get_time();
                paced_sectors = 0;
            }

            // Assemble one exact 2,352-byte sector (handles ring-buffer wraparound cleanly)
            const uint32_t sector_gen = this->disc_gen_.load();
            size_t got = 0;
            while (got < kCdSectorBytes && !this->shutting_down_.load()) {
                size_t part = 0;
                auto *p = static_cast<uint8_t *>(
                    xRingbufferReceiveUpTo(this->pcm_rb_, &part, pdMS_TO_TICKS(50), kCdSectorBytes - got));
                if (!p) {
                    break;
                }
                std::memcpy(sector + got, p, part);
                vRingbufferReturnItem(this->pcm_rb_, p);
                got += part;
            }

            if (sector_gen != this->disc_gen_.load() || this->flush_rb_.load()) {
                // Disc changed or ejected while reading; discard sector instead of publishing
                pace_start_us = 0;
                paced_sectors = 0;
                prebuffering = true;
                continue;
            }

            if (got == kCdSectorBytes) {
                if (fade_in_frames > 0) {
                    auto *samples = reinterpret_cast<int16_t *>(sector);
                    constexpr size_t kFramesPerSector = kCdSectorBytes / 4; // 588 stereo frames
                    for (size_t f = 0; f < kFramesPerSector && fade_in_frames > 0; ++f) {
                        const float gain = 1.0f - (static_cast<float>(fade_in_frames) / 441.0f);
                        samples[2 * f] = static_cast<int16_t>(samples[2 * f] * gain);
                        samples[2 * f + 1] = static_cast<int16_t>(samples[2 * f + 1] * gain);
                        --fade_in_frames;
                    }
                }
                this->publish_audio_(std::span<uint8_t>(sector, kCdSectorBytes), this->audio_stream_info_);
                paced_sectors += 1;
                track_sectors += 1;
                this->elapsed_sec_.store(static_cast<uint32_t>(track_sectors / 75ULL));
                const int64_t target_us =
                        pace_start_us + static_cast<int64_t>((paced_sectors * 40000ULL) / 3ULL);
                const int64_t wait_us = target_us - esp_timer_get_time();
                if (wait_us > 1000) {
                    vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(wait_us / 1000)));
                }
            } else {
                prebuffering = true;
            }
        }
    }

    std::string CdAudioMicrophone::current_title() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->cur_title_;
    }

    std::string CdAudioMicrophone::current_artist() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->cur_artist_;
    }

    std::string CdAudioMicrophone::current_album() const {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        return this->album_title_;
    }

    void CdAudioMicrophone::update_now_playing_text(size_t track_idx) {
        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        if (track_idx >= this->tracks_.size()) {
            this->cur_title_.clear();
            this->cur_artist_.clear();
            this->album_title_.clear();
            return;
        }
        const auto &t = this->tracks_[track_idx];
        this->cur_title_ = !t.title.empty() ? t.title : this->album_title_;
        this->cur_artist_ = !t.artist.empty() ? t.artist : this->album_artist_;
    }

    void CdAudioMicrophone::read_cd_text() {
        {
            std::lock_guard<std::mutex> lock(this->meta_mutex_);
            this->album_title_.clear();
            this->album_artist_.clear();
            this->cur_title_.clear();
            this->cur_artist_.clear();
        }

        // First query the 4-byte header (must be a multiple of 64 bytes on Bulk-IN)
        uint8_t hdr[64]{};
        uint8_t hdr_cdb[12]{0x43, 0x00, 0x05, 0, 0, 0, 0, 0x00, 0x04, 0, 0, 0};
        if (!this->bot_command_in(hdr_cdb, hdr, sizeof(hdr), 4000)) {
            return; // Disc has no CD-TEXT subchannel data
        }
        const uint16_t data_len = (uint16_t(hdr[0]) << 8) | hdr[1];
        if (data_len <= 2) {
            return;
        }
        const uint16_t total = std::min<uint16_t>(uint16_t(data_len + 2), 4608);
        std::vector<uint8_t> raw(total, 0);
        uint8_t cdb[12]{
            0x43, 0x00, 0x05, 0, 0, 0, 0,
            uint8_t(total >> 8), uint8_t(total & 0xFF),
            0, 0, 0,
        };
        if (!this->bot_command_in(cdb, raw.data(), total, 5000)) {
            return;
        }

        std::string titles[100];
        std::string artists[100];
        for (size_t off = 4; off + 18 <= total; off += 18) {
            const uint8_t *p = raw.data() + off;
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
                    // Tab repeats the previous track's string in Red Book CD-TEXT
                    table[trk] = table[trk - 1];
                } else if (trk < 100 && ch >= 0x20) {
                    if (ch < 0x80) {
                        table[trk].push_back(static_cast<char>(ch));
                    } else {
                        // Red Book CD-TEXT single-byte encoding is ISO-8859-1; encode as UTF-8
                        table[trk].push_back(static_cast<char>(0xC0 | (ch >> 6)));
                        table[trk].push_back(static_cast<char>(0x80 | (ch & 0x3F)));
                    }
                }
            }
        }

        std::lock_guard<std::mutex> lock(this->meta_mutex_);
        this->album_title_ = titles[0];
        this->album_artist_ = artists[0];
        for (auto &t: this->tracks_) {
            if (t.track_num < 100) {
                t.title = titles[t.track_num];
                t.artist = artists[t.track_num];
            }
        }
    }
} // namespace esphome::cd_audio
