#include "usb_bot.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace esphome::cd_audio {
    namespace {
        constexpr uint32_t kCbwSig = 0x43425355U; // "USBC"
        constexpr uint32_t kCswSig = 0x53425355U; // "USBS"
        constexpr size_t kDefaultInCap = 16U * 2352U; // 37,632 bytes (already multiple of 64)

        struct __attribute__((packed)) Cbw {
            uint32_t sig{kCbwSig};
            uint32_t tag{0};
            uint32_t data_len{0};
            uint8_t flags{0x80};
            uint8_t lun{0};
            uint8_t cb_len{12};
            uint8_t cb[16]{};
        };

        struct __attribute__((packed)) Csw {
            uint32_t sig{0};
            uint32_t tag{0};
            uint32_t residue{0};
            uint8_t status{0};
        };

        struct TransferWait {
            bool done{false};
        };

        void on_transfer_done(usb_transfer_t *x) {
            static_cast<TransferWait *>(x->context)->done = true;
        }

        size_t round_up_fs_mps(size_t len) {
            return (len + 63U) & ~size_t(63U);
        }
    } // namespace

    bool UsbBotTransport::attach(uint8_t addr) {
        if (this->dev_ != nullptr || this->client_ == nullptr) {
            return this->dev_ != nullptr;
        }
        std::snprintf(this->status_, sizeof(this->status_), "opening addr=%u", addr);

        esp_err_t err = usb_host_device_open(this->client_, addr, &this->dev_);
        if (err != ESP_OK) {
            std::snprintf(this->status_, sizeof(this->status_),
                          "open_err=0x%x addr=%u", static_cast<unsigned>(err), addr);
            return false;
        }

        const usb_config_desc_t *cfg = nullptr;
        err = usb_host_get_active_config_descriptor(this->dev_, &cfg);
        if (err != ESP_OK || cfg == nullptr) {
            std::snprintf(this->status_, sizeof(this->status_),
                          "cfg_err=0x%x addr=%u", static_cast<unsigned>(err), addr);
            this->detach();
            return false;
        }

        int offset = 0;
        const auto *desc = reinterpret_cast<const usb_standard_desc_t *>(cfg);
        while ((desc = usb_parse_next_descriptor(desc, cfg->wTotalLength, &offset)) != nullptr) {
            if (desc->bDescriptorType != USB_B_DESCRIPTOR_TYPE_INTERFACE) {
                continue;
            }
            const auto *intf = reinterpret_cast<const usb_intf_desc_t *>(desc);
            if (intf->bInterfaceClass != 0x08) {
                continue;
            }

            uint8_t found_in = 0;
            uint8_t found_out = 0;
            int ep_off = offset;
            const usb_standard_desc_t *sub = desc;
            while ((sub = usb_parse_next_descriptor(sub, cfg->wTotalLength, &ep_off)) != nullptr) {
                if (sub->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
                    break;
                }
                if (sub->bDescriptorType != USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
                    continue;
                }
                const auto *ep = reinterpret_cast<const usb_ep_desc_t *>(sub);
                if ((ep->bmAttributes & 0x03) != USB_BM_ATTRIBUTES_XFER_BULK) {
                    continue;
                }
                if ((ep->bEndpointAddress & 0x80) != 0) {
                    found_in = ep->bEndpointAddress;
                } else {
                    found_out = ep->bEndpointAddress;
                }
            }

            if (found_in != 0 && found_out != 0) {
                this->iface_num_ = intf->bInterfaceNumber;
                this->ep_in_ = found_in;
                this->ep_out_ = found_out;
                break;
            }
        }

        if (this->ep_in_ == 0 || this->ep_out_ == 0) {
            std::snprintf(this->status_, sizeof(this->status_), "no_bulk_ep addr=%u", addr);
            this->detach();
            return false;
        }

        if (usb_host_interface_claim(this->client_, this->dev_, this->iface_num_, 0) != ESP_OK) {
            std::snprintf(this->status_, sizeof(this->status_), "claim_failed");
            this->detach();
            return false;
        }

        if (!this->alloc_transfers()) {
            std::snprintf(this->status_, sizeof(this->status_), "xfer_alloc_failed");
            this->detach();
            return false;
        }

        std::snprintf(this->status_, sizeof(this->status_),
                      "attached in=0x%02X out=0x%02X", this->ep_in_, this->ep_out_);
        usb_host_endpoint_clear(this->dev_, this->ep_in_);
        usb_host_endpoint_clear(this->dev_, this->ep_out_);
        vTaskDelay(pdMS_TO_TICKS(50));
        return true;
    }

    void UsbBotTransport::detach() {
        this->free_transfers();
        if (this->dev_ != nullptr && this->client_ != nullptr) {
            usb_host_interface_release(this->client_, this->dev_, this->iface_num_);
            usb_host_device_close(this->client_, this->dev_);
        }
        this->dev_ = nullptr;
        this->ep_in_ = 0;
        this->ep_out_ = 0;
    }

    bool UsbBotTransport::alloc_transfers() {
        this->free_transfers();
        if (usb_host_transfer_alloc(64, 0, &this->out_xfer_) != ESP_OK) {
            return false;
        }
        if (usb_host_transfer_alloc(kDefaultInCap, 0, &this->in_xfer_) != ESP_OK) {
            this->free_transfers();
            return false;
        }
        this->in_capacity_ = kDefaultInCap;
        return true;
    }

    void UsbBotTransport::free_transfers() {
        if (this->out_xfer_ != nullptr) {
            usb_host_transfer_free(this->out_xfer_);
            this->out_xfer_ = nullptr;
        }
        if (this->in_xfer_ != nullptr) {
            usb_host_transfer_free(this->in_xfer_);
            this->in_xfer_ = nullptr;
            this->in_capacity_ = 0;
        }
    }

    void UsbBotTransport::recover_endpoint(uint8_t ep) const {
        if (this->dev_ == nullptr || this->client_ == nullptr) {
            return;
        }
        usb_host_endpoint_halt(this->dev_, ep);
        usb_host_endpoint_flush(this->dev_, ep);
        usb_host_endpoint_clear(this->dev_, ep);
        usb_host_client_handle_events(this->client_, pdMS_TO_TICKS(20));
    }

    bool UsbBotTransport::sync_transfer(usb_transfer_t *xfer, uint8_t ep, uint8_t *buf, size_t len,
                                        uint32_t timeout_ms) {
        if (xfer == nullptr || this->dev_ == nullptr || this->client_ == nullptr) {
            return false;
        }
        const bool is_in = (ep & 0x80) != 0;
        const size_t xfer_len = is_in ? round_up_fs_mps(len) : len;
        if (xfer_len == 0) {
            return true;
        }

        TransferWait wait{};
        xfer->device_handle = this->dev_;
        xfer->bEndpointAddress = ep;
        xfer->num_bytes = xfer_len;
        xfer->timeout_ms = timeout_ms;
        xfer->callback = on_transfer_done;
        xfer->context = &wait;
        if (!is_in && len > 0) {
            std::memcpy(xfer->data_buffer, buf, len);
        }

        bool ok = false;
        bool need_recover = false;
        if (usb_host_transfer_submit(xfer) == ESP_OK) {
            const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms + 500);
            while (!wait.done && !this->shutting_down_.load() &&
                   static_cast<int32_t>(deadline - xTaskGetTickCount()) > 0) {
                usb_host_client_handle_events(this->client_, pdMS_TO_TICKS(10));
            }
            if (wait.done && xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
                if (is_in && len > 0) {
                    std::memcpy(buf, xfer->data_buffer, std::min<size_t>(len, xfer->actual_num_bytes));
                }
                ok = true;
            } else if (wait.done) {
                need_recover = true;
            }
        }

        if (need_recover && !this->shutting_down_.load()) {
            this->recover_endpoint(ep);
        }
        return ok;
    }

    bool UsbBotTransport::command_in(const uint8_t cdb[12], uint8_t *data_in, uint32_t len,
                                     uint32_t timeout_ms) {
        if (this->dev_ == nullptr || this->shutting_down_.load()) {
            return false;
        }

        Cbw cbw{};
        cbw.tag = this->tag_++;
        cbw.data_len = len;
        cbw.flags = (len > 0) ? 0x80 : 0x00;
        std::memcpy(cbw.cb, cdb, 12);

        if (!this->sync_transfer(this->out_xfer_, this->ep_out_,
                                 reinterpret_cast<uint8_t *>(&cbw), sizeof(cbw), timeout_ms)) {
            return false;
        }

        if (len > 0) {
            const size_t aligned = round_up_fs_mps(len);
            if (aligned > this->in_capacity_) {
                usb_transfer_t *bigger = nullptr;
                if (usb_host_transfer_alloc(aligned, 0, &bigger) != ESP_OK) {
                    return false;
                }
                usb_host_transfer_free(this->in_xfer_);
                this->in_xfer_ = bigger;
                this->in_capacity_ = aligned;
            }
            if (!this->sync_transfer(this->in_xfer_, this->ep_in_, data_in, len, timeout_ms)) {
                return false;
            }
        }

        Csw csw{};
        return this->sync_transfer(this->in_xfer_, this->ep_in_,
                                   reinterpret_cast<uint8_t *>(&csw), sizeof(csw), timeout_ms) &&
               csw.sig == kCswSig && csw.tag == cbw.tag && csw.status == 0;
    }

    std::string UsbBotTransport::usb_serial_string() const {
        std::string serial;
        if (this->dev_ == nullptr) {
            return serial;
        }
        usb_device_info_t info{};
        if (usb_host_device_info(this->dev_, &info) == ESP_OK &&
            info.str_desc_serial_num != nullptr) {
            const usb_str_desc_t *sd = info.str_desc_serial_num;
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
        return serial;
    }
} // namespace esphome::cd_audio
