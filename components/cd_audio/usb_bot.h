#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

#include "usb/usb_host.h"

namespace esphome::cd_audio {
    class UsbBotTransport {
    public:
        explicit UsbBotTransport(const std::atomic<bool> &shutting_down)
            : shutting_down_(shutting_down) {
        }

        ~UsbBotTransport() { this->detach(); }

        UsbBotTransport(const UsbBotTransport &) = delete;

        UsbBotTransport &operator=(const UsbBotTransport &) = delete;

        void set_client(usb_host_client_handle_t client) { this->client_ = client; }
        usb_host_client_handle_t client() const { return this->client_; }

        bool attach(uint8_t addr);

        void detach();

        bool is_attached() const { return this->dev_ != nullptr; }

        // Executes a 12-byte SCSI command with an optional Bulk-IN data phase
        bool command_in(const uint8_t cdb[12], uint8_t *data_in, uint32_t len, uint32_t timeout_ms);

        // Reads cached USB iSerialNumber string descriptor (ASCII) if present
        std::string usb_serial_string() const;

        const char *status() const { return this->status_; }

    private:
        bool alloc_transfers();

        void free_transfers();

        bool sync_transfer(usb_transfer_t *xfer, uint8_t ep, uint8_t *buf, size_t len,
                           uint32_t timeout_ms);

        void recover_endpoint(uint8_t ep) const;

        const std::atomic<bool> &shutting_down_;
        usb_host_client_handle_t client_{nullptr};
        usb_device_handle_t dev_{nullptr};
        uint8_t iface_num_{0};
        uint8_t ep_in_{0};
        uint8_t ep_out_{0};
        uint32_t tag_{1};

        usb_transfer_t *out_xfer_{nullptr};
        usb_transfer_t *in_xfer_{nullptr};
        size_t in_capacity_{0};

        char status_[64]{"waiting_for_usb"};
    };
} // namespace esphome::cd_audio
