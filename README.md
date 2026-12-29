# ESPHOME CD-AUDIO

An ESPHome external component (cd_audio) that turns a plain, data-only USB CD/DVD writer into a Red Book (44.1 kHz,
16-bit signed little-endian stereo PCM) microphone source for Sendspin and Music Assistant on an ESP32-S3 with octal
PSRAM.
Instead of relying on USB Audio Class, cd_audio communicates over USB Mass Storage Bulk-Only Transport (BOT) using
MMC/ATAPI commands (READ TOC 0x43, READ CD 0xBE, TEST UNIT READY 0x00, and START STOP UNIT 0x1B), buffers sectors in
PSRAM, paces playback at exact 1x (75 sectors/s), and parses single-byte ISO-8859-1 CD-TEXT (Title, Performer, and
Album) into valid UTF-8.

## Features

• Direct 44100 Hz, 16-bit, 2-channel PCM output (2,352 bytes/sector) into ESPHome sendspin (source role).

• Split producer/consumer FreeRTOS pipeline with a 120-sector (~1.6 s) PSRAM ring buffer so USB seeks do not stall audio
packets.

• Exact 1x monotonic pacing (esp_timer_get_time()), disc-generation tagging, and 200 ms TEST UNIT READY polling so
pressing the drive's physical eject button stops disc audio right away.

• Consumer-owned ring-buffer flushing with a 10 ms linear fade-in on track changes to avoid clicks.

• Manual pause state (pause_playback() / resume_playback()) that blocks Sendspin auto-restart while paused and preserves
elapsed track time.

• CD-TEXT parsing (MMC READ TOC format 0x05) with ISO-8859-1 to UTF-8 conversion for ESPHome's protobuf API and LVGL
labels.

• Tested with an ASUS portable USB optical writer and a Waveshare ESP32-S3-Touch-LCD-3.49 V1 (ESP32-S3R8, 16 MB flash, 8
MB octal PSRAM, 172 x 640 AXS15231 QSPI touch display rotated to 640 x 172).

## Hardware & Power Wiring

Portable optical writers draw roughly 1.0–1.5 A during spin-up and laser seek, which can sag an ESP32-S3 board if
powered solely from the microcontroller's USB port:

1. Use a dual-USB-A Y-splitter cable on the optical drive.
2. Connect the secondary power-only USB-A plug to a dedicated 5 V / 2 A power supply.
3. Connect the data USB-A plug through a USB-C OTG adapter to the ESP32-S3 native USB pins (GPIO19 D− / GPIO20 D+),
   sharing GND.
4. Keep `CONFIG_USB_HOST_CONTROL_TRANSFER_MAX_SIZE: "2048"` and `CONFIG_USB_HOST_HW_BUFFER_BIAS_IN: y` enabled under
   `esp32.framework.sdkconfig_options` (ESP-IDF framework with octal PSRAM enabled).

## Installation

Reference the component directly from GitHub in your ESPHome YAML (works from both local CLI builds and Home Assistant's
ESPHome Device Builder):

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/mapuo/esphome-cd-audio
      ref: main
    components: [ cd_audio ]
    refresh: 1d
```

See `cd-sendspin.example.yaml` for typical configuration including Sendspin and Home Assistant entities.

## Minimal Configuration

```yaml
usb_host:

microphone:
  - platform: cd_audio
    id: cd_deck

sendspin:
  source:
    microphone:
      microphone: cd_deck
      channels: [ 0, 1 ]
      bits_per_sample: 16
      gain_factor: 1

binary_sensor:
  - platform: template
    name: "CD Disc Loaded"
    lambda: "return id(cd_deck).signal_active();"
    filters:
      - delayed_on: 300ms
    on_press:
      - sendspin.source.set_signal:
          present: true
    on_release:
      - sendspin.source.set_signal:
          present: false

```

## C++ Methods on cd_deck

| Method                           | Return Type  | Description                                                                            |
|----------------------------------|--------------|----------------------------------------------------------------------------------------|
| pause_playback()                 | void         | Pauses streaming, holds elapsed_sec(), and ignores Sendspin auto-start() until resumed |
| resume_playback()                | void         | Clears manual pause and resumes streaming                                              |
| next_track() / prev_track()      | void         | Skips forward or backward by one track and unpauses                                    |
| eject()                          | void         | Sends SCSI START STOP UNIT (0x1B) eject and clears disc state                          |
| signal_active()                  | bool         | true when a disc is loaded and not manually paused                                     |
| disc_loaded()                    | bool         | true once a valid audio TOC has loaded                                                 |
| dev_connected()                  | bool         | true when a Mass Storage Bulk-Only optical interface is claimed                        |
| is_playing() / is_paused()       | bool         | Current transport playback and manual pause states                                     |
| current_track() / total_tracks() | uint8_t      | Active track number and total audio track count                                        |
| elapsed_sec()                    | uint32_t     | Elapsed playback time in whole seconds (75 sectors/s)                                  |
| current_title()                  | std::string  | UTF-8 track title from CD-TEXT (falls back to album title)                             |
| current_artist()                 | std::string  | UTF-8 track performer from CD-TEXT (falls back to album artist)                        |
| current_album()                  | std::string  | UTF-8 album title from CD-TEXT (pack track 0)                                          |
| usb_status()                     | const char * | Diagnostic USB attachment string (for example attached in=0x81 out=0x02)               |
| select_track(uint8_t)                     | void | jumps directly to a 1-based audio track number and clears manual pause |
| set_repeat_mode(RepeatMode)                     | void | selects OFF, ONE, or ALL looping behavior |
| cycle_repeat_mode()                     | void | steps to the next repeat setting (Off -> One -> All) |
| repeat_mode()                     | RepeatMode| returns the active repeat enum value|
| repeat_mode_str()                     | const char * | returns "Off", "One", or "All" for template selects and labels |
| track_picker_options()             | std::string           | builds newline-separated track labels for an LVGL roller widget |
| audio_track_at_index(size_t)       | uint8_t                | maps a 0-based roller selection back to its audio track number |
| drive_vendor()                     | std::string   | reads the optical drive vendor string from SCSI inquiry data |
| drive_model()                      | std::string  | reads the optical drive model name from SCSI inquiry data |
| drive_serial()                     | std::string   | reads unit serial via VPD 0x80 or the USB bridge descriptor fallback |

## Limitations

• Designed for pressed Red Book CD-DA audio discs (data tracks in mixed-mode discs are skipped; MP3/ISO9660 data discs
are not mounted).

• Single-byte ISO-8859-1 CD-TEXT is converted to UTF-8; double-byte character sets (DBCS) are skipped.