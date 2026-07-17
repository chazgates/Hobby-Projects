#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <optional>

namespace board {

// Simple container for raw LoRa status bytes
struct LoraStatus {
    std::vector<uint8_t> raw;
};

// ---------------------------------------------------------------------------
// LoraRadio
// ---------------------------------------------------------------------------
//
// High-level hardware abstraction for the LLCC68-based LoRa module.
// This class hides all SPI, GPIO, BUSY/RESET, and RF switch details.
//
// Usage example:
//   board::LoraRadio radio;
//   if (!radio.init()) { /* handle error */ }
//   if (auto st = radio.getStatus()) { /* inspect st->raw */ }
//   radio.setRxPath();   // select RX RF path
//   radio.setTxPath();   // select TX RF path
//
class LoraRadio {
public:
    // spiDev: usually "/dev/spidev0.0"
    explicit LoraRadio(const std::string& spiDev = "/dev/spidev0.0");
    ~LoraRadio();

    // Initialize GPIO + SPI, reset the radio, default RF path to RX.
    // Returns true on success, false if something failed.
    bool init();

    // Simple status probe. Sends a test opcode over SPI and returns
    // the raw bytes from the radio, or std::nullopt on error.
    std::optional<LoraStatus> getStatus();

    // RF switch helpers (V1/V2 lines).
    void setRxPath();     // RX: V1=1, V2=0
    void setTxPath();     // TX: V1=0, V2=1
    void setSleepPath();  // Sleep: V1=0, V2=0

    // Escape hatch for advanced users: perform a raw SPI transaction.
    // Automatically respects BUSY timing before and after the transfer.
    std::vector<uint8_t> transfer(const std::vector<uint8_t>& tx);

private:
    struct Impl;
    Impl* impl;  // PIMPL to hide implementation details
};

// ---------------------------------------------------------------------------
// GpsReceiver
// ---------------------------------------------------------------------------
//
// Minimal NMEA line reader for the GT-U7 GPS module.
// This class hides the UART open/configure details.
//
// Usage example:
//   board::GpsReceiver gps("/dev/ttyAMA2", 9600);
//   if (!gps.open()) { /* handle error */ }
//   if (auto line = gps.readLine()) { /* process NMEA sentence */ }
//
class GpsReceiver {
public:
    // devPath: e.g. "/dev/ttyAMA2" (UART5) after dtoverlay=uart5
    // baud   : typically 9600 for GT-U7
    GpsReceiver(const std::string& devPath = "/dev/ttyAMA2", int baud = 9600);
    ~GpsReceiver();

    // Open the serial port. Returns true on success.
    bool open();

    // Non-blocking read: returns a full NMEA line (including '\n') when
    // one is available, or std::nullopt if nothing ready yet.
    std::optional<std::string> readLine();

private:
    struct Impl;
    Impl* impl;  // PIMPL to hide implementation details
};

} // namespace board
