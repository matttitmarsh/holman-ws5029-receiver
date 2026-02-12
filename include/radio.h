#pragma once
#include <cstdint>
#include <cstddef>

// Initialize the SX1262 radio for FSK reception at 917MHz.
// Returns true on success.
bool radio_init();

// Check if a packet has been received. Non-blocking.
// If a packet is available, copies it to buf (up to max_len) and
// sets len to actual bytes received. Returns true if packet available.
bool radio_receive(uint8_t *buf, size_t max_len, size_t &len);

// Re-arm the receiver after processing a packet.
void radio_start_receive();

// Get instantaneous RSSI (signal strength) at current frequency.
// Radio must be in RX mode. Returns dBm (typically -130 to -30).
float radio_get_rssi();

// Switch to raw capture mode: disable sync word, set packet length.
// Used for diagnostics to see what the demodulator outputs.
void radio_configure_raw(size_t packet_len);

// Restore normal decode mode with sync word and 18-byte packets.
void radio_configure_decode();

// Get RSSI from last received packet (not instantaneous).
float radio_get_packet_rssi();

// Change FSK frequency deviation on the fly (kHz). Returns true on success.
bool radio_set_deviation(float dev_khz);

// Full re-init with new FSK parameters. Returns true on success.
// preambleLen is in bits (0 = disable preamble detection).
bool radio_reinit(float bitrate, float deviation, float rxBandwidth,
                  const uint8_t *syncWord, size_t syncLen, size_t packetLen,
                  uint16_t preambleLen = 16);

// Start receive with ALL IRQ events enabled (for diagnostics).
void radio_start_receive_all_irq();

// Get raw IRQ flags from the SX1262 (bit positions per RadioLib enum).
uint32_t radio_get_irq_flags();

// Clear all IRQ flags.
void radio_clear_all_irq();

// Clear specific IRQ flags (bitmask).
void radio_clear_irq(uint32_t flags);

// Read packet data directly (bypasses ISR flag check). For IRQ polling mode.
bool radio_read_data(uint8_t *buf, size_t max_len, size_t &len);
