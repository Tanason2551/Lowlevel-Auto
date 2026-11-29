#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef ARDUINO
#include <Arduino.h>
#include <Stream.h>
#endif

/**
 * @brief Length-fixed binary packet multiplexer ('#' + ID + payload + sum + '\n').
 *
 * Uses an internal staging buffer so caller structs are never partially overwritten
 * by incomplete or checksum-failed frames, with sliding-window '#' resynchronization.
 */
class SerialProxy {
 public:
  static constexpr size_t MAX_REGISTERED_PACKETS = 10;
  static constexpr size_t MAX_PACKET_SIZE = 64;
  static constexpr size_t EXTRA_RX_BUFFER_BYTES = 512;
  static constexpr size_t MAX_BYTES_PER_UPDATE = 256;

  enum DecodeState { WAIT_START, READ_ID, READ_DATA };

  struct PacketRecord {
    char id = '\0';
    uint8_t* address = nullptr;
    size_t size = 0;
    bool isReady = false;
    bool hasReceived = false;
    uint32_t rxCount = 0;
    uint32_t lastRxMs = 0;
  };

#ifdef ARDUINO
  explicit SerialProxy(Stream& port);
  void begin();
  void begin(HardwareSerialIMXRT& port, uint32_t baud);
  bool update();

  template <typename T>
  void sendFast(T& packet) {
    static_assert(sizeof(T) >= 4 && sizeof(T) <= MAX_PACKET_SIZE,
                  "Packet size out of range");
    const size_t n = buildPacket(packet);
    if (serial_ != nullptr) {
      serial_->write(reinterpret_cast<const uint8_t*>(&packet), n);
    }
  }
#else
  SerialProxy();
  void begin();
#endif

  /// Register a packet destination buffer for incoming frames with matching ID.
  bool attachPacket(char id, uint8_t* address, int size);

  /// Feed raw received bytes (called by update() on Teensy and directly in unit tests).
  bool feedBytes(const uint8_t* data, size_t len, uint32_t nowMs);

  /// Returns true once when a valid new frame for `id` has been copied into its buffer.
  bool isPacketReady(char id);

  bool hasPacket(char id) const;
  bool isPacketAlive(char id, uint32_t nowMs, uint32_t timeoutMs) const;
  uint32_t packetCount(char id) const;
  uint32_t lastRxMs(char id) const;
  uint32_t checksumErrors() const { return checksumErrors_; }
  uint32_t droppedBytes() const { return droppedBytes_; }

  /// Stamp header ('#'), footer ('\n'), and checksum byte; optionally copy into outBuf.
  template <typename T>
  static size_t buildPacket(T& packet, uint8_t* outBuf = nullptr) {
    static_assert(sizeof(T) >= 4 && sizeof(T) <= MAX_PACKET_SIZE,
                  "Packet size out of range");
    uint8_t* ptr = reinterpret_cast<uint8_t*>(&packet);
    ptr[0] = '#';
    ptr[sizeof(T) - 1] = '\n';
    ptr[sizeof(T) - 2] = calculateChecksum(ptr, sizeof(T));
    if (outBuf != nullptr) {
      for (size_t i = 0; i < sizeof(T); ++i) {
        outBuf[i] = ptr[i];
      }
    }
    return sizeof(T);
  }

  static uint8_t calculateChecksum(const uint8_t* buffer, size_t length);

 private:
  bool processByte(uint8_t inByte, uint32_t nowMs);
  bool recoverFromFailedFrame(uint32_t nowMs);
  int findRecordIndex(char id) const;
  void resetParserState();

#ifdef ARDUINO
  Stream* serial_ = nullptr;
  uint8_t rxStorage_[EXTRA_RX_BUFFER_BYTES]{};
#endif

  DecodeState state_ = WAIT_START;
  uint8_t rxBuf_[MAX_PACKET_SIZE]{};
  size_t targetSize_ = 0;
  size_t byteCount_ = 0;
  int currentIndex_ = -1;

  PacketRecord registry_[MAX_REGISTERED_PACKETS]{};
  size_t registryCount_ = 0;
  uint32_t checksumErrors_ = 0;
  uint32_t droppedBytes_ = 0;
};
