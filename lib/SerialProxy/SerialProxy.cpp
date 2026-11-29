#include "SerialProxy.h"

#include <string.h>

#ifdef ARDUINO
SerialProxy::SerialProxy(Stream& port) : serial_(&port) {}
#else
SerialProxy::SerialProxy() = default;
#endif

void SerialProxy::resetParserState() {
  state_ = WAIT_START;
  targetSize_ = 0;
  byteCount_ = 0;
  currentIndex_ = -1;
}

void SerialProxy::begin() {
  resetParserState();
  for (size_t i = 0; i < registryCount_; ++i) {
    registry_[i].isReady = false;
  }
}

#ifdef ARDUINO
void SerialProxy::begin(HardwareSerialIMXRT& port, uint32_t baud) {
  serial_ = &port;
  port.addMemoryForRead(rxStorage_, sizeof(rxStorage_));
  port.begin(baud);
  begin();
}
#endif

bool SerialProxy::attachPacket(char id, uint8_t* address, int size) {
  if (address == nullptr || size < 4 ||
      static_cast<size_t>(size) > MAX_PACKET_SIZE ||
      registryCount_ >= MAX_REGISTERED_PACKETS || findRecordIndex(id) >= 0) {
    return false;
  }

  PacketRecord& rec = registry_[registryCount_++];
  rec.id = id;
  rec.address = address;
  rec.size = static_cast<size_t>(size);
  rec.isReady = false;
  rec.hasReceived = false;
  rec.rxCount = 0;
  rec.lastRxMs = 0;
  return true;
}

int SerialProxy::findRecordIndex(char id) const {
  for (size_t i = 0; i < registryCount_; ++i) {
    if (registry_[i].id == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool SerialProxy::isPacketReady(char id) {
  const int idx = findRecordIndex(id);
  if (idx < 0 || !registry_[idx].isReady) {
    return false;
  }
  registry_[idx].isReady = false;
  return true;
}

bool SerialProxy::hasPacket(char id) const {
  const int idx = findRecordIndex(id);
  return (idx >= 0) && registry_[idx].hasReceived;
}

bool SerialProxy::isPacketAlive(char id, uint32_t nowMs,
                                uint32_t timeoutMs) const {
  const int idx = findRecordIndex(id);
  if (idx < 0 || !registry_[idx].hasReceived) {
    return false;
  }
  return (nowMs - registry_[idx].lastRxMs) <= timeoutMs;
}

uint32_t SerialProxy::packetCount(char id) const {
  const int idx = findRecordIndex(id);
  return (idx >= 0) ? registry_[idx].rxCount : 0;
}

uint32_t SerialProxy::lastRxMs(char id) const {
  const int idx = findRecordIndex(id);
  return (idx >= 0) ? registry_[idx].lastRxMs : 0;
}

uint8_t SerialProxy::calculateChecksum(const uint8_t* buffer, size_t length) {
  if (buffer == nullptr || length < 4) {
    return 0;
  }
  uint8_t sum = 0;
  for (size_t i = 1; i < length - 2; ++i) {
    sum = static_cast<uint8_t>(sum + buffer[i]);
  }
  return sum;
}

bool SerialProxy::recoverFromFailedFrame(uint32_t nowMs) {
  const size_t failedLen = targetSize_;
  uint8_t tempBuf[MAX_PACKET_SIZE];
  memcpy(tempBuf, rxBuf_, failedLen);
  resetParserState();

  // Rescan bytes after the false '#' so an embedded start byte is not lost.
  bool anyValid = false;
  for (size_t j = 1; j < failedLen; ++j) {
    if (processByte(tempBuf[j], nowMs)) {
      anyValid = true;
    }
  }
  return anyValid;
}

bool SerialProxy::processByte(uint8_t inByte, uint32_t nowMs) {
  switch (state_) {
    case WAIT_START:
      if (inByte == '#') {
        state_ = READ_ID;
      } else {
        droppedBytes_++;
      }
      return false;

    case READ_ID: {
      const int idx = findRecordIndex(static_cast<char>(inByte));
      if (idx >= 0) {
        currentIndex_ = idx;
        targetSize_ = registry_[idx].size;
        rxBuf_[0] = '#';
        rxBuf_[1] = inByte;
        byteCount_ = 2;
        state_ = READ_DATA;
      } else if (inByte == '#') {
        droppedBytes_++;
        state_ = READ_ID;
      } else {
        droppedBytes_ += 2;
        state_ = WAIT_START;
      }
      return false;
    }

    case READ_DATA:
      rxBuf_[byteCount_++] = inByte;
      if (byteCount_ < targetSize_) {
        return false;
      }

      if (rxBuf_[targetSize_ - 1] == '\n') {
        const uint8_t calcSum = calculateChecksum(rxBuf_, targetSize_);
        const uint8_t rxSum = rxBuf_[targetSize_ - 2];
        if (calcSum == rxSum) {
          PacketRecord& rec = registry_[currentIndex_];
          memcpy(rec.address, rxBuf_, targetSize_);
          rec.isReady = true;
          rec.hasReceived = true;
          rec.rxCount++;
          rec.lastRxMs = nowMs;
          resetParserState();
          return true;
        }
        checksumErrors_++;
      }

      droppedBytes_++;
      return recoverFromFailedFrame(nowMs);
  }
  return false;
}

bool SerialProxy::feedBytes(const uint8_t* data, size_t len, uint32_t nowMs) {
  if (data == nullptr || len == 0) {
    return false;
  }
  bool gotAny = false;
  for (size_t i = 0; i < len; ++i) {
    if (processByte(data[i], nowMs)) {
      gotAny = true;
    }
  }
  return gotAny;
}

#ifdef ARDUINO
bool SerialProxy::update() {
  if (serial_ == nullptr) {
    return false;
  }

  bool gotAny = false;
  uint8_t chunk[128];
  size_t totalRead = 0;
  const uint32_t nowMs = millis();

  while (serial_->available() > 0 && totalRead < MAX_BYTES_PER_UPDATE) {
    size_t count = 0;
    const size_t remaining = MAX_BYTES_PER_UPDATE - totalRead;
    const size_t maxChunk =
        (remaining < sizeof(chunk)) ? remaining : sizeof(chunk);
    while (serial_->available() > 0 && count < maxChunk) {
      const int c = serial_->read();
      if (c < 0) {
        break;
      }
      chunk[count++] = static_cast<uint8_t>(c);
    }
    totalRead += count;
    if (count > 0 && feedBytes(chunk, count, nowMs)) {
      gotAny = true;
    }
  }
  return gotAny;
}
#endif
