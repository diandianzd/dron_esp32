#pragma once

#include <Arduino.h>

namespace app {
static constexpr uint8_t kBroadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static constexpr uint8_t kEspNowChannel = 1;
static constexpr unsigned long kReceiverHelloIntervalMs = 200;
static constexpr unsigned long kReceiverHelloTimeoutMs = 1500;

enum class LinkPeerPacketType : uint8_t {
	ReceiverHello = 0xA1,
};

struct ReceiverHelloPacket {
	uint8_t type;
	uint8_t receiverMac[6];
	uint32_t uptimeMs;
} __attribute__((packed));
}