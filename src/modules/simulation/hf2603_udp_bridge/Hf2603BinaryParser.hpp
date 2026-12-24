#pragma once

#include <uORB/topics/dyt_hf2603_telemetry.h>

#include <cstddef>
#include <cstdint>

namespace hf2603_udp
{

constexpr size_t kFrameSize = 32;
constexpr uint8_t kHeader0 = 0x55;
constexpr uint8_t kHeader1 = 0xAA;
constexpr uint8_t kHeader2 = 0x55;
constexpr uint8_t kLengthField = 0x20;
constexpr uint8_t kMsgIdTelemetry = 0x90;

inline uint16_t read_u16(const uint8_t *data)
{
	return static_cast<uint16_t>(data[0])
	       | static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8);
}

inline int16_t read_s16(const uint8_t *data)
{
	return static_cast<int16_t>(read_u16(data));
}

inline bool parse_frame(const uint8_t *frame, size_t size, dyt_hf2603_telemetry_s &message)
{
	if (frame == nullptr || size != kFrameSize ||
	    frame[0] != kHeader0 || frame[1] != kHeader1 || frame[2] != kHeader2 ||
	    frame[3] != kLengthField || frame[4] != kMsgIdTelemetry) {
		return false;
	}

	uint32_t checksum = 0;

	// 除 3 字节帧头外（0-indexed 3..30，即文档字节 4..31）的累加和低 8 位
	for (size_t index = 3; index < kFrameSize - 1; ++index) {
		checksum += frame[index];
	}

	if ((checksum & 0xFFu) != frame[kFrameSize - 1]) {
		return false;
	}

	message.status = frame[5];
	message.pitch_angle = read_s16(&frame[6]) * 0.01f;
	message.yaw_angle = read_s16(&frame[8]) * 0.01f;
	message.pitch_los_rate = read_s16(&frame[10]) * 0.01f;
	message.yaw_los_rate = read_s16(&frame[12]) * 0.01f;
	message.pitch_misalignment = read_s16(&frame[14]) * 0.01f;
	message.yaw_misalignment = read_s16(&frame[16]) * 0.01f;
	message.version_raw = frame[18];
	message.product_id = frame[19];
	message.fault_code = frame[20];
	message.tracking_gate_w = read_u16(&frame[21]);
	message.tracking_gate_h = read_u16(&frame[23]);
	message.image_timestamp_ms = read_u16(&frame[25]);
	message.send_timestamp_ms = read_u16(&frame[27]);
	message.frame_count = read_u16(&frame[29]);
	return true;
}

} // namespace hf2603_udp
