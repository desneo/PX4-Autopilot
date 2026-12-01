#pragma once

#include <uORB/topics/dyt_zhongke_telemetry.h>

#include <cstddef>
#include <cstdint>

namespace zhongke_udp
{

constexpr size_t kFrameSize = 32;

inline uint16_t read_u16(const uint8_t *data)
{
	return static_cast<uint16_t>(data[0])
	       | static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8);
}

inline int16_t read_s16(const uint8_t *data)
{
	return static_cast<int16_t>(read_u16(data));
}

inline bool parse_frame(const uint8_t *frame, size_t size, dyt_zhongke_telemetry_s &message)
{
	if (frame == nullptr || size != kFrameSize || frame[0] != 0xEE || frame[1] != 0x16) {
		return false;
	}

	uint32_t checksum = 0;

	for (size_t index = 0; index < kFrameSize - 1; ++index) {
		checksum += frame[index];
	}

	if ((checksum & 0xFFu) != frame[kFrameSize - 1]) {
		return false;
	}

	message.status1 = frame[2];
	message.status2 = frame[3];
	message.status3 = frame[5];
	const uint16_t zoom = static_cast<uint16_t>(frame[4])
			      | static_cast<uint16_t>(static_cast<uint16_t>(frame[5] & 0x0F) << 8);
	message.zoom = zoom * 0.1f;
	message.offset_x = read_s16(&frame[6]) * 0.05f;
	message.offset_y = read_s16(&frame[8]) * 0.05f;
	message.frame_roll = read_s16(&frame[10]) * 0.01f;
	message.frame_pitch = read_s16(&frame[12]) * 0.01f;
	message.frame_yaw = read_s16(&frame[14]) * 0.01f;
	message.roll_rate = read_s16(&frame[20]) * 0.01f;
	message.pitch_rate = read_s16(&frame[22]) * 0.01f;
	message.yaw_rate = read_s16(&frame[24]) * 0.01f;
	message.laser_range = read_u16(&frame[26]) * 0.1f;
	message.self_check = frame[28];
	return true;
}

} // namespace zhongke_udp
