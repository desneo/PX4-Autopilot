#pragma once

#include <uORB/topics/dyt_aisheng_telemetry.h>

#include <cstddef>
#include <cstdint>

namespace aisheng_udp
{

constexpr size_t kFrameSize = 104;

inline uint16_t read_u16(const uint8_t *data)
{
	return static_cast<uint16_t>(data[0])
	       | static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8);
}

inline int16_t read_s16(const uint8_t *data)
{
	return static_cast<int16_t>(read_u16(data));
}

inline uint32_t read_u32(const uint8_t *data)
{
	return static_cast<uint32_t>(data[0])
	       | (static_cast<uint32_t>(data[1]) << 8)
	       | (static_cast<uint32_t>(data[2]) << 16)
	       | (static_cast<uint32_t>(data[3]) << 24);
}

inline int32_t read_s32(const uint8_t *data)
{
	return static_cast<int32_t>(read_u32(data));
}

inline bool parse_frame(const uint8_t *frame, size_t size, dyt_aisheng_telemetry_s &message)
{
	if (frame == nullptr || size != kFrameSize
	    || frame[0] != 0x55 || frame[1] != 0xAA || frame[2] != 0x68) {
		return false;
	}

	uint32_t checksum = 0;

	for (size_t index = 3; index < kFrameSize - 1; ++index) {
		checksum += frame[index];
	}

	if ((checksum & 0xFFu) != frame[kFrameSize - 1]) {
		return false;
	}

	message.self_check = frame[3];
	message.work_status = frame[4];
	message.track_status = message.work_status & 0x01;
	message.pitch_angle = read_s16(&frame[5]) * 0.01f;
	message.yaw_angle = read_s16(&frame[7]) * 0.01f;
	message.gate_x = read_s16(&frame[9]);
	message.gate_y = read_s16(&frame[11]);
	message.gyro_pitch_rate = read_s16(&frame[13]) * 0.01f;
	message.gyro_yaw_rate = read_s16(&frame[15]) * 0.01f;
	message.pitch_misalignment = read_s16(&frame[17]) * 0.01f;
	message.yaw_misalignment = read_s16(&frame[19]) * 0.01f;
	message.tracking_confidence = frame[21] * 0.1f;
	message.pitch_los_rate = read_s16(&frame[22]) * 0.01f;
	message.yaw_los_rate = read_s16(&frame[24]) * 0.01f;
	message.status = frame[26];
	message.autonomous = frame[27];

	for (size_t index = 0; index < 4; ++index) {
		const uint8_t *target = &frame[28 + index * 12];
		message.target_type[index] = target[0];
		message.target_confidence[index] = target[1] * 0.01f;
		message.target_lon[index] = read_s32(&target[2]);
		message.target_lat[index] = read_s32(&target[6]);
		message.target_alt[index] = read_u16(&target[10]) * 0.1f;
	}

	message.status2 = frame[76];
	message.tracking_gate_w = read_u16(&frame[77]);
	message.tracking_gate_h = read_u16(&frame[79]);
	message.pitch_attitude = read_s16(&frame[81]) * 0.01f;
	message.yaw_attitude = read_s16(&frame[83]) * 0.01f;
	message.roll_attitude = read_s16(&frame[85]) * 0.01f;
	message.tracking_target_type = frame[87];
	message.laser_range = read_u16(&frame[88]) * 0.1f;
	message.laser_update = frame[90];
	message.aircraft_pitch = read_s16(&frame[91]) * 0.01f;
	message.aircraft_roll = read_s16(&frame[93]) * 0.01f;
	message.aircraft_yaw = read_u16(&frame[95]) * 0.01f;
	message.ip_segment = frame[97];
	message.ip_node = frame[98];
	message.device_timestamp = read_u32(&frame[99]);
	return true;
}

} // namespace aisheng_udp
