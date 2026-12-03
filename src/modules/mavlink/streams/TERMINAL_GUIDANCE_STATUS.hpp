/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#ifndef TERMINAL_GUIDANCE_STATUS_HPP
#define TERMINAL_GUIDANCE_STATUS_HPP

#include <uORB/Subscription.hpp>
#include <uORB/topics/terminal_guidance_status.h>

class MavlinkStreamTerminalGuidanceStatus : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink)
	{
		return new MavlinkStreamTerminalGuidanceStatus(mavlink);
	}

	static constexpr const char *get_name_static()
	{
		return "TERMINAL_GUIDANCE_STATUS";
	}

	static constexpr uint16_t get_id_static()
	{
		return MAVLINK_MSG_ID_TUNNEL;
	}

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _terminal_guidance_status_sub.advertised()
		       ? MAVLINK_MSG_ID_TUNNEL_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES
		       : 0;
	}

private:
	static constexpr uint16_t kStatusPayloadType{32768};

	explicit MavlinkStreamTerminalGuidanceStatus(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	bool send() override
	{
		if (_mavlink->get_free_tx_buf() < get_size()) {
			return false;
		}

		terminal_guidance_status_s status{};

		// 只发送新发布的 uORB 样本；重复缓存状态会掩盖末制导算法停发，
		// 导致机载无法按最后接收时间判断状态更新超时。
		if (!_terminal_guidance_status_sub.update(&status)) {
			return false;
		}

		mavlink_tunnel_t tunnel{};
		tunnel.target_system = 0;
		tunnel.target_component = 0;
		tunnel.payload_type = kStatusPayloadType;
		tunnel.payload_length = 3;
		tunnel.payload[0] = status.ready ? 1 : 0;
		tunnel.payload[1] = status.ready_msg;
		tunnel.payload[2] = status.state;
		mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &tunnel);
		return true;
	}

	uORB::Subscription _terminal_guidance_status_sub{ORB_ID(terminal_guidance_status)};
};

#endif // TERMINAL_GUIDANCE_STATUS_HPP
