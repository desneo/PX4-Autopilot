############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
############################################################################

px4_add_module(
	MODULE modules__simulation__hf2603_udp_bridge
	MAIN hf2603_udp_bridge
	SRCS
		Hf2603UdpBridge.cpp
)
