# HF-2603 two-axis visible-light seeker periodic telemetry frame.
#
# Wire format (protocol frame A): 32-byte fixed frame, 50 Hz,
# header 0x55 0xAA 0x55, length 0x20, msg_id 0x90, little-endian,
# checksum byte31 = low 8 bits of sum(bytes 3..30).

uint64 timestamp		# publication time [us]

uint8 status			# bit0: tracking state, bit1: track valid, bit2: recognition on, bit3: fired
float32 pitch_angle		# pitch frame angle [deg], raw * 0.01 (-13..+13)
float32 yaw_angle		# yaw frame angle [deg], raw * 0.01 (-13..+13)
float32 pitch_los_rate		# pitch inertial LOS rate [deg/s], raw * 0.01 (-30..+30)
float32 yaw_los_rate		# yaw inertial LOS rate [deg/s], raw * 0.01 (-30..+30)
float32 pitch_misalignment	# pitch misalignment angle [deg], raw * 0.01 (-10..+10)
float32 yaw_misalignment	# yaw misalignment angle [deg], raw * 0.01 (-10..+10)
uint8 version_raw		# firmware version raw (0..255 -> 0.00..2.55)
uint8 product_id		# product ID (0..255)
uint8 fault_code		# bit0: cam, bit1: gyro, bit2: motor, bit3: encoder, bit4: tracker, bit5: servo
uint16 tracking_gate_w		# tracking gate width [px in 2448x2048]
uint16 tracking_gate_h		# tracking gate height [px in 2448x2048]
uint16 image_timestamp_ms	# image capture timestamp [ms mod 65536]
uint16 send_timestamp_ms	# frame send timestamp [ms mod 65536]
uint16 frame_count		# rolling frame sequence counter (0..65535)
