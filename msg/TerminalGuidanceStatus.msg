uint64 timestamp # time since system start (microseconds)

uint8 STATE_NOT_STARTED = 0
uint8 STATE_STRIKING = 1
uint8 STATE_FAILED = 2

uint8 READY_MSG_TARGET_RECOGNIZED = 1
uint8 READY_MSG_ARMED = 2
uint8 READY_MSG_HEIGHT_READY = 4
uint8 READY_MSG_RC_STRIKE_SWITCH_READY = 8

bool ready
uint8 ready_msg
uint8 state
