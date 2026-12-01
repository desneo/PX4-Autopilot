uint64 timestamp # time since system start (microseconds)

uint8 STATE_NOT_STARTED = 0
uint8 STATE_STRIKING = 1
uint8 STATE_SUCCEEDED = 2
uint8 STATE_FAILED = 3

bool ready
uint8 state
