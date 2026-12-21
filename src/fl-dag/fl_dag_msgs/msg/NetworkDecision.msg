uint8 FORWARD=0
uint8 DROP=1
uint8 DELAY=2
uint8 BLACKOUT=3

string run_id
builtin_interfaces/Time timestamp
string sender
string receiver
string channel
string message_id
uint32 payload_bytes
uint8 decision
float32 configured_delay_ms
float32 actual_delay_ms
uint64 seed
