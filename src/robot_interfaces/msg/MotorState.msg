# Single motor state (reported by robot_can_node / dummy_motor_node)
std_msgs/Header header
string name
uint32 can_id
float64 position
float64 velocity
float64 effort
float64 temperature
uint8 error_code
bool online
