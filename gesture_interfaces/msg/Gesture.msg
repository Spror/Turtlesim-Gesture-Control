# Hand gesture recognised in one camera frame.

uint8 MAX_FINGERS=5

std_msgs/Header header  # stamp: when the frame was processed
bool hand_detected      # false: no hand in view (fingers is then 0)
uint8 fingers           # raised fingers, 0..MAX_FINGERS; 0 with a hand in view is a fist
