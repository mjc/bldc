#ifndef TEST_STUB_COMM_CAN_H_
#define TEST_STUB_COMM_CAN_H_

#include <stdint.h>
#include "datatypes.h"

#define CAN_STATUS_MSGS_TO_STORE 10

can_status_msg *comm_can_get_status_msg_index(int index);
can_status_msg_2 *comm_can_get_status_msg_2_index(int index);
can_status_msg_3 *comm_can_get_status_msg_3_index(int index);
can_status_msg_4 *comm_can_get_status_msg_4_index(int index);
can_status_msg_5 *comm_can_get_status_msg_5_index(int index);

#endif
