/*
 * protocol.h
 *
 *  Created on: May 17, 2026
 *      Author: Lap4all
 */

#ifndef INC_PROTOCOL_H_
#define INC_PROTOCOL_H_

#include <stdint.h>

typedef struct
{
    uint8_t seq;
    int32_t angle1_x100;
    int32_t angle2_x100;
    int32_t angle3_x100;
} RobotCommand;

typedef enum
{
    PROTO_OK = 0,
    PROTO_ERR_FORMAT,
    PROTO_ERR_RANGE,
    PROTO_ERR_UNKNOWN_TYPE
} ProtocolStatus;

typedef struct
{
    uint8_t seq;     /**< Sequence echoed by the response. */
    uint8_t read;    /**< 1 for GET and 0 for SET. */
} Protocol_HomeRequest_t;

/**
 * Decode một dòng text thành RobotCommand.
 * Format: $M,<seq>,<angle1_x100>,<angle2_x100>,<angle3_x100>
 * Góc hợp lệ: -18000 <= angle_x100 <= 18000
 */
ProtocolStatus Protocol_DecodeMoveLine(const char *line, RobotCommand *cmd);

/** @brief Decode exactly $H,<seq> or $H,<seq>,GET. */
ProtocolStatus Protocol_DecodeHomeLine(const char *line,
                                       Protocol_HomeRequest_t *request);

#endif /* INC_PROTOCOL_H_ */
