/** @file home_store.h
 *  @brief Persistent storage for three joint angles in command coordinates.
 */

#ifndef MYLIB_INC_HOME_STORE_H_
#define MYLIB_INC_HOME_STORE_H_

#include <stdbool.h>
#include <stdint.h>

#define HOME_STORE_JOINT_COUNT 3U
#define HOME_STORE_ANGLE_LIMIT_CDEG 18000

typedef struct
{
    int32_t angle_cdeg[HOME_STORE_JOINT_COUNT]; /**< Saved command pose. */
} HomeStore_Pose_t;

/** @brief Read the newest committed Home for the given calibration ID. */
bool HomeStore_Load(uint32_t calibration_id, HomeStore_Pose_t *pose);

/** @brief Save and verify a pose while retaining the previous committed slot. */
bool HomeStore_Save(uint32_t calibration_id, const HomeStore_Pose_t *pose);

#endif
