/** @file home_reference.h
 *  @brief Track three single-turn sensors in fixed command coordinates.
 */

#ifndef MYLIB_INC_HOME_REFERENCE_H_
#define MYLIB_INC_HOME_REFERENCE_H_

#include "home_store.h"

typedef enum
{
    HOME_REFERENCE_OK = 0,
    HOME_REFERENCE_SENSOR,
    HOME_REFERENCE_LOST,
    HOME_REFERENCE_MOVING
} HomeReference_Status_t;

/** @brief Start tracking at the physical startup zero in motion mode. */
void HomeReference_Init(void);

/** @brief Sample sensors when the update interval has elapsed. */
void HomeReference_Poll(void);

/** @brief Return a fresh stationary measurement in command centi-degrees. */
HomeReference_Status_t HomeReference_GetPose(HomeStore_Pose_t *pose);

/** @brief Bind persisted Home values to the configured sensor directions. */
uint32_t HomeReference_CalibrationId(void);

#endif
