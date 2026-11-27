/** @file home_store.c
 *  @brief Store Home in alternating Flash pages with a commit marker.
 */

#include "home_store.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

#define HOME_STORE_MAGIC    0x484F4D45UL
#define HOME_STORE_VERSION  1UL
#define HOME_STORE_COMMIT   0x0000U
#define HOME_STORE_ERASED   0xFFFFU
#define HOME_STORE_CRC_POLY 0xEDB88320UL

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t generation;
    uint32_t calibration_id;
    HomeStore_Pose_t pose;
    uint32_t crc;
    uint16_t commit;
    uint16_t reserved;
} home_store_record_t;

extern uint8_t __home_flash_a__[];
extern uint8_t __home_flash_b__[];

_Static_assert(sizeof(home_store_record_t) <= FLASH_PAGE_SIZE,
               "Home record must fit in one Flash page");

static uint32_t prv_Crc(const home_store_record_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    uint32_t crc = UINT32_MAX;

    for (size_t i = 0U; i < offsetof(home_store_record_t, crc); i++)
    {
        crc ^= bytes[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? HOME_STORE_CRC_POLY : 0U);
        }
    }
    return ~crc;
}

static bool prv_Valid(const home_store_record_t *record)
{
    if ((record->commit != HOME_STORE_COMMIT) ||
        (record->magic != HOME_STORE_MAGIC) ||
        (record->version != HOME_STORE_VERSION) ||
        (record->crc != prv_Crc(record)))
    {
        return false;
    }
    for (uint8_t i = 0U; i < HOME_STORE_JOINT_COUNT; i++)
    {
        if ((record->pose.angle_cdeg[i] < -HOME_STORE_ANGLE_LIMIT_CDEG) ||
            (record->pose.angle_cdeg[i] > HOME_STORE_ANGLE_LIMIT_CDEG))
        {
            return false;
        }
    }
    return true;
}

static const uint8_t *prv_LoadNewest(home_store_record_t *newest)
{
    home_store_record_t a;
    home_store_record_t b;
    memcpy(&a, __home_flash_a__, sizeof(a));
    memcpy(&b, __home_flash_b__, sizeof(b));
    bool a_valid = prv_Valid(&a);
    bool b_valid = prv_Valid(&b);

    if (a_valid && (!b_valid || ((a.generation - b.generation) < 0x80000000UL)))
    {
        *newest = a;
        return __home_flash_a__;
    }
    if (b_valid)
    {
        *newest = b;
        return __home_flash_b__;
    }
    return NULL;
}

static bool prv_WriteRecord(uintptr_t address, const home_store_record_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    size_t commit = offsetof(home_store_record_t, commit);
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = address;
    erase.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
    {
        return false;
    }

    for (size_t i = 0U; i < commit; i += sizeof(uint16_t))
    {
        uint16_t word;
        memcpy(&word, &bytes[i], sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address + i, word)
            != HAL_OK)
        {
            return false;
        }
    }
    if (memcmp((const void *)address, record, commit) != 0)
    {
        return false;
    }
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, address + commit,
                             HOME_STORE_COMMIT) == HAL_OK;
}

bool HomeStore_Load(uint32_t calibration_id, HomeStore_Pose_t *pose)
{
    home_store_record_t newest;
    if ((pose == NULL) || (prv_LoadNewest(&newest) == NULL) ||
        (newest.calibration_id != calibration_id))
    {
        return false;
    }
    *pose = newest.pose;
    return true;
}

bool HomeStore_Save(uint32_t calibration_id, const HomeStore_Pose_t *pose)
{
    home_store_record_t newest;
    home_store_record_t record = {0};
    if (pose == NULL)
    {
        return false;
    }

    const uint8_t *active = prv_LoadNewest(&newest);
    if ((active != NULL) && (newest.calibration_id == calibration_id) &&
        (memcmp(&newest.pose, pose, sizeof(*pose)) == 0))
    {
        return true;
    }

    record.magic = HOME_STORE_MAGIC;
    record.version = HOME_STORE_VERSION;
    record.generation = (active != NULL) ? newest.generation + 1U : 1U;
    record.calibration_id = calibration_id;
    record.pose = *pose;
    record.crc = prv_Crc(&record);
    record.commit = HOME_STORE_COMMIT;
    record.reserved = HOME_STORE_ERASED;
    if (!prv_Valid(&record) || (HAL_FLASH_Unlock() != HAL_OK))
    {
        return false;
    }

    const uint8_t *next = (active == __home_flash_a__) ? __home_flash_b__ :
                          __home_flash_a__;
    bool written = prv_WriteRecord((uintptr_t)next, &record);
    HAL_StatusTypeDef locked = HAL_FLASH_Lock();
    return written && (locked == HAL_OK) &&
           (memcmp(next, &record, sizeof(record)) == 0);
}
