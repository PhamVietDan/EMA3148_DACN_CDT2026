// Parameter storage in bank 2, sector 7 (see flash_params.h).
#include "bsp/flash_params.h"

#include <string.h>

#include "app/params.h"
#include "main.h"

// VERIFY: RM0433 §4.3 (flash memory organisation, STM32H743xI 2 MB): two banks of 1 MB, 8 sectors of 128 KB
// each; bank 2 starts at 0x08100000, so bank 2 sector 7 = 0x081E0000..0x081FFFFF. Programming unit: one flash
// word of 256 bits (32 bytes, FLASH_NB_32BITWORD_IN_FLASHWORD = 8).
#define PARAMS_FLASH_ADDR 0x081E0000u
#define FLASH_WORD_BYTES  32u

_Static_assert(PARAMS_IMAGE_MAX % FLASH_WORD_BYTES == 0u, "image size must be whole flash words");

const uint8_t *flash_params_image(size_t *len)
{
    *len = PARAMS_IMAGE_MAX;
    return (const uint8_t *)PARAMS_FLASH_ADDR;
}

bool flash_params_write(const uint8_t *img, size_t len)
{
    if (len == 0u || len > PARAMS_IMAGE_MAX) {
        return false;
    }
    bool ok = HAL_FLASH_Unlock() == HAL_OK;
    if (ok) {
        __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
        FLASH_EraseInitTypeDef erase = {
            .TypeErase = FLASH_TYPEERASE_SECTORS,
            .Banks = FLASH_BANK_2,
            .Sector = FLASH_SECTOR_7,
            .NbSectors = 1,
            .VoltageRange = FLASH_VOLTAGE_RANGE_3,  // 2.7-3.6 V: x64 parallelism
        };
        uint32_t bad_sector = 0;
        ok = HAL_FLASHEx_Erase(&erase, &bad_sector) == HAL_OK;
        // HAL_FLASH_Program reads the source as 8 x uint32_t: copy each word into an aligned, 0xFF-padded buffer.
        uint32_t word[FLASH_WORD_BYTES / 4u];
        for (size_t off = 0; ok && off < len; off += FLASH_WORD_BYTES) {
            memset(word, 0xFF, sizeof word);
            memcpy(word, &img[off], (len - off < FLASH_WORD_BYTES) ? len - off : FLASH_WORD_BYTES);
            ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, PARAMS_FLASH_ADDR + off, (uint32_t)word) == HAL_OK;
        }
        HAL_FLASH_Lock();
    }
    return ok && memcmp((const void *)PARAMS_FLASH_ADDR, img, len) == 0;
}
