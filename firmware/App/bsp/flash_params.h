// Parameter storage in the last flash sector of bank 2 (0x081E0000, 128 KB), kept out of the linker FLASH region
// (STM32H743VITX_FLASH.ld: FLASH length 1920K).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

const uint8_t *flash_params_image(size_t *len);  // memory-mapped read of the stored image
// Erases the sector and programs the image (32-byte flash words). Bank 2 is erased while the code runs from
// bank 1, so the CPU does not stall; still only called while disarmed. Returns false on any HAL error or
// read-back mismatch.
bool flash_params_write(const uint8_t *img, size_t len);
