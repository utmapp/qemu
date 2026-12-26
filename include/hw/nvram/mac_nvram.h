/*
 * PowerMac NVRAM emulation
 *
 * Copyright (c) 2004-2007 Fabrice Bellard
 * Copyright (c) 2007 Jocelyn Mayer
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#ifndef MAC_NVRAM_H
#define MAC_NVRAM_H

#include "system/memory.h"
#include "hw/core/sysbus.h"

#define MACIO_NVRAM_SIZE 0x2000
/* Two 8 KB flash banks, byte-addressed, as on a G5 */
#define MACIO_NVRAM_FLASH_SIZE 0x4000

#define TYPE_MACIO_NVRAM "macio-nvram"
OBJECT_DECLARE_SIMPLE_TYPE(MacIONVRAMState, MACIO_NVRAM)

struct MacIONVRAMState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    uint32_t size;
    uint32_t it_shift;
    bool flash;                 /* Intel-style flash command interface */
    uint8_t flash_cmd;
    uint8_t flash_status;

    MemoryRegion mem;
    uint8_t *data;
    BlockBackend *blk;
};

void pmac_format_nvram_partition(MacIONVRAMState *nvr, int len);
void pmac_format_nvram_core99(MacIONVRAMState *nvr);
bool pmac_nvram_core99_valid(MacIONVRAMState *nvr);
void pmac_nvram_core99_set_prom_env(MacIONVRAMState *nvr);
BlockBackend *macio_nvram_default_blk(const char *filename, uint32_t size,
                                      uint8_t fill);

/*
 * A NewWorld Mac's NVRAM: two banks of `bank` bytes, byte-addressed, the
 * first for Open Firmware and the second for Mac OS X.  The device is
 * twice `bank` bytes long.  See the comment on the definition.
 */
void pmac_format_nvram_banks(MacIONVRAMState *nvr, int bank);

#endif /* MAC_NVRAM_H */
