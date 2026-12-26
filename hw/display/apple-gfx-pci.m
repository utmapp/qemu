/*
 * QEMU Apple ParavirtualizedGraphics.framework device, PCI variant
 *
 * Copyright © 2023-2024 Phil Dennis-Jordan
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * ParavirtualizedGraphics.framework is a set of libraries that macOS provides
 * which implements 3d graphics passthrough to the host as well as a
 * proprietary guest communication channel to drive it. This device model
 * implements support to drive that library from within QEMU as a PCI device
 * aimed primarily at x86-64 macOS VMs.
 */

#include "qemu/osdep.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "migration/vmstate.h"
#include "apple-gfx.h"
#include "trace.h"

#import <ParavirtualizedGraphics/ParavirtualizedGraphics.h>
#include <dlfcn.h>
#include <Block.h>

OBJECT_DECLARE_SIMPLE_TYPE(AppleGFXPCIState, APPLE_GFX_PCI)

struct AppleGFXPCIState {
    PCIDevice parent_obj;

    AppleGFXState common;
};

static const char *apple_gfx_pci_option_rom_path = NULL;

static void apple_gfx_init_option_rom_path(void)
{
    const char *donor = getenv("PVG_OOP_DONOR");
    if (donor && *donor) {
        g_autofree char *directory = g_path_get_dirname(donor);
        apple_gfx_pci_option_rom_path = g_build_filename(directory, "Resources",
                                                       "AppleParavirtEFI.rom", NULL);
        return;
    }
    NSURL *(*copy_rom)(void) = dlsym(RTLD_DEFAULT, "PGCopyOptionROMURL");
    if (!copy_rom) {
        void *handle = apple_gfx_donor_handle();
        if (handle) {
            copy_rom = dlsym(handle, "PGCopyOptionROMURL");
        }
    }
    if (!copy_rom) {
        return;
    }
    NSURL *option_rom_url = copy_rom();
    const char *option_rom_path = option_rom_url.fileSystemRepresentation;
    apple_gfx_pci_option_rom_path = g_strdup(option_rom_path);
    [option_rom_url release];
}

static void apple_gfx_pci_init(Object *obj)
{
    AppleGFXPCIState *s = APPLE_GFX_PCI(obj);

    if (!apple_gfx_pci_option_rom_path) {
        /*
         * The following is done on device not class init to avoid running
         * ObjC code before fork() in -daemonize mode.
         */
        PCIDeviceClass *pci = PCI_DEVICE_CLASS(object_get_class(obj));
        apple_gfx_init_option_rom_path();
        pci->romfile = apple_gfx_pci_option_rom_path;
    }

    apple_gfx_common_init(obj, &s->common, TYPE_APPLE_GFX_PCI);
}

typedef struct AppleGFXPCIInterruptJob {
    PCIDevice *device;
    uint32_t vector;
} AppleGFXPCIInterruptJob;

static void apple_gfx_pci_raise_interrupt(void *opaque)
{
    AppleGFXPCIInterruptJob *job = opaque;

    if (msi_enabled(job->device)) {
        msi_notify(job->device, job->vector);
    }
    g_free(job);
}

static void apple_gfx_pci_interrupt(PCIDevice *dev, uint32_t vector)
{
    AppleGFXPCIInterruptJob *job;

    trace_apple_gfx_raise_irq(vector);
    job = g_malloc0(sizeof(*job));
    job->device = dev;
    job->vector = vector;
    aio_bh_schedule_oneshot(qemu_get_aio_context(),
                            apple_gfx_pci_raise_interrupt, job);
}

static void apple_gfx_pci_realize(PCIDevice *dev, Error **errp)
{
    AppleGFXPCIState *s = APPLE_GFX_PCI(dev);
    int ret;

    pci_register_bar(dev, PG_PCI_BAR_MMIO,
                     PCI_BASE_ADDRESS_SPACE_MEMORY, &s->common.iomem_gfx);

    ret = msi_init(dev, 0x0 /* config offset; 0 = find space */,
                   PG_PCI_MAX_MSI_VECTORS, true /* msi64bit */,
                   false /* msi_per_vector_mask */, errp);
    if (ret != 0) {
        return;
    }

    @autoreleasepool {
        void (^irq_block)(uint32_t) = ^(uint32_t vector) {
            apple_gfx_pci_interrupt(dev, vector);
        };
        s->common.raise_interrupt = Block_copy(irq_block);
        if (!getenv("PVG_OOP_HELPER")) {
            apple_gfx_donor_handle();
        }
        Class desc_cls = NSClassFromString(@"PGDeviceDescriptor");
        PGDeviceDescriptor *desc = desc_cls ? [desc_cls new] : nil;
        if (desc) {
            desc.raiseInterrupt = irq_block;
        }

        apple_gfx_common_realize(&s->common, DEVICE(dev), desc, errp);
        [desc release];
        desc = nil;
    }
}

static void apple_gfx_pci_reset(Object *obj, ResetType type)
{
    AppleGFXPCIState *s = APPLE_GFX_PCI(obj);
    apple_gfx_reset(&s->common);
}

static const Property apple_gfx_pci_properties[] = {
    DEFINE_PROP_ARRAY("display-modes", AppleGFXPCIState,
                      common.num_display_modes, common.display_modes,
                      qdev_prop_apple_gfx_display_mode, AppleGFXDisplayMode),
};

static int apple_gfx_pci_pre_save(void *opaque)
{
    AppleGFXPCIState *s = opaque;
    return apple_gfx_pre_save(&s->common);
}

static int apple_gfx_pci_post_load(void *opaque, int version_id)
{
    AppleGFXPCIState *s = opaque;
    return apple_gfx_post_load(&s->common);
}

static const VMStateDescription vmstate_apple_gfx_pci = {
    .name = "apple-gfx-pci",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = apple_gfx_pci_pre_save,
    .post_load = apple_gfx_pci_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, AppleGFXPCIState),
        VMSTATE_UINT32(common.saved_frame_width, AppleGFXPCIState),
        VMSTATE_UINT32(common.saved_frame_height, AppleGFXPCIState),
        VMSTATE_UINT32(common.saved_state_len, AppleGFXPCIState),
        VMSTATE_VBUFFER_ALLOC_UINT32(common.saved_state, AppleGFXPCIState,
                                     0, NULL, common.saved_state_len),
        VMSTATE_END_OF_LIST()
    }
};

static void apple_gfx_pci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *pci = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = apple_gfx_pci_reset;
    dc->vmsd = &vmstate_apple_gfx_pci;
    dc->desc = "macOS Paravirtualized Graphics PCI Display Controller";
    dc->hotpluggable = false;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);

    pci->vendor_id = PG_PCI_VENDOR_ID;
    pci->device_id = PG_PCI_DEVICE_ID;
    /* Advertise PCI_CLASS_DISPLAY_VGA (0x0300 -> class-code 0x00030000) so
     * Safari 14's ANGLE GetSystemInfo_mac() discovers the GPU and enables WebGL
     * on macOS Mojave (and matches physical Mac display controllers). */
    pci->class_id = PCI_CLASS_DISPLAY_VGA;
    pci->realize = apple_gfx_pci_realize;

    device_class_set_props(dc, apple_gfx_pci_properties);
}

static const TypeInfo apple_gfx_pci_types[] = {
    {
        .name          = TYPE_APPLE_GFX_PCI,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(AppleGFXPCIState),
        .class_init    = apple_gfx_pci_class_init,
        .instance_init = apple_gfx_pci_init,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { },
        },
    }
};
DEFINE_TYPES(apple_gfx_pci_types)

