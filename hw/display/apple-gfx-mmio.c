/*
 * QEMU Apple paravirtualized graphics device, MMIO (arm64) variant
 *
 * Copyright © 2023 Amazon.com, Inc. or its affiliates. All Rights Reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * macOS guests drive a paravirtualized GPU, the device of Apple's
 * ParavirtualizedGraphics.framework, which implements 3d graphics passthrough
 * to the host as well as a proprietary guest communication channel. This
 * device model drives reims-vgpu, a library that implements the host side of
 * that device, from within QEMU as an MMIO-based system device for macOS on
 * arm64 VMs. Its second MMIO region is the IOSurface device, which maps the
 * guest's IOSurfaces.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "apple-gfx.h"
#include "trace.h"
#include "migration/misc.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "qemu/error-report.h"

OBJECT_DECLARE_SIMPLE_TYPE(AppleGFXMMIOState, APPLE_GFX_MMIO)

struct AppleGFXMMIOState {
    SysBusDevice parent_obj;

    AppleGFXState common;

    qemu_irq irq_gfx;
    qemu_irq irq_iosfc;
    MemoryRegion iomem_iosfc;
    RvgIOSurfaceDevice *pgiosfc;
    /* log2 of the guest's page size; arm64 guests use 16 KiB pages */
    uint32_t guest_page_shift;
    bool process_isolation;

    /* Snapshots; apple_gfx_mmio_suspend's comment */
    NotifierWithReturn migration;
    uint8_t *gfx_state, *iosfc_state;
    uint32_t gfx_state_len, iosfc_state_len;
    bool suspended;
    bool loaded;            /* the state came from another QEMU */
};

/*
 * The IOSurface device's registers are 64 bits wide, and QEMU reads and
 * writes them as 32: a value read is truncated, then zero-extended, and a
 * value written is truncated. The vCPU calls the library itself, as
 * apple-gfx.c's accesses do: an access waits only on the IOSurface device's
 * thread, whose one callback schedules a BH.
 */
static uint64_t iosfc_read(void *opaque, hwaddr offset, unsigned size)
{
    AppleGFXMMIOState *s = opaque;
    uint64_t value = (uint32_t)rvg_iosurface_device_mmio_read(s->pgiosfc,
                                                              offset);

    trace_apple_gfx_mmio_iosfc_read(offset, value);
    return value;
}

static void iosfc_write(void *opaque, hwaddr offset, uint64_t val,
                        unsigned size)
{
    AppleGFXMMIOState *s = opaque;

    rvg_iosurface_device_mmio_write(s->pgiosfc, offset, (uint32_t)val);
    trace_apple_gfx_mmio_iosfc_write(offset, val);
}

static const MemoryRegionOps apple_iosfc_ops = {
    .read = iosfc_read,
    .write = iosfc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
};

static void raise_irq_bh(void *opaque)
{
    qemu_irq *irq = opaque;

    qemu_irq_pulse(*irq);
}

/* On the IOSurface device's own thread. */
static void apple_gfx_mmio_iosfc_raise_interrupt_cb(void *ctx, uint32_t vector)
{
    AppleGFXMMIOState *s = ctx;

    trace_apple_gfx_iosfc_raise_irq(vector);
    aio_bh_schedule_oneshot(qemu_get_aio_context(),
                            raise_irq_bh, &s->irq_iosfc);
}

static bool apple_gfx_mmio_create_iosurface_device(AppleGFXMMIOState *s,
                                                   Error **errp)
{
    /* The library copies the ranges. */
    g_autoptr(GArray) memory_ranges = apple_gfx_new_memory_ranges(NULL);
    RvgMemoryMap memory_map = {
        .ranges = (const RvgMemoryRange *)memory_ranges->data,
        .range_count = memory_ranges->len,
    };
    RvgIOSurfaceCallbacks callbacks = {
        .struct_size = sizeof(callbacks),
        .ctx = s,
        .raise_interrupt = apple_gfx_mmio_iosfc_raise_interrupt_cb,
    };
    RvgIOSurfaceDeviceConfig config = {
        .struct_size = sizeof(config),
        .memory_map = &memory_map,
        .callbacks = &callbacks,
#ifdef CONFIG_RVG_GUEST_PAGE_SHIFT
        .guest_page_shift = s->guest_page_shift,
#endif
    };
    RvgStatus status;

    status = rvg_iosurface_device_create(&config, &s->pgiosfc);
    if (status != RVG_OK) {
        error_setg(errp, "apple-gfx-mmio: rvg_iosurface_device_create: %s",
                   rvg_status_message(status));
        return false;
    }
    return true;
}

/*
 * On a library thread (a FIFO's or the device's reporting thread), or inside
 * a call that may call back: an MMIO access, on the vCPU's thread, or
 * apple_gfx_mmio_reset's.
 */
static void apple_gfx_mmio_raise_interrupt_cb(void *ctx, uint32_t vector)
{
    AppleGFXMMIOState *s = ctx;

    trace_apple_gfx_raise_irq(vector);
    aio_bh_schedule_oneshot(qemu_get_aio_context(),
                            raise_irq_bh, &s->irq_gfx);
}

static int apple_gfx_mmio_migration(NotifierWithReturn *n, MigrationEvent *e,
                                    Error **errp);
static void apple_gfx_mmio_run_state(void *opaque, bool running,
                                     RunState state);

static void apple_gfx_mmio_realize(DeviceState *dev, Error **errp)
{
    AppleGFXMMIOState *s = APPLE_GFX_MMIO(dev);
    RvgHostCallbacks callbacks = {
        .struct_size = sizeof(callbacks),
        .ctx = s,
        .raise_interrupt = apple_gfx_mmio_raise_interrupt_cb,
    };
    RvgDeviceConfig config = {
        .struct_size = sizeof(config),
        /* The IOSurface device made below maps the guest's IOSurfaces. */
        .use_iosurface_mapper = true,
        .process_isolation = s->process_isolation,
        .callbacks = &callbacks,
#ifdef CONFIG_RVG_GUEST_PAGE_SHIFT
        .guest_page_shift = s->guest_page_shift,
#endif
    };

    if (!apple_gfx_common_realize(&s->common, dev, &config, errp)) {
        return;
    }

    if (!apple_gfx_mmio_create_iosurface_device(s, errp)) {
        return;
    }
    migration_add_notifier(&s->migration, apple_gfx_mmio_migration);
    qemu_add_vm_change_state_handler(apple_gfx_mmio_run_state, s);
}

static void apple_gfx_mmio_init(Object *obj)
{
    AppleGFXMMIOState *s = APPLE_GFX_MMIO(obj);

    apple_gfx_common_init(obj, &s->common, TYPE_APPLE_GFX_MMIO);

    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->common.iomem_gfx);
    memory_region_init_io(&s->iomem_iosfc, obj, &apple_iosfc_ops, s,
                          TYPE_APPLE_GFX_MMIO, 0x10000);
    /*
     * IOSurface MMIO reads are atomic loads and writes synchronize on the
     * library's own queue/locks; raise_interrupt only schedules a BH.
     */
    memory_region_enable_tcg_lockless_io(&s->iomem_iosfc);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem_iosfc);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq_gfx);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq_iosfc);
}

static void apple_gfx_mmio_finalize(Object *obj)
{
    AppleGFXMMIOState *s = APPLE_GFX_MMIO(obj);

    apple_gfx_common_finalize(&s->common);
}

static void apple_gfx_mmio_reset(Object *obj, ResetType type)
{
    AppleGFXMMIOState *s = APPLE_GFX_MMIO(obj);

    rvg_device_reset(s->common.pgdev);
}

/*
 * Snapshots. The library's save writes what the GPU holds back to the guest's
 * memory and gives a small state; its resume makes everything again from both.
 * So the save must come before the guest's memory is saved: at the start of an
 * outgoing migration, which needs the guest stopped. When this guest is about
 * to run again, the device goes on as it was; in a QEMU that loaded the state,
 * it resumes from it then.
 */
static bool apple_gfx_mmio_suspend(AppleGFXMMIOState *s, Error **errp)
{
    RvgBytes gfx = { 0 }, iosfc = { 0 };
    int64_t t0 = g_get_monotonic_time();
    RvgStatus status;

    if (s->suspended) {
        return true;
    }
    rvg_device_pause(s->common.pgdev);
    status = rvg_device_save_state(s->common.pgdev, &gfx);
    if (status == RVG_OK) {
        status = rvg_iosurface_device_suspend(s->pgiosfc, &iosfc);
    }
    if (status != RVG_OK) {
        error_setg(errp, "apple-gfx: save: %s", rvg_status_message(status));
        rvg_bytes_free(gfx);
        rvg_device_unpause(s->common.pgdev);
        return false;
    }
    g_free(s->gfx_state);
    g_free(s->iosfc_state);
    s->gfx_state = g_memdup2(gfx.data, gfx.length);
    s->gfx_state_len = gfx.length;
    s->iosfc_state = g_memdup2(iosfc.data, iosfc.length);
    s->iosfc_state_len = iosfc.length;
    rvg_bytes_free(gfx);
    rvg_bytes_free(iosfc);
    s->suspended = true;
    info_report("apple-gfx: saved in %" PRId64 " ms",
                (g_get_monotonic_time() - t0) / 1000);
    return true;
}

static void apple_gfx_mmio_resume(AppleGFXMMIOState *s)
{
    RvgResumeError why = RVG_RESUME_ERROR_NONE;
    int64_t t0 = g_get_monotonic_time();
    RvgStatus status;

    s->suspended = false;
    if (!s->loaded) {
        rvg_device_unpause(s->common.pgdev);
        return;
    }
    /* This process's device has none of the guest's surfaces yet. */
    s->loaded = false;
    status = rvg_iosurface_device_resume(s->pgiosfc, s->iosfc_state,
                                         s->iosfc_state_len);
    if (status != RVG_OK) {
        error_report("apple-gfx: IOSurface device's resume: %s",
                     rvg_status_message(status));
    }
    status = rvg_device_will_resume(s->common.pgdev, s->gfx_state,
                                    s->gfx_state_len, &why);
    if (status != RVG_OK) {
        error_report("apple-gfx: resume: %s (reason %" PRIu32 ")",
                     rvg_status_message(status), why);
        return;
    }
    rvg_device_did_resume(s->common.pgdev);
    info_report("apple-gfx: resumed in %" PRId64 " ms",
                (g_get_monotonic_time() - t0) / 1000);
}

static void apple_gfx_mmio_run_state(void *opaque, bool running, RunState state)
{
    AppleGFXMMIOState *s = opaque;

    if (running && s->suspended) {
        apple_gfx_mmio_resume(s);
    }
}

static int apple_gfx_mmio_migration(NotifierWithReturn *n, MigrationEvent *e,
                                    Error **errp)
{
    AppleGFXMMIOState *s = container_of(n, AppleGFXMMIOState, migration);

    if (e->type != MIG_EVENT_PRECOPY_SETUP) {
        return 0;
    }
    if (runstate_is_running()) {
        error_setg(errp, "stop the guest before saving it: its graphics are "
                   "saved first");
        return -EBUSY;
    }
    return apple_gfx_mmio_suspend(s, errp) ? 0 : -EIO;
}

static int apple_gfx_mmio_post_load(void *opaque, int version_id)
{
    AppleGFXMMIOState *s = opaque;

    s->suspended = true;
    s->loaded = true;
    return 0;
}

static const VMStateDescription vmstate_apple_gfx_mmio = {
    .name = "apple-gfx-mmio",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = apple_gfx_mmio_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(gfx_state_len, AppleGFXMMIOState),
        VMSTATE_VBUFFER_ALLOC_UINT32(gfx_state, AppleGFXMMIOState, 0, NULL,
                                     gfx_state_len),
        VMSTATE_UINT32(iosfc_state_len, AppleGFXMMIOState),
        VMSTATE_VBUFFER_ALLOC_UINT32(iosfc_state, AppleGFXMMIOState, 0, NULL,
                                     iosfc_state_len),
        VMSTATE_END_OF_LIST()
    },
};

/* Tries the pair without the rest of a snapshot: qom-set PATH x-suspend-resume true */
static void apple_gfx_mmio_suspend_resume(Object *obj, bool value, Error **errp)
{
    AppleGFXMMIOState *s = APPLE_GFX_MMIO(obj);
    bool running = runstate_is_running();

    if (running) {
        vm_stop(RUN_STATE_PAUSED);
    }
    if (apple_gfx_mmio_suspend(s, errp) && running) {
        vm_start();
    }
}

static const Property apple_gfx_mmio_properties[] = {
    DEFINE_PROP_ARRAY("display-modes", AppleGFXMMIOState,
                      common.num_display_modes, common.display_modes,
                      qdev_prop_apple_gfx_display_mode, AppleGFXDisplayMode),
    /* The guest's display ports, 1 to RVG_MAX_DISPLAY_PORTS. */
    DEFINE_PROP_UINT32("displays", AppleGFXMMIOState, common.num_displays, 1),
    /*
     * In window mode, the mode the guest runs first, scaled by the window:
     * "<width>x<height>" (default 1920x1080), at 1x or followed by "@<ppi>",
     * the density the guest is told for it, or "host" for the host screen's
     * own modes at its density.
     */
    DEFINE_PROP_STRING("resolution", AppleGFXMMIOState, common.resolution),
    /* An explicit display-modes list describes the native panel, first. */
    DEFINE_PROP_UINT32("pixels-per-inch", AppleGFXMMIOState,
                       common.pixels_per_inch, 0),
    /*
     * The library's default is its own build's page size; on an x86_64 host
     * that would be 4 KiB, while every guest of this arm64 device uses 16.
     */
    /*
     * Each user task in its own host process, as on macOS. On Linux that needs
     * every guest RAM range mapped in whole guest pages; turn it off to run
     * the tasks in QEMU's process.
     */
    DEFINE_PROP_BOOL("process-isolation", AppleGFXMMIOState,
                     process_isolation, true),
    DEFINE_PROP_UINT32("guest-page-shift", AppleGFXMMIOState,
                       guest_page_shift, 14),
};

static void apple_gfx_mmio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = apple_gfx_mmio_reset;
    dc->hotpluggable = false;
    dc->realize = apple_gfx_mmio_realize;
    dc->vmsd = &vmstate_apple_gfx_mmio;

    device_class_set_props(dc, apple_gfx_mmio_properties);
    object_class_property_add_bool(klass, "x-suspend-resume", NULL,
                                   apple_gfx_mmio_suspend_resume);
}

static const TypeInfo apple_gfx_mmio_types[] = {
    {
        .name          = TYPE_APPLE_GFX_MMIO,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(AppleGFXMMIOState),
        .class_init    = apple_gfx_mmio_class_init,
        .instance_init = apple_gfx_mmio_init,
        .instance_finalize = apple_gfx_mmio_finalize,
    }
};
DEFINE_TYPES(apple_gfx_mmio_types)
