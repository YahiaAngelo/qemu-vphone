/*
 * Apple virtual platform battery, PCI 106b:1a07.
 *
 * Queue 0 returns charge changes to an iOS guest. With host-battery and
 * host-ac, poll Linux power_supply attributes. Otherwise report a full
 * battery on AC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/pci/pci_ids.h"
#include "hw/qdev-properties.h"
#include "hw/virtio/virtio-pci.h"
#include "hw/vmapple/vmapple.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/iov.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_VMAPPLE_POWER "vmapple-power-source-device"
#define TYPE_VMAPPLE_POWER_PCI "vmapple-power-source-pci"

OBJECT_DECLARE_SIMPLE_TYPE(VMApplePower, VMAPPLE_POWER)
OBJECT_DECLARE_SIMPLE_TYPE(VMApplePowerPCI, VMAPPLE_POWER_PCI)

typedef struct BatterySample {
    uint8_t percent;
    bool connected;
    bool charging;
    bool full;
} BatterySample;

struct VMApplePower {
    VirtIODevice parent_obj;
    VirtQueue *events;
    QEMUTimer *poll_timer;
    char *host_battery;
    char *host_ac;
    BatterySample sample;
    bool pending;
};

struct VMApplePowerPCI {
    VirtIOPCIProxy parent_obj;
    VMApplePower power;
};

static char *read_attribute(const char *dir, const char *name)
{
    g_autofree char *path = g_build_filename(dir, name, NULL);
    char *value;

    if (!g_file_get_contents(path, &value, NULL, NULL)) {
        return NULL;
    }
    return g_strstrip(value);
}

static bool read_sample(VMApplePower *s, BatterySample *sample)
{
    g_autofree char *capacity = read_attribute(s->host_battery, "capacity");
    g_autofree char *status = read_attribute(s->host_battery, "status");
    g_autofree char *online = read_attribute(s->host_ac, "online");
    guint64 percent;

    if (!capacity || !status || !online ||
        !g_ascii_string_to_unsigned(capacity, 10, 0, 100, &percent, NULL) ||
        (strcmp(online, "0") && strcmp(online, "1"))) {
        return false;
    }
    sample->percent = percent;
    sample->connected = online[0] == '1';
    sample->charging = sample->connected && !strcmp(status, "Charging");
    sample->full = !strcmp(status, "Full");
    return true;
}

static void power_send(VirtIODevice *vdev, VirtQueue *vq)
{
    VMApplePower *s = VMAPPLE_POWER(vdev);
    VirtQueueElement *elem;
    union {
        double percent;
        uint64_t bits;
    } charge = { .percent = s->sample.percent };
    uint8_t event[12] = { 1 }; /* battery state change */

    if (!s->pending || !virtio_queue_ready(vq)) {
        return;
    }
    elem = virtqueue_pop(vq, sizeof(*elem));
    if (!elem) {
        return;
    }
    /* The guest posts an eight-byte request and a writable event buffer. */
    if (iov_size(elem->out_sg, elem->out_num) != 8 ||
        iov_size(elem->in_sg, elem->in_num) < sizeof(event)) {
        virtio_error(vdev, "invalid power source event buffer");
        virtqueue_detach_element(vq, elem, 0);
        g_free(elem);
        return;
    }
    stq_le_p(event + 1, charge.bits);
    event[9] = s->sample.connected;
    event[10] = s->sample.charging;
    event[11] = s->sample.full;
    iov_from_buf(elem->in_sg, elem->in_num, 0, event, sizeof(event));
    virtqueue_push(vq, elem, sizeof(event));
    g_free(elem);
    s->pending = false;
    virtio_notify(vdev, vq);
}

static void power_request(VirtIODevice *vdev, VirtQueue *vq)
{
    VMApplePower *s = VMAPPLE_POWER(vdev);

    /* iOS posts its first buffer while it is still arming the interrupt. */
    if (s->pending) {
        timer_mod_anticipate(s->poll_timer,
                             qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 250);
    }
}

static void power_poll(void *opaque)
{
    VMApplePower *s = opaque;
    BatterySample next;

    if (s->host_battery && read_sample(s, &next) &&
        (next.percent != s->sample.percent ||
         next.connected != s->sample.connected ||
         next.charging != s->sample.charging || next.full != s->sample.full)) {
        s->sample = next;
        s->pending = true;
    }
    if (VIRTIO_DEVICE(s)->status & VIRTIO_CONFIG_S_DRIVER_OK) {
        power_send(VIRTIO_DEVICE(s), s->events);
    }
    if (s->host_battery || s->pending) {
        timer_mod(s->poll_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5000);
    }
}

static void power_get_config(VirtIODevice *vdev, uint8_t *config)
{
    config[0] = 0; /* internal battery */
}

static uint64_t power_get_features(VirtIODevice *vdev, uint64_t features,
                                   Error **errp)
{
    return features;
}

static void power_reset(VirtIODevice *vdev)
{
    VMAPPLE_POWER(vdev)->pending = true;
}

static void power_realize(DeviceState *dev, Error **errp)
{
    VMApplePower *s = VMAPPLE_POWER(dev);
    VirtIODevice *vdev = VIRTIO_DEVICE(dev);

    if (!!s->host_battery != !!s->host_ac) {
        error_setg(errp, "host-battery and host-ac must be set together");
        return;
    }
    s->sample = (BatterySample){ .percent = 100, .connected = true,
                                .full = true };
    if (s->host_battery && !read_sample(s, &s->sample)) {
        error_setg(errp, "cannot read battery capacity/status or AC online");
        return;
    }
    virtio_init(vdev, VMAPPLE_VIRTIO_POWER_ID, 1);
    vdev->name = "vmapple-power-source";
    s->events = virtio_add_queue(vdev, 16, power_request);
    s->pending = true;
    s->poll_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, power_poll, s);
}

static void power_unrealize(DeviceState *dev)
{
    VMApplePower *s = VMAPPLE_POWER(dev);

    timer_free(s->poll_timer);
    virtio_del_queue(VIRTIO_DEVICE(dev), 0);
    virtio_cleanup(VIRTIO_DEVICE(dev));
}

static int power_post_load(void *opaque, int version_id)
{
    VMApplePower *s = opaque;

    /* A restored phone should take its next reading from this host. */
    s->pending = true;
    power_request(VIRTIO_DEVICE(s), s->events);
    return 0;
}

static const VMStateDescription vmstate_power = {
    .name = TYPE_VMAPPLE_POWER,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = power_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_VIRTIO_DEVICE,
        VMSTATE_END_OF_LIST()
    },
};

static const Property power_properties[] = {
    DEFINE_PROP_STRING("host-battery", VMApplePower, host_battery),
    DEFINE_PROP_STRING("host-ac", VMApplePower, host_ac),
};

static void power_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    VirtioDeviceClass *vdc = VIRTIO_DEVICE_CLASS(klass);

    device_class_set_props(dc, power_properties);
    dc->vmsd = &vmstate_power;
    vdc->get_config = power_get_config;
    vdc->get_features = power_get_features;
    vdc->reset = power_reset;
    vdc->realize = power_realize;
    vdc->unrealize = power_unrealize;
}

static void power_pci_realize(VirtIOPCIProxy *proxy, Error **errp)
{
    VMApplePowerPCI *pci = VMAPPLE_POWER_PCI(proxy);
    PCIDevice *dev = PCI_DEVICE(proxy);

    virtio_pci_force_virtio_1(proxy);
    if (!qdev_realize(DEVICE(&pci->power), BUS(&proxy->bus), errp)) {
        return;
    }
    pci_config_set_vendor_id(dev->config, PCI_VENDOR_ID_APPLE);
    pci_config_set_device_id(dev->config, VMAPPLE_VIRTIO_POWER_ID);
}

static void power_pci_init(Object *obj)
{
    VMApplePowerPCI *pci = VMAPPLE_POWER_PCI(obj);

    virtio_instance_init_common(obj, &pci->power, sizeof(pci->power),
                                TYPE_VMAPPLE_POWER);
    VIRTIO_PCI(obj)->nvectors = 2; /* one event queue and one config vector */
}

static void power_pci_class_init(ObjectClass *klass, const void *data)
{
    VIRTIO_PCI_CLASS(klass)->realize = power_pci_realize;
    PCI_DEVICE_CLASS(klass)->class_id = PCI_CLASS_OTHERS;
    set_bit(DEVICE_CATEGORY_MISC, DEVICE_CLASS(klass)->categories);
}

static const TypeInfo power_type = {
    .name = TYPE_VMAPPLE_POWER,
    .parent = TYPE_VIRTIO_DEVICE,
    .instance_size = sizeof(VMApplePower),
    .class_init = power_class_init,
};
static const VirtioPCIDeviceTypeInfo power_pci_type = {
    .generic_name = TYPE_VMAPPLE_POWER_PCI,
    .instance_size = sizeof(VMApplePowerPCI),
    .instance_init = power_pci_init,
    .class_init = power_pci_class_init,
};

static void power_register_types(void)
{
    type_register_static(&power_type);
    virtio_pci_types_register(&power_pci_type);
}
type_init(power_register_types)
