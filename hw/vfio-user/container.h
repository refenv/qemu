/*
 * vfio-user specific definitions.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_VFIO_USER_CONTAINER_H
#define HW_VFIO_USER_CONTAINER_H


#include "hw/vfio/vfio-container.h"
#include "hw/vfio-user/proxy.h"

/* MMU container sub-class for vfio-user. */
struct VFIOUserContainer {
    VFIOContainer parent_obj;

    VFIOUserProxy *proxy;

    /*
     * With x-peer-mmio, the BARs of other PCI devices in the DMA address space
     * are mapped to the server without a file descriptor, so the server can
     * reach them with VFIO_USER_DMA_READ and VFIO_USER_DMA_WRITE.
     */
    MemoryListener peer_listener;
    bool peer_listener_registered;
    Object *owner;
};

OBJECT_DECLARE_SIMPLE_TYPE(VFIOUserContainer, VFIO_IOMMU_USER);

#endif /* HW_VFIO_USER_CONTAINER_H */
