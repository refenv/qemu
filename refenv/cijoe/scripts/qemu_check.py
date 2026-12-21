#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""
Install qemu-refenv and check what the hosts rely on
====================================================

Installs the qemu-refenv deb from 'refenv.out', with its Depends from the
archive, and checks the qemu-system-x86_64 under 'refenv.prefix':

* it has the vfio-user-pci property x-peer-mmio
* it has every device type that systems-devenv's rigs and cijoe's qemu
  wrapper pass
* it builds a q35 machine, with its own firmware, from the devices and
  backends that the rigs combine: a memfd memory backend, the intel-iommu,
  a PCIe switch with an NVMe controller in a subsystem behind it, and
  virtio-net on a user netdev that forwards a port

Twin-socket mode needs a vfio-user server, and the TPM needs swtpm, so this
check exercises neither.

Retargetable: true
------------------
"""
import errno
import logging as log

DEVICES = (
    "intel-iommu pcie-root-port x3130-upstream xio3130-downstream nvme nvme-ns "
    "nvme-subsys virtio-net-pci virtio-blk-pci virtio-9p-pci ide-hd tpm-tis "
    "vfio-pci vfio-user-pci"
)

MACHINE = (
    "-M q35 -accel tcg -m 128M -nodefaults -display none -monitor stdio -S "
    "-object memory-backend-memfd,id=mem,size=128M,share=on "
    "-machine memory-backend=mem -device intel-iommu "
    "-device pcie-root-port,id=rp,chassis=1,slot=0 "
    "-device x3130-upstream,id=up,bus=rp "
    "-device xio3130-downstream,id=dn,bus=up,chassis=2,slot=0 "
    "-device nvme-subsys,id=subsys,nqn=check "
    "-device nvme,serial=check,subsys=subsys,bus=dn "
    "-netdev user,id=net,hostfwd=tcp:127.0.0.1:0-:22 "
    "-device virtio-net-pci,netdev=net"
)


def main(args, cijoe):
    """Install and check the qemu-refenv deb"""

    out = cijoe.getconf("refenv.out")
    qemu = f"{cijoe.getconf('refenv.prefix')}/bin/qemu-system-x86_64"

    err, _ = cijoe.run(
        "export DEBIAN_FRONTEND=noninteractive && apt-get -qy update && "
        f"apt-get -qy install --no-install-recommends {out}/qemu-refenv_*.deb"
    )
    if err:
        return err

    err, _ = cijoe.run(
        f"{qemu} -device vfio-user-pci,help | grep -w x-peer-mmio"
    )
    if err:
        log.error(f"{qemu} has no vfio-user-pci property x-peer-mmio")
        return errno.ENOENT

    err, _ = cijoe.run(
        f"types=$({qemu} -device help) && for d in {DEVICES}; do "
        "echo \"$types\" | grep -q \"name \\\"$d\\\"\" || "
        "{ echo \"no device $d\"; exit 1; }; done"
    )
    if err:
        log.error(f"{qemu} lacks a device type that the rigs use")
        return errno.ENOENT

    # 'quit' on the monitor returns 0 once the machine, with its BIOS, is built
    err, _ = cijoe.run(f"echo quit | timeout 60 {qemu} {MACHINE}")
    if err:
        log.error(f"{qemu} did not build a q35 machine with the rigs' devices")
        return err

    return 0
