#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""
Package this tree's x86_64 system emulator as qemu-refenv, for the hosts
========================================================================

Builds qemu-system-x86_64, stripped, and installs it with the firmware and
data files of every target under 'refenv.prefix', so that the archive's
QEMU stays installed beside it, then packages the install as qemu-refenv.
The libraries the binary links must come from the archive; dpkg-shlibdeps
names their packages, with minimum versions, as the package's Depends.

The deb is <version>+refenv<n> for a release, or <version>+refenv0~g<commit>
for a build of the branch, with 'refenv.n' as <n>.

Retargetable: true
------------------
"""
import errno
import logging as log
import shlex

# TPM and VirtFS are probed, and the rigs and cijoe's qemu wrapper use both,
# so a failed probe must fail the build
CONFIGURE = (
    "--target-list=x86_64-softmmu --enable-kvm --enable-slirp "
    "--enable-linux-io-uring --enable-linux-aio --enable-fdt=system "
    "--enable-seccomp --enable-tpm --enable-virtfs --enable-trace-backends=log "
    "--enable-strip --disable-docs --disable-tools --disable-guest-agent "
    "--disable-gtk --disable-sdl --disable-vnc --disable-spice "
    "--disable-opengl --disable-virglrenderer --disable-werror"
)


def main(args, cijoe):
    """Build the qemu-refenv deb into 'refenv.out'"""

    src = cijoe.getconf("refenv.src")
    out = cijoe.getconf("refenv.out")
    n = cijoe.getconf("refenv.n")
    prefix = cijoe.getconf("refenv.prefix")
    if not (src and out and prefix and str(n).isdigit()):
        log.error("set REFENV_SRC, REFENV_OUT and REFENV_N")
        return errno.EINVAL
    n = int(n)

    err, state = cijoe.run("cat VERSION && git rev-parse --short HEAD", cwd=src)
    if err or len(state.output().split()) < 2:
        log.error(f"could not read QEMU's version in {src}")
        return errno.EINVAL
    base, sha = state.output().split()[-2:]
    version = f"{base}+refenv{n}" if n else f"{base}+refenv0~g{sha}"
    log.info(f"packaging qemu-refenv {version}")

    # The build's output is long and goes to a log of its own
    log_file = f"{out}.build.log"
    err, _ = cijoe.run(
        "build=$(mktemp -d) && echo $build > /tmp/qemu-refenv-build && "
        f"cd $build && {src}/configure --prefix={prefix} {CONFIGURE} "
        f"> {log_file} 2>&1 && ninja -j$(nproc) >> {log_file} 2>&1 && "
        f"DESTDIR=$build/stage ninja install >> {log_file} 2>&1 "
        f"|| {{ tail -n 80 {log_file}; exit 1; }}"
    )
    if err:
        log.error(f"the QEMU build failed; see {log_file}")
        return err

    stage = "$build/stage"
    binary = f"{stage}{prefix}/bin/qemu-system-x86_64"
    err, _ = cijoe.run(
        "build=$(cat /tmp/qemu-refenv-build) && "
        f"install -D -m 0644 {src}/COPYING "
        f"{stage}/usr/share/doc/qemu-refenv/copyright && test -x {binary}"
    )
    if err:
        return err

    # dpkg-shlibdeps fails on a library that no archive package provides
    err, state = cijoe.run(
        "build=$(cat /tmp/qemu-refenv-build) && cd $build && "
        "mkdir -p debian && touch debian/control && "
        f"dpkg-shlibdeps -O -e{binary} > shlibdeps && "
        "sed -n 's/^shlibs:Depends=//p' shlibdeps"
    )
    output = state.output().strip()
    deps = output.splitlines()[-1] if not err and output else ""
    if not deps:
        log.error("dpkg-shlibdeps found no packages for qemu-system-x86_64")
        return errno.ENOENT
    err, state = cijoe.run("dpkg --print-architecture")
    arch = state.output().strip().splitlines()[-1]

    control = f"""Package: qemu-refenv
Version: {version}
Architecture: {arch}
Maintainer: Simon A. F. Lund <os@safl.dk>
Depends: {deps}
Section: misc
Priority: optional
Homepage: https://github.com/refenv/qemu/tree/refenv/artifacts
Description: QEMU x86_64 system emulator for systems-devenv's hosts
 qemu-system-x86_64 from {sha}, with the firmware and data files of every
 target, under {prefix}. The tree carries vfio-user client changes:
 twin-socket mode, no reply to a failed server request that asked for none,
 and the vfio-user-pci property x-peer-mmio, which maps other PCI devices'
 BARs for the server's DMA.
"""
    return cijoe.run(
        "build=$(cat /tmp/qemu-refenv-build) && "
        f"mkdir -p {stage}/DEBIAN {out} && "
        f"printf '%s' {shlex.quote(control)} > {stage}/DEBIAN/control && "
        f"dpkg-deb --root-owner-group -Zxz --build {stage} {out} && "
        f"rm -rf $build && ls {out}/qemu-refenv_*.deb"
    )[0]
