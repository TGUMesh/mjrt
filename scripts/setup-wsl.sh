#!/usr/bin/env bash
# One-time setup of WSL Ubuntu 24.04 (or Ubuntu 24.04 itself) for building mjrt and
# running QNX 8.0 in QEMU. QEMU networking follows QNX's "QNX in QEMU on WSL" codelab:
# libvirt's default network provides the virbr0 bridge.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   bash scripts/setup-wsl.sh
#
# Not done here, because it needs your myQNX account: QNX SDP 8.0. Install it with
# scripts/install-qnx-sdp.sh (see README.md, "Run it").
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
    build-essential cmake git python3 python3-venv python3-pip curl rsync xz-utils \
    openssh-client sshpass net-tools \
    qemu-system-x86 qemu-utils qemu-kvm libvirt-daemon-system libvirt-clients bridge-utils

# Ubuntu starts libvirtd with "--timeout 120": it exits when idle, and when it comes back
# it does not take over the running default network again, so the network's DHCP server
# (dnsmasq) can be lost and the QNX VM never gets an address. Keep libvirtd running.
echo 'LIBVIRTD_ARGS=""' | sudo tee /etc/default/libvirtd >/dev/null
sudo systemctl enable --now libvirtd
sudo systemctl restart libvirtd
sudo virsh net-start default 2>/dev/null || true      # already running is fine
sudo virsh net-autostart default
# When WSL starts, libvirtd can start twice; the second start finds virbr0 already there,
# refuses to autostart the network ("Network is already in use by interface virbr0") and
# runs no DHCP server. This unit runs after libvirtd at every WSL start: if the network is
# down, it removes the leftover bridge and starts the network again.
sudo tee /etc/systemd/system/qnx-net.service >/dev/null <<'UNIT'
[Unit]
Description=Make sure libvirt's default network (virbr0 and its DHCP) is up for QNX VMs
After=libvirtd.service
Wants=libvirtd.service

[Service]
Type=oneshot
ExecStart=/bin/sh -c 'virsh net-info default | grep -q "Active: *yes" || { ip link delete virbr0 2>/dev/null; virsh net-start default; }'

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable qnx-net.service
sudo mkdir -p /etc/qemu
echo "allow virbr0" | sudo tee /etc/qemu/bridge.conf >/dev/null
sudo chmod 640 /etc/qemu/bridge.conf
sudo chown root:kvm /etc/qemu/bridge.conf
# mkqnximage's run script needs QEMU's bridge helper to be setuid root, so that QEMU can
# attach the VM to virbr0 (it stops with "qemu-bridge-helper not setuid" otherwise).
sudo chmod u+s /usr/lib/qemu/qemu-bridge-helper
sudo usermod -aG kvm,libvirt "$USER"

if [ ! -f "$HOME/.ssh/id_ed25519" ]; then
    ssh-keygen -t ed25519 -N "" -f "$HOME/.ssh/id_ed25519" -C "mjrt-dev"
fi

# Node.js for building the viewer: Vite needs 20.19 or later, newer than Ubuntu 24.04's
# package. Install the current Node 22 LTS from nodejs.org into ~/.local/node, checking
# the download against the release's SHA-256 list.
node_ok() {
    command -v node >/dev/null 2>&1 && node -e '
        const [a, b] = process.versions.node.split(".").map(Number);
        process.exit(a > 20 || (a === 20 && b >= 19) ? 0 : 1);'
}
if ! node_ok; then
    base=https://nodejs.org/dist/latest-v22.x
    line=$(curl -fsSL "$base/SHASUMS256.txt" | grep ' node-v22\.[0-9.]*-linux-x64\.tar\.xz$')
    file=${line##* }
    tmp=$(mktemp -d)
    curl -fsSL -o "$tmp/$file" "$base/$file"
    (cd "$tmp" && echo "$line" | sha256sum -c -)
    mkdir -p "$HOME/.local/node"
    tar -xJf "$tmp/$file" -C "$HOME/.local/node" --strip-components=1
    rm -rf "$tmp"
    grep -q '.local/node/bin' "$HOME/.bashrc" || echo 'export PATH="$HOME/.local/node/bin:$PATH"' >> "$HOME/.bashrc"
    export PATH="$HOME/.local/node/bin:$PATH"
fi
echo "Node.js $(node --version)"

# Python for the host tools and tests: MuJoCo's Python bindings, numpy, pytest.
REPO=$(cd "$(dirname "$0")/.." && pwd)
[ -x "$REPO/.venv/bin/python" ] || python3 -m venv "$REPO/.venv"
"$REPO/.venv/bin/pip" install -q -r "$REPO/host/requirements.txt"
echo "Python venv: $REPO/.venv ($("$REPO/.venv/bin/python" -c 'import mujoco; print("mujoco", mujoco.__version__)'))"

echo
if [ -e /dev/kvm ]; then
    echo "KVM: available (QEMU runs at near-native speed)"
else
    echo "KVM: /dev/kvm missing. QEMU still works, but slowly. On Windows 11, WSL 2 enables"
    echo "     nested virtualization by default; check that virtualization is on in the BIOS."
fi
ip -brief addr show virbr0 2>/dev/null || echo "virbr0 not up yet: try 'sudo virsh net-start default'"
echo
echo "Done. Log out of WSL and back in (wsl --shutdown, then wsl) for the kvm/libvirt groups."
echo "Next: bash scripts/install-qnx-sdp.sh <the qnx-setup-*-linux.run you downloaded from myQNX>,"
echo "      then: source ~/qnx800/qnxsdp-env.sh && scripts/build-all.sh"
