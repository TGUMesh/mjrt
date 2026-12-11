#!/usr/bin/env bash
# Install the QNX Software Center and QNX SDP 8.0 in WSL Ubuntu 24.04 (or Ubuntu 24.04), from
# the Software Center's Linux installer you downloaded from myQNX. The SDP is installed with the
# Software Center's command-line tool, the way QNX's own port CI does it (qnx-ports/build-files,
# .github/workflows/sdp-build-env.yml).
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   bash scripts/install-qnx-sdp.sh /mnt/c/Users/<you>/Downloads/qnx-setup-<version>-linux.run
#
# First, in a browser:
#   1. Request the free non-commercial license for QNX SDP 8.0 (needs a myQNX account):
#      https://www.qnx.com/getqnx
#   2. When it is ready, accept it and deploy it to yourself in the myQNX License Manager:
#      https://www.qnx.com/account/dashboard/
#   3. Download the QNX Software Center installer for Linux hosts, qnx-setup-<version>-linux.run:
#      https://www.qnx.com/download/group.html?programid=29178
#
# The installer shows QNX's license terms for you to accept. The script then asks for your myQNX
# login and puts it in a file only you can read, deleted when the script ends: the Software
# Center documents this @file form for keeping the password out of its log.
#
# Installs the Software Center into ~/qnx and SDP 8.0 into ~/qnx800 (set QSC_DIR or SDP_DIR to
# change them), then the QEMU target packages QNX's port CI adds (QEMU virt BSP, virtio drivers).
set -euo pipefail

QSC_DIR=${QSC_DIR:-$HOME/qnx}
SDP_DIR=${SDP_DIR:-$HOME/qnx800}
QSC=$QSC_DIR/qnxsoftwarecenter/qnxsoftwarecenter_clt
DOWNLOADS="https://www.qnx.com/download/group.html?programid=29178"
LICENSES="https://www.qnx.com/account/dashboard/"

if [ "$(uname -s)" != Linux ] || [ "$(uname -m)" != x86_64 ]; then
    echo "Run this in WSL Ubuntu (or Ubuntu) on an x86_64 PC: QNX SDP 8.0's Linux host tools need it." >&2
    exit 2
fi
if [ -f "$SDP_DIR/qnxsdp-env.sh" ]; then
    echo "QNX SDP is already installed in $SDP_DIR. In each new shell: source $SDP_DIR/qnxsdp-env.sh"
    exit 0
fi

WORK=                                   # a copy of the installer
LOGIN=                                  # your myQNX login, for the command-line tool
LOG=                                    # the SDP install's messages
cleanup() {
    if [ -n "$WORK" ]; then rm -rf "$WORK"; fi
    if [ -n "$LOGIN" ]; then rm -f "$LOGIN"; fi
    if [ -n "$LOG" ]; then rm -f "$LOG"; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

# 1. The QNX Software Center.
if [ ! -x "$QSC" ]; then
    INSTALLER=
    if [ $# -gt 0 ]; then INSTALLER=${!#}; fi
    if [ -z "$INSTALLER" ] || [ ! -f "$INSTALLER" ]; then
        echo "usage: $0 /mnt/c/Users/<you>/Downloads/qnx-setup-<version>-linux.run" >&2
        echo "Download the QNX Software Center installer for Linux hosts from $DOWNLOADS" >&2
        exit 2
    fi
    case $(basename "$INSTALLER") in
        qnx-setup-*-linux.run) ;;
        *) echo "$INSTALLER is not the Linux installer (qnx-setup-<version>-linux.run)" >&2; exit 2 ;;
    esac
    WORK=$(mktemp -d)
    cp "$INSTALLER" "$WORK/"
    chmod +x "$WORK/$(basename "$INSTALLER")"
    echo "Installing the QNX Software Center. Accept QNX's license terms when it asks. If it asks"
    echo "for a folder, use $QSC_DIR. If its window opens at the end, close it: this script uses"
    echo "its command-line tool."
    (cd "$WORK" && "./$(basename "$INSTALLER")")
    rm -rf "$WORK"
    WORK=
    if [ ! -x "$QSC" ]; then
        echo "No $QSC after the install. If you chose another folder, run this again with" >&2
        echo "QSC_DIR=<that folder>." >&2
        exit 1
    fi
fi

# 2. Your myQNX login, for the command-line tool.
LOGIN=$(mktemp "$HOME/.myqnx-login.XXXXXX")       # mktemp makes it readable by you only
read -rp "myQNX user name (your email): " MYQNX_USER
read -rsp "myQNX password (not shown): " MYQNX_PASS
echo
printf -- '-myqnx.user=%s\n-myqnx.password=%s\n' "$MYQNX_USER" "$MYQNX_PASS" > "$LOGIN"
unset MYQNX_PASS

# 3. Your license: fetch the key deployed to you in myQNX, and activate it.
if ! "$QSC" "@$LOGIN" -syncLicenseKeys; then
    echo "Could not fetch your license. Check your myQNX login, and that the license is accepted" >&2
    echo "and deployed to you in the myQNX License Manager: $LICENSES" >&2
    exit 1
fi
"$QSC" "@$LOGIN" -activateAll || echo "note: activation reported a problem; the install below says if it matters" >&2
"$QSC" "@$LOGIN" -listLicenseKeys || true

# 4. QNX SDP 8.0 (a download of several GB), then the QEMU target packages.
LOG=$(mktemp)
install_sdp() {
    "$QSC" "@$LOGIN" -mirrorBaseline qnx800 -destination "$SDP_DIR" \
        -installBaseline com.qnx.qnx800 2>&1 | tee "$LOG"
}
install_sdp || true
# A freshly synced key can still be inactive ("License key is not activated"), and
# -activateAll may leave it so. -addLicenseKey activates it; then try once more.
KEY_RE='[0-9A-Z]{4}-[0-9A-Z]{4}-[0-9A-Z]{4}-[0-9A-Z]{4}-[0-9A-Z]{4}'
if [ ! -f "$SDP_DIR/qnxsdp-env.sh" ] && grep -q 'is not activated' "$LOG"; then
    KEY=$(grep 'is not activated' "$LOG" | grep -oE "$KEY_RE" | head -1 || true)
    if [ -n "$KEY" ]; then
        echo "Activating your license key, then installing again."
        "$QSC" "@$LOGIN" -addLicenseKey "$KEY" || true
        install_sdp || true
    fi
fi
if [ ! -f "$SDP_DIR/qnxsdp-env.sh" ]; then
    echo "The SDP install did not finish (see the messages above): no $SDP_DIR/qnxsdp-env.sh." >&2
    echo "If it says the license key is not activated, activate the key in the QNX Software" >&2
    echo "Center window (its license keys page) and run this again." >&2
    exit 1
fi
if ! "$QSC" "@$LOGIN" -destination "$SDP_DIR" \
        -installPackage com.qnx.qnx800.target.qemuvirt,com.qnx.qnx800.target.driver.virtio; then
    echo "warning: the QEMU target packages did not install; mkqnximage may not need them" >&2
fi
rm -f "$LOGIN"

# 5. Check the result.
set +eu                                 # the SDP's script is not written for -e and -u
# shellcheck source=/dev/null
source "$SDP_DIR/qnxsdp-env.sh" >/dev/null
set -eu
echo
echo "QNX SDP 8.0 is installed in $SDP_DIR"
echo "  QNX_HOST=$QNX_HOST"
echo "  QNX_TARGET=$QNX_TARGET"
for tool in qcc mkqnximage; do
    if command -v "$tool" >/dev/null; then
        echo "  $tool: $(command -v "$tool")"
    else
        echo "  warning: $tool is not in the SDP's PATH" >&2
    fi
done
echo "In each new shell you build from: source $SDP_DIR/qnxsdp-env.sh"
