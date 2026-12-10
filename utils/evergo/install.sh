#!/bin/sh
# SPDX-License-Identifier: CC0-1.0
#
# Install the runtime configuration needed by the MT6833P Xiaomi "evergo"
# (Redmi Note 11T 5G) mainline camera stack.
#
# The S5KJN1 tuning data itself is installed by "meson install" as part of the
# ipa_softisp module, this script only takes care of the system wide files.
#
# Usage: sudo ./install.sh [--uninstall]

set -eu

srcdir=$(dirname "$0")
destdir=${DESTDIR:-}

CONFIG_DIR="${destdir}/etc/libcamera"
UDEV_DIR="${destdir}/etc/udev/rules.d"

if [ "${1:-}" = "--uninstall" ]; then
	rm -f "${CONFIG_DIR}/configuration.yaml"
	rm -f "${UDEV_DIR}/70-dma-heap-video.rules"
else
	install -d "${CONFIG_DIR}"
	install -m 0644 "${srcdir}/etc/libcamera/configuration.yaml" \
		"${CONFIG_DIR}/configuration.yaml"

	install -d "${UDEV_DIR}"
	install -m 0644 "${srcdir}/etc/udev/rules.d/70-dma-heap-video.rules" \
		"${UDEV_DIR}/70-dma-heap-video.rules"
fi

if [ -z "${destdir}" ]; then
	udevadm control --reload-rules || true
	udevadm trigger --subsystem-match=dma_heap || true

	# PipeWire only picks up a new camera stack on restart.
	runuser -u "${SUDO_USER:-root}" -- \
		systemctl --user restart wireplumber pipewire 2>/dev/null || true
fi

echo "evergo camera configuration installed to ${CONFIG_DIR:-/etc/libcamera}"
