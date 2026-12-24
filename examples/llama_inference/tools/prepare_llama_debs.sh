#!/usr/bin/env bash
# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Prepare the K3 nightly packages without running apt or changing the system.

set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
readonly URL=https://archive.spacemit.com/ros2/llama.cpp
readonly LLAMA=llama.cpp-tools-spacemit_0.2.5+20261224_riscv64.deb
readonly RUNTIME=spacemit-runtime_0.7.6+20261224_riscv64.deb
readonly LOCAL=llama.cpp-tools-spacemit_0.2.5+20261224+so101.1_riscv64.deb
mkdir -p output/debs
cd output/debs
STAGE=$(mktemp -d .prepare.XXXXXXXX)
readonly STAGE
trap 'rm -rf -- "$STAGE"' EXIT

for file in "$LLAMA" "$RUNTIME"; do
    curl --fail --location --retry 3 --proto '=https' -o "$STAGE/$file" "$URL/$file"
done

(
    cd "$STAGE"
    sha256sum --check <<SUMS
bf01fea900e1edf04718d3e7757e918d39a624019bd5d01537d84ad680b2935d  $LLAMA
46b1aa8b38a992b4e7096abf8c7b55761f3944c003acdaa17ece9cbc31f7ed08  $RUNTIME
SUMS

    # This nightly also ships private copies of SPERT and an older TCM. Keep their
    # actual owning packages and the original versioned dependencies instead.
    dpkg-deb --raw-extract "$LLAMA" engine
    (
        cd engine
        rm usr/lib/libspert.so{,.1,.0.7.6} usr/lib/libspine_tcm.so{,.3,.3.0.0}
        sed -i -e '/^libspert /d' -e '/^libspine_tcm /d' \
            -e 's/0\.2\.5+20261224/0.2.5+20261224+so101.1/g' DEBIAN/shlibs
        # The nightly RPATH includes a build machine path and the working directory.
        find usr/bin usr/lib -type f -exec patchelf --remove-rpath {} +
        find usr -type f -print0 | LC_ALL=C sort -z | xargs -0 md5sum > DEBIAN/md5sums
        size=$(du --apparent-size -sk usr | cut -f1)
        sed -i -e 's/^Version: .*/Version: 0.2.5+20261224+so101.1/' \
            -e "s/^Installed-Size: .*/Installed-Size: $size/" DEBIAN/control
    )
    dpkg-deb --root-owner-group --build engine "$LOCAL"
)
mv -f -- "$STAGE/$RUNTIME" "$STAGE/$LOCAL" .
echo "Prepared output/debs/$RUNTIME and output/debs/$LOCAL"
