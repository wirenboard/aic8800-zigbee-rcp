#!/bin/sh
# Download the vendor's RF test firmware and the patches it needs (not part of this repository) and check them.
# usage: fetch-firmware.sh [directory]      (default: vendor-firmware next to host/)
set -eu
D=${1:-"$(dirname "$0")/../vendor-firmware"}
URL=https://raw.githubusercontent.com/shenmintao/aic8800d80/2e75f8885a053914c1b0328fdf4950f52691495d/fw/aic8800D80
mkdir -p "$D"; cd "$D"
cat > SHA256SUMS <<SUMS
5abae35d6718d031f93ae8287d008b6b9ee9504c47dd212239907e30c006bba8  lmacfw_rf_8800d80_u02.bin
a526cbd02fcdc495f049f3ad6b5933cb08cd984b16790c716a060d582fee1a56  fw_adid_8800d80_u02.bin
f0e2f5bbc17bc327ca7f1574ff55370dfd863d931514347bb4abc18a74f6218f  fw_patch_8800d80_u02.bin
ca738f5ea5aca6021c4f48b60ff35e835dfdaf072a8490e3ba8ba0a42440e3e5  fw_patch_8800d80_u02_ext0.bin
9decb77435b7e9713e33e32da483d683b7329ed93b672b2d1b134031d7da5f67  fw_patch_table_8800d80_u02.bin
SUMS
while read -r _ f; do [ -f "$f" ] || curl -fsSLo "$f" "$URL/$f"; done < SHA256SUMS
sha256sum -c SHA256SUMS
