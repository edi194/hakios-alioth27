#!/bin/bash
# Private firmware staging for the Redmi K40 / POCO F3 (alioth) external SDX55M modem and
# native CommCenter/AppleBaseband path (drivers/board/alioth_mdm.c, alioth_mhi.c,
# iokit/Kernel/hakios.alioth_baseband.cpp). Nothing on the phone is modified, and nothing
# pulled here is ever committed (firmware/.gitignore; tools/check-publishable.sh):
# the EFS partition copies hold this phone's IMEI/calibration.
#
# usage:
#   tools/pull-modem-fw.sh pull [OUT_DIR]       pull from Android over adb (requires Magisk su)
#   tools/pull-modem-fw.sh unpack-baseband IPSW [OUT_DIR]
#                                               extract Apple's Mav20 baseband firmware
#                                               (Firmware/Mav20-*.bbfw inside the iPhone IPSW)
#   OUT_DIR defaults to firmware/${BOARD:-alioth}/modem
#
# Layout (consumed by darwin/tools/mkimage26.py SDX55_FW=OUT_DIR, staged into the system
# image's /fw/sdx55m, /fw/mdm and /usr/local/standalone/firmware/Baseband/Mav20):
#   sdx55m/   Android /vendor/firmware_mnt/image/sdx55m (sbl1.mbn, multi_image.mbn, ...)
#   parts/    mdm1m9kefs{1,2,3}, mdmddr, msadp (mdm1m9kefs* = EFS, private)
#   mdm/      Android /vendor/firmware_mnt/image/modem_pr and *.jsn, TFTP /readonly/
#   baseband/Mav20/   Apple Mav20 firmware (.mbn + Info.plist) from the iOS IPSW
#   sahara.txt        the SDX55 Sahara image table (from tools/sdx55m-sahara.txt)
set -euo pipefail
RN=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BOARD=${BOARD:-alioth}
OUT_ARG=${2:-}
ACTION=${1:-}

die() { echo "pull-modem-fw: $*" >&2; exit 1; }

pull_android() {
	local OUT=${1:-$RN/firmware/$BOARD/modem}
	local ADB=${ADB:-adb}
	command -v "$ADB" >/dev/null 2>&1 || [ -x "$ADB" ] || die "no adb ($ADB)"
	local A=("$ADB")
	[ -z "${SERIAL:-}" ] || A+=(-s "$SERIAL")
	run() { printf '%s\n' "$1" | "${A[@]}" shell su 2>/dev/null | tr -d '\r'; }
	need() { die "$1 not found on the phone"; }

	umask 077
	[ "$("${A[@]}" get-state 2>/dev/null | tr -d '\r' || true)" = device ] || die "no phone in Android over adb"
	local model
	model=$("${A[@]}" shell getprop ro.product.device 2>/dev/null | tr -d '\r')
	case "$model" in alioth|aliothin) ;; *) die "this is \"$model\", not alioth (Redmi K40 / POCO F3 / Mi 11X)";; esac
	run id | grep -q 'uid=0' || die "su gave no root shell (allow it on the phone, then try again)"

	mkdir -p "$OUT/sdx55m" "$OUT/parts" "$OUT/mdm"

	echo "pull-modem-fw: SDX55M images (/vendor/firmware_mnt/image/sdx55m)"
	local img_list
	img_list=$(run "find /vendor/firmware_mnt/image/sdx55m -maxdepth 1 -type f | sort" | grep '^/' || true)
	[ -n "$img_list" ] || need "/vendor/firmware_mnt/image/sdx55m"
	local tmp_sdx
	tmp_sdx=$(mktemp -d)
	"${A[@]}" exec-out "su -c 'tar -C /vendor/firmware_mnt/image/sdx55m -cf - . 2>/dev/null'" | tar --no-same-permissions -C "$tmp_sdx" -xf -
	chmod -R u+rwX "$tmp_sdx"
	find "$tmp_sdx" -maxdepth 1 -type f -exec cp -f {} "$OUT/sdx55m/" \;
	rm -rf "$tmp_sdx"

	local req
	for req in sbl1.mbn multi_image.mbn xbl_cfg.elf multi_image_qti.mbn devcfg.mbn tz.mbn aop.mbn qdsp6sw.mbn apps.mbn acdb.mbn apdp.mbn hyp.mbn sec.elf; do
		[ -f "$OUT/sdx55m/$req" ] || need "sdx55m/$req"
	done
	# xbl_config.elf in some Android builds is named xbl_cfg.elf on alioth; accept either
	[ -f "$OUT/sdx55m/xbl_cfg.elf" ] || [ -f "$OUT/sdx55m/xbl_config.elf" ] || need "sdx55m/xbl_cfg.elf"
	echo "  $(find "$OUT/sdx55m" -maxdepth 1 -type f | wc -l) files -> $OUT/sdx55m"

	echo "pull-modem-fw: SDX55M EFS/DDR/MSADP partitions (private: contains IMEI)"
	local slot part blk expected dst actual
	slot=$("${A[@]}" shell getprop ro.boot.slot_suffix 2>/dev/null | tr -d '\r' || true)
	for part in mdm1m9kefs1 mdm1m9kefs2 mdm1m9kefs3 mdmddr msadp; do
		blk=$(run "for b in /dev/block/by-name/$part /dev/block/by-name/${part}${slot} /dev/block/bootdevice/by-name/$part /dev/block/bootdevice/by-name/${part}${slot}; do [ -e \"\$b\" ] && { echo \"\$b\"; break; }; done" | head -1)
		[ -n "$blk" ] || need "block device $part"
		expected=$(run "blockdev --getsize64 '$blk'" | grep -E '^[0-9]+$' | head -1 || true)
		[ -n "$expected" ] && [ "$expected" -gt 0 ] || need "size of $blk"
		dst="$OUT/parts/$part.img"
		"${A[@]}" exec-out "su -c 'cat \"$blk\" 2>/dev/null'" > "$dst.tmp"
		actual=$(stat -c '%s' "$dst.tmp")
		[ "$actual" -eq "$expected" ] || { rm -f "$dst.tmp"; die "$part size mismatch ($actual != $expected)"; }
		mv -f "$dst.tmp" "$dst"
		chmod 600 "$dst"
		echo "  $part ($((actual >> 10)) KB) -> $dst"
	done

	echo "pull-modem-fw: TFTP /readonly/firmware/image (modem_pr and *.jsn)"
	local tmp_ro
	tmp_ro=$(mktemp -d)
	"${A[@]}" exec-out "su -c 'cd /vendor/firmware_mnt/image && tar -cf - modem_pr \$(ls -1 *.jsn sdx55m/*.jsn 2>/dev/null) 2>/dev/null'" | tar --no-same-permissions -C "$tmp_ro" -xf -
	chmod -R u+rwX "$tmp_ro"
	rm -rf "$OUT/mdm"
	mkdir -p "$OUT/mdm"
	python3 - "$tmp_ro" "$OUT/mdm" <<'EOF'
import os, shutil, sys
src_root, dst_root = sys.argv[1], sys.argv[2]
TFTP_RO_DIRECT = 80
direct = hashed = 0
for top, _, files in os.walk(src_root):
    for f in sorted(files):
        sp = os.path.join(top, f)
        rel = os.path.relpath(sp, src_root).replace(os.sep, '/').lower()
        if len(rel) <= TFTP_RO_DIRECT:
            dp = os.path.join(dst_root, rel)
            direct += 1
        else:
            h = 2166136261
            for b in rel.encode('utf-8'):
                h = ((h ^ b) * 16777619) & 0xffffffff
            dp = os.path.join(dst_root, 'h', f'{h:08x}')
            hashed += 1
        os.makedirs(os.path.dirname(dp), exist_ok=True)
        shutil.copyfile(sp, dp)
        os.chmod(dp, 0o600)
print(f'  staged {direct + hashed} TFTP /readonly/ files ({direct} direct, {hashed} FNV-1a hashed) -> {dst_root}')
EOF
	rm -rf "$tmp_ro"

	cp -f "$RN/tools/sdx55m-sahara.txt" "$OUT/sahara.txt"
	chmod 600 "$OUT/sahara.txt"
	echo "pull-modem-fw: done -> $OUT ($(du -sh "$OUT" | cut -f1)). Keep it private; never commit."
}

unpack_baseband() {
	local IPSW=${1:?usage: pull-modem-fw.sh unpack-baseband IPSW [OUT_DIR]}
	local OUT=${2:-$RN/firmware/$BOARD/modem}
	[ -f "$IPSW" ] || die "no IPSW at $IPSW"
	command -v unzip >/dev/null 2>&1 || die "unzip is needed to read the IPSW"
	local tmp bbfw plist
	tmp=$(mktemp -d)
	bbfw=$(unzip -Z1 "$IPSW" 'Firmware/Mav20-*.bbfw' 2>/dev/null | head -1 || true)
	plist=$(unzip -Z1 "$IPSW" 'Firmware/Mav20-*.plist' 2>/dev/null | head -1 || true)
	[ -n "$bbfw" ] || { rm -rf "$tmp"; die "no Firmware/Mav20-*.bbfw in $IPSW (e.g. iPhone13,2_27.2_24B119_Restore.ipsw)"; }
	unzip -p "$IPSW" "$bbfw" > "$tmp/Mav20.bbfw"
	[ -z "$plist" ] || unzip -p "$IPSW" "$plist" > "$tmp/Mav20.plist"
	mkdir -p "$OUT/baseband/Mav20"
	python3 - "$tmp" "$OUT/baseband/Mav20" <<'EOF'
import os, shutil, sys, zipfile
tmp, dst = sys.argv[1], sys.argv[2]
z = zipfile.ZipFile(os.path.join(tmp, 'Mav20.bbfw'))
z.extractall(dst)
plist = os.path.join(tmp, 'Mav20.plist')
if os.path.isfile(plist) and not os.path.isfile(os.path.join(dst, 'Info.plist')):
    shutil.copy2(plist, os.path.join(dst, 'Info.plist'))
print(f'  unpacked {len(z.namelist())} Mav20 images -> {dst}')
EOF
	local f
	for f in "$OUT/baseband/Mav20"/*; do [ -f "$f" ] && chmod 600 "$f"; done
	[ -f "$OUT/baseband/Mav20/Info.plist" ] || { rm -rf "$tmp"; die "Mav20 has no Info.plist after unpack"; }
	ls "$OUT/baseband/Mav20"/*.mbn >/dev/null 2>&1 || { rm -rf "$tmp"; die "Mav20 has no .mbn images after unpack"; }
	rm -rf "$tmp"
	echo "pull-modem-fw: Mav20 baseband firmware -> $OUT/baseband/Mav20"
}

case "$ACTION" in
pull) pull_android "$OUT_ARG" ;;
unpack-baseband) unpack_baseband "$OUT_ARG" "${3:-}" ;;
*)
	sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'
	exit 2
	;;
esac
