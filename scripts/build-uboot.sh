#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0+
#
# 编译 ZX279128S 二级 U-Boot（GM630 / F673AV9A），支持一次编多块机型。
#
# 产物：
#   <out>/dist/<board>-2nd-uboot-<ver>.uimage   刷写用（mkimage -O linux，0x40008000）
#   <out>/dist/<board>-2nd-uboot-<ver>.bin      裸 bin
#   <out>/dist/md5sum.txt
#
# 例子：
#   scripts/build-uboot.sh                          默认 gm630,f673av9a
#   scripts/build-uboot.sh -b gm630                 只编一块
#   scripts/build-uboot.sh -b gm630,f673av9a -o /workdir -j 8
#   scripts/build-uboot.sh -b all --clean
#   scripts/build-uboot.sh --list                   看有哪些机型
#
set -euo pipefail

usage() {
	cat <<-'EOF'
	编译 ZX279128S 二级 U-Boot（GM630 / F673AV9A），支持多机型。

	选项：
	  -b, --boards LIST  机型，逗号分隔；all = 所有 zx279128s_*_defconfig
	                     默认: gm630,f673av9a
	  -o, --out DIR      输出根目录（默认 out）
	                     DIR/build/<board>/ 放中间产物，DIR/dist/ 放成品
	  -j, --jobs N       并行数（默认 nproc）
	  -c, --clean        先删掉输出根目录
	  -n, --no-deps      跳过依赖安装（CI 里依赖由 workflow 装好）
	      --list         只列出可用机型
	  -h, --help         显示本帮助

	产物命名：<board>-2nd-uboot-<git describe>.uimage / .bin
	分区约束：u-boot 分区 2 MiB（0x200000），超限直接失败。
	EOF
}

cd "$(dirname "$0")/.."

CROSS_COMPILE="${CROSS_COMPILE:-arm-linux-gnueabi-}"
BOARDS="gm630,f673av9a"
OUT="out"
JOBS="$(nproc 2>/dev/null || echo 4)"
DEPS=1
CLEAN=0

# u-boot 分区 0x200000 = 2 MiB
LIMIT=$((2 * 1024 * 1024))
LOAD_ADDR=0x40008000

DEP_PKGS=(
	build-essential
	gcc-arm-linux-gnueabi
	binutils-arm-linux-gnueabi
	libgnutls28-dev
	bison
	flex
	bc
	libssl-dev
	device-tree-compiler
	python3-setuptools
	swig
)

list_boards() {
	ls configs/zx279128s_*_defconfig 2>/dev/null |
		sed -e 's#^configs/zx279128s_##' -e 's#_defconfig$##' |
		grep -v '^$' | sort
}

deps_missing() {
	local p
	for p in "${CROSS_COMPILE}gcc" dtc bison flex python3; do
		command -v "$p" >/dev/null 2>&1 || return 0
	done
	return 1
}

while [ $# -gt 0 ]; do
	case "$1" in
	-b|--boards) BOARDS="$2"; shift 2 ;;
	--boards=*)  BOARDS="${1#--boards=}"; shift ;;
	-b?*)        BOARDS="${1#-b}"; shift ;;
	-o|--out)    OUT="$2"; shift 2 ;;
	--out=*)     OUT="${1#--out=}"; shift ;;
	-o?*)        OUT="${1#-o}"; shift ;;
	-j|--jobs)   JOBS="$2"; shift 2 ;;
	--jobs=*)    JOBS="${1#--jobs=}"; shift ;;
	-j?*)        JOBS="${1#-j}"; shift ;;
	-c|--clean)  CLEAN=1; shift ;;
	-n|--no-deps) DEPS=0; shift ;;
	--list)      list_boards; exit 0 ;;
	-h|--help)   usage; exit 0 ;;
	*) echo "未知参数: $1（--help 看用法）" >&2; exit 1 ;;
	esac
done

[ -f Makefile ] && grep -q '^VERSION' Makefile || {
	echo "错误: 当前目录不像 U-Boot 源码树（$(pwd)）" >&2
	exit 1
}

if [ "$CLEAN" = 1 ]; then
	echo "==> 清理 $OUT"
	rm -rf "$OUT"
fi

if [ "$DEPS" = 1 ] && deps_missing; then
	echo "==> 安装编译依赖（缺工具链或 host 工具）"
	if command -v apt-get >/dev/null 2>&1; then
		if command -v sudo >/dev/null 2>&1; then SUDO=sudo; else SUDO=; fi
		$SUDO apt-get update -qq
		DEBIAN_FRONTEND=noninteractive $SUDO apt-get install -y -qq "${DEP_PKGS[@]}"
	else
		echo "未检测到 apt-get，请手动安装: ${DEP_PKGS[*]}" >&2
		exit 1
	fi
fi

# ---- 解析机型 ----------------------------------------------------------
boards=()
if [ "$BOARDS" = "all" ]; then
	while IFS= read -r b; do boards+=("$b"); done < <(list_boards)
else
	IFS=',' read -r -a raw <<< "$BOARDS"
	for b in "${raw[@]}"; do
		b="$(echo "$b" | tr -d '[:space:]')"
		[ -n "$b" ] && boards+=("$b")
	done
fi

[ "${#boards[@]}" -gt 0 ] || { echo "错误: 没有指定机型" >&2; exit 1; }

for b in "${boards[@]}"; do
	if [ ! -f "configs/zx279128s_${b}_defconfig" ]; then
		echo "错误: 没有 configs/zx279128s_${b}_defconfig" >&2
		echo "可用机型: $(list_boards | tr '\n' ' ')" >&2
		exit 1
	fi
done

# O= 构建要求源码树干净：原地编译留下的 .config / 生成头会让 make 直接拒绝。
# mrproper 只删编译产物，不动源码。
if [ -f .config ] || [ -f u-boot.bin ] || [ -f u-boot.map ] ||
   [ -f include/config/auto.conf ] || [ -d include/generated ]; then
	echo "==> 源码树有原地编译残留，先 make mrproper（只删编译产物）"
	make -s mrproper
fi

VER="$(git describe --tags --always --dirty 2>/dev/null || echo unknown)"
VER="${VER//\//_}"

mkdir -p "$OUT/build" "$OUT/dist"

echo "==> 机型: ${boards[*]}"
echo "==> 版本: $VER"
echo "==> 工具链: ${CROSS_COMPILE}gcc ($("${CROSS_COMPILE}gcc" -dumpmachine 2>/dev/null || echo '?'))"
echo "==> 并行: $JOBS"

# ---- 逐机型编译 --------------------------------------------------------
built=()
for b in "${boards[@]}"; do
	obj="$OUT/build/$b"
	echo
	echo "===== [$b] defconfig ====="
	make -s O="$obj" "zx279128s_${b}_defconfig"
	echo "===== [$b] build ====="
	make -s O="$obj" -j"$JOBS" ARCH=arm CROSS_COMPILE="$CROSS_COMPILE"

	bin="$obj/u-boot.bin"
	mk="$obj/tools/mkimage"
	[ -f "$bin" ] || { echo "错误: 没有生成 $bin" >&2; exit 1; }
	[ -x "$mk" ] || { echo "错误: 没有生成 $mk" >&2; exit 1; }

	name="${b}-2nd-uboot-${VER}"
	img="$OUT/dist/${name}.uimage"
	"$mk" -A arm -O linux -T kernel -C none \
		-a $LOAD_ADDR -e $LOAD_ADDR \
		-n "$(echo "${b} 2nd-stage U-Boot ${VER}" | cut -c1-32)" \
		-d "$bin" "$img" >/dev/null
	cp "$bin" "$OUT/dist/${name}.bin"

	size=$(stat -c%s "$img")
	if [ "$size" -gt "$LIMIT" ]; then
		echo "错误: ${name}.uimage = ${size} 字节，超过 u-boot 分区 2 MiB" >&2
		exit 1
	fi
	built+=("$b|$size|${name}.uimage")
done

(cd "$OUT/dist" && md5sum ./*.uimage ./*.bin > md5sum.txt)

# ---- 汇总 --------------------------------------------------------------
echo
echo "===== 完成 ====="
printf '%-12s %10s  %s\n' "机型" "字节" "文件"
for row in "${built[@]}"; do
	IFS='|' read -r b s f <<< "$row"
	printf '%-12s %10s  %s\n' "$b" "$s" "$f"
done
echo
echo "产物目录: $(cd "$OUT/dist" && pwd)"
cat "$OUT/dist/md5sum.txt"
