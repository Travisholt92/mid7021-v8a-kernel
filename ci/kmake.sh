#!/bin/bash
# Run make with the one recipe that is known to give a booting kernel.
# CI and local builds both use this script, so the recipe cannot drift apart.
#
#   CLANG_DIR=<clang-r416183b1> BINUTILS_DIR=<aarch64-linux-android-4.9> \
#       ci/kmake.sh <kernel source> <output dir> [make arguments]
#
# Do not change CROSS_COMPILE to aarch64-linux-android-. The kernel Makefile
# passes that prefix to clang as --target. With the Android target the build
# succeeds, but every stack-protected function reads its canary from the user
# thread register (TPIDR_EL0) and the kernel dies before it can print anything.
# ci/check-build.py looks for exactly that.
set -euo pipefail

if [ $# -lt 2 ]; then
	sed -n '2,6s/^# \{0,1\}//p' "$0" >&2
	exit 2
fi
: "${CLANG_DIR:?set CLANG_DIR to the clang-r416183b1 folder}"
: "${BINUTILS_DIR:?set BINUTILS_DIR to the aarch64-linux-android-4.9 folder}"

src=$(realpath "$1")
out=$(realpath -m "$2")
clang_dir=$(realpath "$CLANG_DIR")
binutils_dir=$(realpath "$BINUTILS_DIR")
shift 2

# The Makefile searches for $(CROSS_COMPILE)elfedit and uses its folder as the
# tool prefix. Give the Android binutils the names it expects.
shim=$out/.toolchain-shim
mkdir -p "$shim"
for tool in ar as elfedit ld nm objcopy ranlib strip; do
	real=$binutils_dir/bin/aarch64-linux-android-$tool
	[ -x "$real" ] || { echo "kmake: missing $real" >&2; exit 1; }
	ln -sfn "$real" "$shim/aarch64-linux-gnu-$tool"
done
export PATH="$clang_dir/bin:$shim:$PATH"

version=$("$clang_dir/bin/clang" --version)
case $version in
*r416183b1*) ;;
*)
	echo "kmake: expected clang r416183b1, found: ${version%%$'\n'*}" >&2
	exit 1
	;;
esac

exec make -C "$src" O="$out" ARCH=arm64 LLVM=1 \
	CROSS_COMPILE=aarch64-linux-gnu- "$@"
