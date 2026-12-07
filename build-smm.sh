#!/usr/bin/env bash
# Build only the firmware. No Linux source, disk installer or flash operation.
set -Eeuo pipefail
if [[ ${1:-} == --help ]]; then
    printf '%s\n' 'Usage: ./build-smm.sh [jobs]' \
        'Build on x86_64 Linux; default jobs=2.' \
        'Fetch fixed firmware dependencies and build build/coreboot.rom.' \
        'No OS is built and no hardware is written.'
    exit 0
fi
[[ $# -le 1 ]] || { printf 'Usage: ./build-smm.sh [jobs]\n' >&2; exit 1; }
jobs=${1:-2}
[[ $jobs =~ ^[1-9][0-9]*$ ]] && (( jobs <= 64 )) || {
    printf 'ERROR: jobs must be 1..64.\n' >&2; exit 1;
}
[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || {
    printf 'ERROR: build on x86_64 Linux, not directly on Apple Silicon/macOS.\n' >&2; exit 1;
}
[[ $(id -u) != 0 ]] || { printf 'ERROR: do not build as root.\n' >&2; exit 1; }
cd -- "$(dirname -- "$0")"
# Never report an unrelated parent repository as this source export's origin.
export GIT_CEILING_DIRECTORIES="$(dirname -- "$PWD")"
for command in git make cc python3 sha256sum convert; do
    command -v "$command" >/dev/null || { printf 'ERROR: missing %s\n' "$command" >&2; exit 1; }
done

fetch() {
    local path=$1 url=$2 revision=$3 actual
    actual=''
    if [[ -e $path/.git ]]; then
        actual=$(git -C "$path" rev-parse --verify HEAD 2>/dev/null || true)
        [[ -z $actual || $actual == "$revision" ]] || {
            printf 'ERROR: %s contains a different revision; refusing to overwrite it.\n' "$path" >&2; exit 1;
        }
    else
        [[ ! -d $path || -z $(ls -A -- "$path") ]] || {
            printf 'ERROR: dependency destination is not empty: %s\n' "$path" >&2; exit 1;
        }
        mkdir -p -- "$path"
        git -C "$path" init -q
        git -C "$path" remote add origin "$url"
    fi
    if [[ $actual != "$revision" ]]; then
        git -C "$path" fetch --depth 1 origin "$revision"
        git -C "$path" checkout --detach "$revision"
    fi
}

fetch 3rdparty/fsp https://review.coreboot.org/fsp.git 7cb9638a8d2233017fcc37e446bc8656bb27e92e
fetch 3rdparty/blobs https://review.coreboot.org/blobs.git 6f42f0f39b9ec4499c7e41a6d086f7b455823aa6
fetch 3rdparty/intel-microcode https://review.coreboot.org/intel-microcode.git 98f8d817ca3d560c48ae988bd805d1b53b48a631
fetch 3rdparty/vboot https://review.coreboot.org/vboot.git 5c360ef458b0a013d8a6d47724bb0fffb5accbcf
fetch 3rdparty/libgfxinit https://review.coreboot.org/libgfxinit.git 6d971afd9b82fa79698f11f1f664db7347928d24
fetch 3rdparty/libhwbase https://review.coreboot.org/libhwbase.git 5bd7c1101c0b8610949e0172b0e1a0072fd03638
fetch payloads/external/edk2/workspace/mrchromebox https://github.com/mrchromebox/edk2.git ac7f573852a6e17de85c76070ded2ddd6705291d
git -C payloads/external/edk2/workspace/mrchromebox submodule update --init --checkout --recursive --jobs "$jobs"

if [[ ! -f .config ]]; then
    cp configs/cwwk_n100_smm.config .config
fi
export CMAKE_BUILD_PARALLEL_LEVEL=$jobs OMP_NUM_THREADS=$jobs
# This is a self-contained source export, not an upstream Git checkout.
# Disable automatic parent-repository submodule handling; dependencies above
# are independently pinned and work after uploading this as a new repository.
make GIT= KERNELVERSION=26.06-n100-smm-source olddefconfig
grep -q '^CONFIG_BOARD_CWWK_CW_ADLNTB_1C2L_V3=y$' .config || {
    printf 'ERROR: .config is not for the supported CWWK board.\n' >&2; exit 1;
}
if [[ ! -x util/crossgcc/xgcc/bin/i386-elf-gcc ]]; then
    make GIT= crossgcc-i386 CPUS="$jobs"
fi
make GIT= KERNELVERSION=26.06-n100-smm-source -j"$jobs"
[[ $(stat -c %s build/coreboot.rom) == 16777216 ]] || {
    printf 'ERROR: unexpected ROM size.\n' >&2; exit 1;
}
sha256sum build/coreboot.rom
printf '\nFirmware built: build/coreboot.rom\nNo target was contacted or flashed.\n'
