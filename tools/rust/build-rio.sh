#!/usr/bin/env bash
# Build only. No connection to the robot.
set -euo pipefail
cd "$(dirname "$0")/../.."
target=armv7-unknown-linux-gnueabi
root="$PWD/target/rio"
wpi="${WPILIB_HOME:-$HOME/wpilib/2026}"
prefix="$wpi/roborio/bin/arm-frc2025-linux-gnueabi"
maven="$wpi/maven/edu/wpi/first"
ctre="${GRADLE_USER_HOME:-$HOME/.gradle}/caches/modules-2/files-2.1/com.ctre.phoenix6"
export CXX_armv7_unknown_linux_gnueabi="$prefix-g++"
export AR_armv7_unknown_linux_gnueabi="$prefix-ar"
export CARGO_TARGET_ARMV7_UNKNOWN_LINUX_GNUEABI_LINKER="$prefix-gcc"

# A local official Rust installation avoids mixing Homebrew and upstream metadata.
if [[ -x "$root/toolchain/bin/rustc" ]]; then
    export RUSTC="$root/toolchain/bin/rustc"
fi
sdk="$root/sdk-rio-2026.2.1-26.3.0-2026.1.2"
export WPILIB_INCLUDE_DIR="$sdk/include"
export PHOENIX_INCLUDE_DIR="$sdk/include"
export WPILIB_ROBORIO_LIB_DIR="$sdk/linux/athena/shared"
export PHOENIX_ROBORIO_LIB_DIR="$WPILIB_ROBORIO_LIB_DIR"
if [[ ! -f "$sdk/.ready" ]]; then
    mkdir -p "$sdk/include"
    for archive in "$maven"/{hal,ntcore,wpinet,wpiutil,wpimath,wpilibc}/*-cpp/2026.2.1/*-{headers,linuxathena}.zip \
        "$maven"/ni-libraries/{chipobject,netcomm,visa,runtime}/2026.1.2/*-linuxathena.zip \
        "$ctre"/{tools,wpiapi-cpp}/26.3.0/*/*-{headers,linuxathena}.zip; do
        dest="$sdk"
        if [[ "$archive" == *-headers.zip ]]; then dest="$sdk/include"; fi
        unzip -oq "$archive" -d "$dest"
    done
    (
        cd "$WPILIB_ROBORIO_LIB_DIR"
        ln -sf libFRC_NetworkCommunication.so.26.0.0 libFRC_NetworkCommunication.so.26
        ln -sf libRoboRIO_FRC_ChipObject.so.26.0.0 libRoboRIO_FRC_ChipObject.so.26
        ln -sf libvisa.so.23.3.0 libvisa.so
        ln -sf libembcanshim.so libnirio_emb_can.so.23
        ln -sf libfpgalvshim.so libNiFpgaLv.so.13
    )
    touch "$sdk/.ready"
fi
flags=(-C "link-arg=-Wl,-rpath-link,$WPILIB_ROBORIO_LIB_DIR")
export CARGO_ENCODED_RUSTFLAGS
CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; echo "${flags[*]}")
cargo build --locked --release --target "$target" -p robot --features roborio "$@"
