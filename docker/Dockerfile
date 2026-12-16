# Build and test environment for Robo-Sim. Nothing is installed on the host:
# the compilers, libraries and cargo cache all live in Docker.
# Ubuntu 22.04 keeps the glibc requirement low, so the Linux programs run on
# most current distributions (and on Jetson / Raspberry Pi images).
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    RUSTUP_HOME=/opt/rust \
    CARGO_HOME=/opt/cargo \
    PATH=/opt/cargo/bin:$PATH

# mingw: cross-compiles the Windows .exe.
# mesa + xvfb: software Vulkan and a virtual screen, to test the app headless.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential git curl ca-certificates pkg-config \
        libwayland-dev libxkbcommon-dev libxkbcommon-x11-0 \
        libx11-dev libxcursor1 libxi6 libxrandr2 libx11-xcb1 \
        g++-mingw-w64-x86-64-posix \
        mesa-vulkan-drivers xvfb xauth \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL https://sh.rustup.rs | sh -s -- -y --profile minimal \
        --default-toolchain 1.100.1 --component clippy,rustfmt \
        --target x86_64-pc-windows-gnu \
    && chmod -R a+rwX /opt/cargo /opt/rust

WORKDIR /work
