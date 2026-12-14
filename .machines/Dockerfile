# Machine image for CamCraft (Rust workspace, egui UI).
# Mirrors the Linux build needs of .github/workflows/build-linux.yml and the
# runner requirements in .claude/skills/runners/SKILL.md.
FROM machines/base:1

USER root

# Linux build packages (build-linux.yml), plus xvfb and the Mesa software
# drivers for the UI suites that open windows (gate runs them in xvfb-run).
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential pkg-config ca-certificates curl git \
      libwayland-dev libxkbcommon-dev libx11-dev \
      xvfb xauth mesa-vulkan-drivers libgl1-mesa-dri \
 && rm -rf /var/lib/apt/lists/*

# Python plot tools of tools/zone-plots (matplotlib renders, shapely scans).
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-matplotlib python3-shapely \
 && rm -rf /var/lib/apt/lists/*

# GitHub CLI (the swarm skills drive issues and PRs through gh).
RUN curl -fsSL https://cli.github.com/packages/githubcli-archive-keyring.gpg \
      -o /usr/share/keyrings/githubcli-archive-keyring.gpg \
 && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/githubcli-archive-keyring.gpg] https://cli.github.com/packages stable main" \
      > /etc/apt/sources.list.d/github-cli.list \
 && apt-get update && apt-get install -y --no-install-recommends gh \
 && rm -rf /var/lib/apt/lists/*

# Rust toolchain outside $HOME ($HOME is a dangling symlink during the build
# and lives on the workspace volume at run time). Owned by agent so cargo can
# write its registry cache and rustup can add components later.
# Workspace needs rust-version >= 1.95, edition 2024: stable.
ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo \
    PATH=/usr/local/cargo/bin:$PATH
RUN curl -fsSL https://sh.rustup.rs | sh -s -- -y --no-modify-path \
      --profile minimal --default-toolchain stable \
      --component clippy,rustfmt \
 && chown -R agent:agent /usr/local/rustup /usr/local/cargo

# sccache, the compile cache shared by all worktrees. Every cargo call goes
# through it (RUSTC_WRAPPER), not only the gate. >= 0.21 for per-compile
# SCCACHE_BASEDIRS: the wrapper strips each worktree's root from the cache key,
# so a worktree hits what another one built (see .machines/rustc-sccache).
ARG SCCACHE_VERSION=0.21.0
ARG SCCACHE_SHA256=178e37c0b0d48f8f95f72b6ea9e1f2c1327be93822dc98de36d25c851dc65c80
RUN curl -fsSL -o /tmp/sccache.tar.gz "https://github.com/mozilla/sccache/releases/download/v${SCCACHE_VERSION}/sccache-v${SCCACHE_VERSION}-x86_64-unknown-linux-musl.tar.gz" \
 && echo "${SCCACHE_SHA256}  /tmp/sccache.tar.gz" | sha256sum -c - \
 && tar -xzf /tmp/sccache.tar.gz -C /tmp \
 && install -m 0755 "/tmp/sccache-v${SCCACHE_VERSION}-x86_64-unknown-linux-musl/sccache" /usr/local/bin/sccache \
 && rm -rf /tmp/sccache*
COPY rustc-sccache /usr/local/bin/rustc-sccache
RUN chmod 0755 /usr/local/bin/rustc-sccache
# Keep the compile cache on the persistent volume, shared by all worktrees.
# CARGO_INCREMENTAL=0: sccache cannot cache incremental crates, and the gate
# pins 0 anyway (xtask unit_env, #3150), so narrow tests and the gate now
# share one set of units per target dir instead of two.
ENV SCCACHE_DIR=/workspace/.cache/sccache \
    SCCACHE_CACHE_SIZE=60G \
    RUSTC_WRAPPER=/usr/local/bin/rustc-sccache \
    CARGO_INCREMENTAL=0

USER agent
