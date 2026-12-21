# ==========================================
# Stage 1: Development & Build Environment
# ==========================================
FROM ubuntu:22.04 AS dev

ENV DEBIAN_FRONTEND=noninteractive

# Install core C++17 build tools, linters, and scientific libraries
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    git \
    gdb \
    clang-format \
    clang-tidy \
    clangd \
    libeigen3-dev \
    libgtest-dev \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Create non-root user matching standard Linux UID/GID (avoids host file permission locks)
ARG USERNAME=devuser
ARG USER_UID=1000
ARG USER_GID=$USER_UID
# Also pre-create /workspace owned by devuser (WORKDIR alone would make it root-owned,
# and the builder stage could not write build/ there).
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME -s /bin/bash \
    && mkdir -p /workspace && chown $USERNAME:$USERNAME /workspace

USER $USERNAME
WORKDIR /workspace

# ==========================================
# Stage 2: Production Builder (Compiles Binary)
# ==========================================
FROM dev AS builder
# ARG values do not carry across stages, so USERNAME must be re-declared here
# (otherwise --chown expands to ":" and the COPY fails).
ARG USERNAME=devuser
COPY --chown=$USERNAME:$USERNAME . /workspace
RUN cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && cmake --build build

# ==========================================
# Stage 3: Slim Runtime Image (Deployment)
# ==========================================
FROM ubuntu:22.04 AS runtime
RUN apt-get update && apt-get install -y --no-install-recommends \
    libstdc++6 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY --from=builder /workspace/build/ekf_cli /app/ekf_cli
ENTRYPOINT ["/app/ekf_cli"]

