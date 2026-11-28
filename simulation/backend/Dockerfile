# Backend: FastAPI + training stack + the firmware simulator, run with uv (installs the project
# editable so scripts/ and checkpoints/ resolve relative to /app at runtime).
#
# Build context is the REPOSITORY ROOT (see simulation/docker-compose.yml and /.dockerignore):
#   docker build -f simulation/backend/Dockerfile .

# ── Stage 1: compile the real robot firmware (robot/src) into the `bucky_fw` extension ───────
# Same base image as the runtime stage, so the extension matches its Python ABI. The compiler
# toolchain stays in this stage; the runtime image only receives the built module.
FROM python:3.12-slim AS firmware

RUN apt-get update && apt-get install -y --no-install-recommends g++ cmake ninja-build \
    && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir "pybind11==3.1.0"

WORKDIR /src
COPY robot/src robot/src
COPY robot/sim robot/sim
# Only the stdlib-only build helper, not the whole backend (keeps this stage's cache stable).
COPY simulation/backend/bucky/__init__.py simulation/backend/bucky/__init__.py
COPY simulation/backend/bucky/firmware/__init__.py simulation/backend/bucky/firmware/build.py \
     simulation/backend/bucky/firmware/
ENV BUCKY_ROBOT_DIR=/src/robot
RUN cd simulation/backend && python -m bucky.firmware.build -v

# ── Stage 2: runtime ──────────────────────────────────────────────────────────────────────
FROM python:3.12-slim

# uv for fast, locked dependency installs. Pinned on purpose: a floating :latest changes this
# layer on every uv release (~weekly), which invalidates the heavy dependency layer below and
# forces a full torch/SB3 re-download on the next deploy. Bump deliberately.
COPY --from=ghcr.io/astral-sh/uv:0.13.8 /uv /uvx /bin/

WORKDIR /app
ENV UV_LINK_MODE=copy \
    UV_COMPILE_BYTECODE=1 \
    PATH="/app/.venv/bin:$PATH"

# tcmalloc: faster allocator for the allocation-heavy multi-process rollout collection.
# The backend auto-detects and LD_PRELOADs it into trainer subprocesses (see app/jobs.py).
RUN apt-get update && apt-get install -y --no-install-recommends libtcmalloc-minimal4 \
    && rm -rf /var/lib/apt/lists/*

# Dependency layer — cached until pyproject.toml or uv.lock changes.
# Installs the exact versions pinned in uv.lock, with ONE substitution: torch comes from the
# CPU wheel index. The lock resolves torch from PyPI with the full CUDA 13 stack (~2.1 GB of
# nvidia-*/cuda-*/triton wheels): torch is only a transitive dep (via stable-baselines3), so
# the pytorch-cpu [tool.uv.sources] entry doesn't apply. The VPS has no GPU, and local dev
# keeps its CUDA build from the same lock. Everything is pinned, hence --no-deps.
COPY simulation/backend/pyproject.toml simulation/backend/uv.lock ./
RUN --mount=type=cache,target=/root/.cache/uv \
    uv export --frozen --no-dev --no-emit-project --no-hashes --format requirements.txt \
        -o /tmp/requirements.txt \
    && TORCH_VERSION=$(sed -n 's/^torch==\([^ ;]*\).*/\1/p' /tmp/requirements.txt) \
    && test -n "$TORCH_VERSION" \
    && grep -vE '^(torch|triton|nvidia-[^=]*|cuda-[^=]*)==' /tmp/requirements.txt > /tmp/requirements-cpu.txt \
    && uv venv /app/.venv \
    && uv pip install --no-deps -r /tmp/requirements-cpu.txt \
    && uv pip install --no-deps "torch==${TORCH_VERSION}+cpu" \
        --index-url https://download.pytorch.org/whl/cpu \
    && rm /tmp/requirements*.txt

# Firmware for the Lab (bucky.firmware): the sources (program list, test names) plus the
# extension built in stage 1. BUCKY_FW_NO_BUILD: use that build, never compile at runtime
# (this image has no compiler).
COPY robot/src /robot/src
COPY --from=firmware /src/robot/sim/build/h562rg-RelWithDebInfo/bucky_fw*.so \
     /robot/sim/build/h562rg-RelWithDebInfo/
ENV BUCKY_ROBOT_DIR=/robot \
    BUCKY_FW_NO_BUILD=1

# Source layer — only re-runs the cheap project-install step on code changes.
COPY simulation/backend/bucky ./bucky
COPY simulation/backend/app ./app
COPY simulation/backend/scripts ./scripts
# Editable project install only (no `uv sync`: that would re-sync to the lock and pull the
# CUDA torch stack back in). No bytecode pass: the deps were compiled in their cached layer
# above; our own modules compile lazily on first import.
RUN --mount=type=cache,target=/root/.cache/uv \
    UV_COMPILE_BYTECODE=0 uv pip install --no-deps -e .

EXPOSE 8000
CMD ["uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8000"]
