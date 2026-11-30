# Single image for the whole testbed: Basilisk sim + F Prime FSW toolchain.
# Build:  make image        Run:  make shell / make test-all
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential git ca-certificates curl \
      python3.12 python3.12-venv python3.12-dev \
    && rm -rf /var/lib/apt/lists/*

# ---- F Prime framework, pinned to tag + commit -------------------------------
ARG FPRIME_TAG=v4.4.2
ARG FPRIME_SHA=f22ce8f2f2943e641d454e9daa7f129e6c878d32
RUN git clone --depth 1 --branch ${FPRIME_TAG} https://github.com/nasa/fprime /opt/fprime \
 && test "$(git -C /opt/fprime rev-parse HEAD)" = "${FPRIME_SHA}"
# FSW toolchain in its own venv, pinned by F Prime's own requirements file
# (only the build-relevant subset: CMake, Ninja, FPP compiler, fprime-tools, GDS for seqgen)
RUN python3.12 -m venv /opt/fprime-venv \
 && grep -E '^(cmake|ninja|fprime-fpp|fprime-jre|fprime-tools|fprime-gds)==' /opt/fprime/requirements.txt > /tmp/fp-req.txt \
 && /opt/fprime-venv/bin/pip install --no-cache-dir -r /tmp/fp-req.txt

# ---- Simulator Python env, pinned by uv.lock ---------------------------------
RUN python3.12 -m venv /opt/uv && /opt/uv/bin/pip install --no-cache-dir uv==0.9.13
COPY pyproject.toml uv.lock /tmp/proj/
RUN cd /tmp/proj && mkdir -p src/fdirsim && touch src/fdirsim/__init__.py \
 && UV_PROJECT_ENVIRONMENT=/opt/venv /opt/uv/bin/uv sync --frozen --group dev --no-install-project
# Basilisk support data (SPICE kernels, gravity, WMM, MSIS) baked in: runs need no network
RUN /opt/venv/bin/bskLargeData > /dev/null

ENV PATH=/opt/venv/bin:/opt/fprime-venv/bin:$PATH \
    PYTHONPATH=/repo/src \
    PYTHONHASHSEED=0
WORKDIR /repo
