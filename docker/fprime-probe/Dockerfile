# Probe image: can F Prime build + Basilisk run together in Linux (arm64)?
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential git python3.12 python3.12-venv python3-pip ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*
RUN python3.12 -m venv /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN pip install --no-cache-dir fprime-bootstrap==1.6.0 bsk==2.12.2
WORKDIR /work
RUN printf 'FpTest\nFpTest\n\n\n' | fprime-bootstrap project --no-venv
WORKDIR /work/FpTest
RUN pip install --no-cache-dir -r lib/fprime/requirements.txt
