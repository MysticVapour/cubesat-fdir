"""Seed tree: one scenario seed -> independent, *named* random streams.

Streams are keyed by name (hashed into the SeedSequence spawn key), not by
creation order, so adding a new noise source never changes the draws of
existing ones.
"""
from __future__ import annotations

import hashlib

import numpy as np


def _key(name: str) -> tuple[int, ...]:
    h = hashlib.sha256(name.encode()).digest()
    return tuple(int.from_bytes(h[i:i + 4], "little") for i in range(0, 16, 4))


class SeedTree:
    def __init__(self, seed: int):
        self.seed = int(seed)

    def seq(self, name: str) -> np.random.SeedSequence:
        return np.random.SeedSequence(entropy=self.seed, spawn_key=_key(name))

    def rng(self, name: str) -> np.random.Generator:
        return np.random.Generator(np.random.PCG64(self.seq(name)))

    def u32(self, name: str) -> int:
        """A 32-bit seed for C/C++ modules (e.g. Basilisk RNGSeed)."""
        return int(self.seq(name).generate_state(1, dtype=np.uint32)[0])


def draw(spec, rng: np.random.Generator) -> float:
    """Evaluate a fixed number or a schema.Dist."""
    if spec is None or isinstance(spec, (int, float)):
        return spec
    d = spec.dist
    if d == "fixed":
        return float(spec.value)
    if d == "uniform":
        return float(rng.uniform(spec.low, spec.high))
    if d == "exponential":
        return float(rng.exponential(spec.mean))
    if d == "lognormal":
        return float(rng.lognormal(np.log(spec.median), spec.sigma))
    raise ValueError(d)
