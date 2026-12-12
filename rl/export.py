"""A trained policy as the integer network Styrmodul runs
(firmware/policy/policy.c): Q12 weights, as a flat list for the simulator
and as a C file for the robot.

    uv run python -m rl.export runs/ppo/model.zip -o runs/ppo/policy_net.c

Only the policy is exported (the value network is for training) and only its
mean: on the robot the policy drives deterministically, as when evaluating.
Refuses a model the integer network cannot hold: another shape, weights
outside Q12's range, or a neuron whose sum could overflow int32.
"""
from __future__ import annotations

import argparse
import math

from mazesim import firmware as fw

Q = fw.POLICY_ONE
INT16 = 32767
ACC_LIMIT = 2**31 / Q**2 - 1    # largest |sum| in real units that int32 holds in Q24, with a margin
OBS_MAX = 2.0                   # the observation's bound (rl/env.py NO_WALL)


def layers(model):
    """The policy's three layers as (weights, biases) lists of floats."""
    import torch
    net = model.policy.mlp_extractor.policy_net
    linear = [m for m in net if isinstance(m, torch.nn.Linear)]
    acts = [m for m in net if not isinstance(m, torch.nn.Linear)]
    if not all(isinstance(a, torch.nn.Tanh) for a in acts):
        raise ValueError("the policy must use tanh between its layers")
    linear.append(model.policy.action_net)
    shapes = [tuple(m.weight.shape) for m in linear]
    want = [(fw.POLICY_H1, fw.POLICY_OBS), (fw.POLICY_H2, fw.POLICY_H1), (fw.POLICY_ACT, fw.POLICY_H2)]
    if shapes != want:
        raise ValueError(f"policy layers {shapes}, policy.h takes {want}")
    return [(m.weight.detach().cpu().double().tolist(), m.bias.detach().cpu().double().tolist())
            for m in linear]


def quantise(model) -> list[int]:
    """The weights in Q12, in policy_net_t's order: w1, b1, w2, b2, w3, b3."""
    flat = []
    in_max = OBS_MAX
    for w, b in layers(model):
        for row, bias in zip(w, b, strict=True):
            worst = sum(abs(x) for x in row) * in_max + abs(bias)
            if worst > ACC_LIMIT:
                raise ValueError(f"a neuron's sum can reach {worst:.0f}, int32 holds {ACC_LIMIT:.0f}")
        for v in [x for row in w for x in row] + list(b):
            q = round(v * Q)
            if abs(q) > INT16:
                raise ValueError(f"weight {v:.2f} outside Q12's range")
            flat.append(q)
        in_max = 1.0                                     # after tanh
    assert len(flat) == fw.net_size()
    return flat


def c_source(weights: list[int], source: str = "") -> str:
    """policy_net_t POLICY_NET as C, nested as the struct is."""
    sizes = [(fw.POLICY_H1, fw.POLICY_OBS), (fw.POLICY_H1,), (fw.POLICY_H2, fw.POLICY_H1),
             (fw.POLICY_H2,), (fw.POLICY_ACT, fw.POLICY_H2), (fw.POLICY_ACT,)]
    names = ["w1", "b1", "w2", "b2", "w3", "b3"]
    parts, i = [], 0
    for name, shape in zip(names, sizes, strict=True):
        n = math.prod(shape)
        vals = weights[i:i + n]
        i += n
        if len(shape) == 1:
            body = "{ " + ", ".join(map(str, vals)) + " }"
        else:
            rows = [vals[r * shape[1]:(r + 1) * shape[1]] for r in range(shape[0])]
            body = "{\n" + ",\n".join("        { " + ", ".join(map(str, row)) + " }" for row in rows) + "\n    }"
        parts.append(f"    .{name} = {body}")
    head = ("/* A trained policy for Styrmodul, written by rl/export.py" +
            (f" from {source}" if source else "") + ". Q12. Do not edit. */\n")
    return (head + '#include "policy.h"\n\nconst policy_net_t POLICY_NET POLICY_ROM = {\n' +
            ",\n".join(parts) + "\n};\n")


def write(model, path: str, source: str = ""):
    with open(path, "w") as f:
        f.write(c_source(quantise(model), source))


_cache = {}


def weights(spec: str) -> list[int]:
    """The Q12 weights of a saved model (.zip), loaded once per process."""
    if spec not in _cache:
        from rl.env import load
        _cache[spec] = quantise(load(spec))
    return _cache[spec]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("model", help="a trained model (.zip)")
    ap.add_argument("-o", "--out", required=True, help="the C file to write")
    args = ap.parse_args(argv)
    from rl.env import load
    write(load(args.model), args.out, source=args.model)
    print(f"written to {args.out}")


if __name__ == "__main__":
    main()
