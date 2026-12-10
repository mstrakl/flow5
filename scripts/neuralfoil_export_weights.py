#!/usr/bin/env python3
"""Generate flow5-lib/objects2d/analysis2d/neuralfoil_weights.cpp from NeuralFoil's weight files.

NeuralFoil (Peter Sharpe, MIT licence, https://github.com/peterdsharpe/NeuralFoil) ships its networks as
numpy .npz files: nn-<size>.npz with keys 'net.<i>.weight' (n_out x n_in) and 'net.<i>.bias' (n_out),
float32, and scaled_input_distribution.npz (mean and inverse covariance of the 25 scaled inputs).
This script writes them as constant float arrays; the float32 values are printed with 9 significant
digits, which round-trips float32 exactly. The licence text is copied verbatim into the generated file.

Run on untrusted downloads with `python3 -I`; the .npz files are read without pickle.

Example:
  python3 -I scripts/neuralfoil_export_weights.py --npz-dir <neuralfoil>/neuralfoil/nn_weights_and_biases \
      --license <neuralfoil>/LICENSE.txt --model medium --out flow5-lib/objects2d/analysis2d/neuralfoil_weights.cpp

Exit codes: 0 ok, 2 input error.
"""
import argparse
import hashlib
import sys
from pathlib import Path

import numpy as np

EXIT_INPUT_ERROR = 2
N_INPUTS = 25    # NeuralFoil v0.3: 8+8 CST weights, LE weight, TE thickness, 3 alpha terms, ln Re, Ncrit, 2 xtr
N_OUTPUTS = 198  # confidence, CL, CD, CM, Top_Xtr, Bot_Xtr, 6 x 32 boundary layer values
VALUES_PER_LINE = 8


def literal(v):
    """One float32 value as a C++ float literal, 9 significant digits (exact float32 round trip)."""
    s = f"{float(v):.9g}"
    if not any(c in s for c in ".en"):
        s += ".0"  # "1f" is not a valid C++ literal
    return s + "f"


def fmt(values):
    """float32 values as C++ float literals, VALUES_PER_LINE per line."""
    out = []
    for i in range(0, len(values), VALUES_PER_LINE):
        out.append("    " + ", ".join(literal(v) for v in values[i:i + VALUES_PER_LINE]) + ",")
    return "\n".join(out)


def load_layers(npz_path):
    """Return the list of (weight, bias) in evaluation order; raises ValueError on an unexpected format."""
    z = np.load(npz_path, allow_pickle=False)
    try:
        indices = sorted({int(k.split(".")[1]) for k in z.files})
    except (ValueError, IndexError) as exc:
        raise ValueError(f"{npz_path}: unexpected keys {z.files}") from exc
    layers = []
    n_in = N_INPUTS
    for i in indices:
        w, b = z[f"net.{i}.weight"], z[f"net.{i}.bias"]
        if w.dtype != np.float32 or b.dtype != np.float32:
            raise ValueError(f"{npz_path}: layer {i} is {w.dtype}, expected float32")
        if w.ndim != 2 or w.shape[1] != n_in or b.shape != (w.shape[0],):
            raise ValueError(f"{npz_path}: layer {i} shapes {w.shape}, {b.shape} do not chain from {n_in} inputs")
        if not (np.all(np.isfinite(w)) and np.all(np.isfinite(b))):
            raise ValueError(f"{npz_path}: layer {i} has NaN/inf")
        layers.append((w, b))
        n_in = w.shape[0]
    if n_in != N_OUTPUTS:
        raise ValueError(f"{npz_path}: last layer has {n_in} outputs, expected {N_OUTPUTS}")
    return layers


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--npz-dir", required=True, type=Path)
    ap.add_argument("--license", required=True, type=Path, help="NeuralFoil LICENSE.txt, copied into the output")
    ap.add_argument("--model", default="medium")
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()

    try:
        npz = args.npz_dir / f"nn-{args.model}.npz"
        layers = load_layers(npz)
        dist = np.load(args.npz_dir / "scaled_input_distribution.npz", allow_pickle=False)
        mean, inv_cov = dist["mean_inputs_scaled"], dist["inv_cov_inputs_scaled"]
        if mean.shape != (N_INPUTS,) or inv_cov.shape != (N_INPUTS, N_INPUTS):
            raise ValueError(f"input distribution shapes {mean.shape}, {inv_cov.shape}")
        licence = args.license.read_text()
        if "MIT License" not in licence or "Peter Sharpe" not in licence:
            raise ValueError(f"{args.license}: not the expected MIT licence of NeuralFoil")
    except (OSError, KeyError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return EXIT_INPUT_ERROR

    sha = hashlib.sha256(npz.read_bytes()).hexdigest()
    n_params = sum(w.size + b.size for w, b in layers)
    lic = "\n".join((" * " + line).rstrip() for line in licence.strip().splitlines())

    src = []
    src.append(f"""/*
 * GENERATED FILE - do not edit. Generator: scripts/neuralfoil_export_weights.py
 *
 * Neural network weights of NeuralFoil, model "{args.model}" ({len(layers)} layers, {n_params} parameters),
 * from nn-{args.model}.npz (sha256 {sha}) and scaled_input_distribution.npz,
 * https://github.com/peterdsharpe/NeuralFoil (v0.3.x), converted from float32 without change.
 * The weights are covered by the NeuralFoil licence:
 *
{lic}
 */

#include "neuralfoil_model.h"

namespace neuralfoil::model
{{
""")
    for i, (w, b) in enumerate(layers):
        src.append(f"static constexpr float W{i}[{w.size}] = {{\n{fmt(w.reshape(-1))}\n}};\n")
        src.append(f"static constexpr float B{i}[{b.size}] = {{\n{fmt(b)}\n}};\n")
    src.append(f"static constexpr Layer LAYERS[{len(layers)}] = {{\n")
    for i, (w, _) in enumerate(layers):
        src.append(f"    {{{w.shape[0]}, {w.shape[1]}, W{i}, B{i}}},\n")
    src.append("};\n\n")
    src.append(f"static constexpr float MEAN[{N_INPUTS}] = {{\n{fmt(mean)}\n}};\n")
    src.append(f"static constexpr float INVCOV[{N_INPUTS*N_INPUTS}] = {{\n{fmt(inv_cov.reshape(-1))}\n}};\n\n")
    src.append(f"""char const *modelName() {{return "{args.model}";}}
int nLayers() {{return {len(layers)};}}
Layer const &layer(int i) {{return LAYERS[i];}}
float const *meanInputsScaled() {{return MEAN;}}
float const *invCovInputsScaled() {{return INVCOV;}}

}} // namespace neuralfoil::model
""")
    args.out.write_text("".join(src))
    print(f"wrote {args.out}: model {args.model}, {len(layers)} layers, {n_params} parameters")
    return 0


if __name__ == "__main__":
    sys.exit(main())
