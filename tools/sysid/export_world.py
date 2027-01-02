"""Export only D56 v3/v4 forward dynamics from a trusted training checkpoint."""
import argparse
from pathlib import Path

import numpy as np
import torch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    part = torch.load(args.checkpoint, map_location="cpu", weights_only=False)["world_model"]
    if part["version"] not in (3, 4):
        parser.error("Expected a D56 v3/v4 checkpoint")
    selected = {k: v.detach().numpy() for k, v in part["model"].items()
                if k.startswith("dynamics.") or k in ("amin", "amax", "center", "radius", "scale")}
    np.savez_compressed(args.output, version=part["version"], names=part["names"], **selected)


if __name__ == "__main__":
    main()
