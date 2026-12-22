# Copyright 2026 The RPent Authors. Apache-2.0.
"""Local inference service for a LeRobot LIBERO SmolVLA checkpoint."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import numpy as np

from rpent.utils.rpc import RpcFacade


class SmolVLALiberoFacade(RpcFacade):
    """Serve one LIBERO action prefix given a wrist RGB view and LIBERO state."""

    def __init__(self, checkpoint: Path, vlm_path: Path, device: str) -> None:
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

        config = PreTrainedConfig.from_pretrained(
            checkpoint, local_files_only=True, cli_overrides=[f"--device={device}"]
        )
        self._torch = torch
        self._horizon = config.n_action_steps
        # The full checkpoint owns both VLM and action expert weights.
        config.vlm_model_name = str(vlm_path)
        config.load_vlm_weights = False
        self._policy = SmolVLAPolicy.from_pretrained(
            checkpoint, config=config, local_files_only=True, strict=True
        )
        self._preprocess, self._postprocess = make_pre_post_processors(
            config,
            pretrained_path=str(checkpoint),
            preprocessor_overrides={
                "device_processor": {"device": config.device},
                "tokenizer_processor": {"tokenizer_name": str(vlm_path)},
            },
        )
        super().__init__()
        self._rpc["vla.predict"] = self.predict

    def predict(
        self, obs: dict[str, Any], options: dict[str, Any] | None = None
    ) -> np.ndarray:
        """Return a finite prefix of wrist-only LIBERO OSC actions."""
        del options
        torch = self._torch
        wrist = np.asarray(obs["observation.images.image2"])
        state = np.asarray(obs["observation.state"], dtype=np.float32)
        task = obs["task"]
        if wrist.shape != (256, 256, 3) or wrist.dtype != np.uint8:
            raise ValueError("SmolVLA wrist RGB must be uint8 [256, 256, 3]")
        if state.shape != (8,) or not np.isfinite(state).all():
            raise ValueError("SmolVLA LIBERO state must be finite [8]")
        if not isinstance(task, str) or not task.strip():
            raise ValueError("SmolVLA task must be a non-empty string")
        batch = {
            "observation.state": torch.from_numpy(state),
            "observation.images.image2": torch.from_numpy(wrist)
            .permute(2, 0, 1)
            .float()
            .div_(255),
            "task": task,
        }
        with torch.inference_mode():
            self._policy.reset()
            actions = (
                self._postprocess(
                    self._policy.predict_action_chunk(self._preprocess(batch))
                )
                .cpu()
                .float()
                .numpy()
            )
        if (
            actions.ndim != 3
            or actions.shape[0] != 1
            or actions.shape[1] < self._horizon
            or actions.shape[2] != 7
            or not np.isfinite(actions).all()
        ):
            raise ValueError("SmolVLA LIBERO must return a finite [1, steps, 7] chunk")
        return actions[0, : self._horizon]


def main() -> None:
    """Load local weights and serve over the existing loopback HTTP transport."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--vlm-path", type=Path, required=True)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--parent-watch", action="store_true")
    args = parser.parse_args()
    model = SmolVLALiberoFacade(args.checkpoint, args.vlm_path, args.device)
    model.serve(
        transport="http",
        host="127.0.0.1",
        port=args.port,
        parent_watch=args.parent_watch,
    )


if __name__ == "__main__":
    main()
