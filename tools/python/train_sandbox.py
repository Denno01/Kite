"""Train the sandbox-only segmentation baseline from offline paired Raylib renders."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn


def patches(directory, rng):
    for manifest in sorted(directory.glob("*.jsonl")):
        for line in manifest.read_text().splitlines():
            record = json.loads(line)
            stem = directory / record["name"]
            rgb = cv2.imread(str(stem) + ".png")[:, :, ::-1]
            bg = cv2.imread(str(stem) + "-bg.png")[:, :, ::-1]
            if rgb.shape[:2] != (360, 640):
                rgb = cv2.resize(rgb, (640, 360))
                bg = cv2.resize(bg, (640, 360))
            foreground = (rgb != bg).any(axis=2)
            height, width = foreground.shape
            mask = np.zeros_like(foreground, dtype=np.uint8)
            mask[foreground] = 255  # ignore unlabelled silhouettes
            centres = [(rng.integers(width), rng.integers(height))]
            # Include edges, roofs and distant objects in the background samples.
            rows, cols = np.nonzero(cv2.Canny(bg, 40, 80))
            if len(rows):
                for idx in rng.integers(len(rows), size=3):
                    centres.append((cols[idx], rows[idx]))
            for label in record["labels"]:
                box = label["Box"]
                if box["Class"] not in (0, 1):
                    continue
                x, y = (box["X"] + 1) * width / 2, (box["Y"] + 1) * height / 2
                w, h = box["HalfWidth"] * width / 2, box["HalfHeight"] * height / 2
                area = np.s_[max(0, int(y-h)-1):int(y+h)+2, max(0, int(x-w)-1):int(x+w)+2]
                mask[area][foreground[area]] = box["Class"] + 1
                for _ in range(3):
                    centres.append((x + w * rng.uniform(-1, 1), y + h * rng.uniform(-1, 1)))
            for x, y in centres:
                i = int(np.clip(y - 24, 0, height - 48))
                j = int(np.clip(x - 24, 0, width - 48))
                yield rgb[i:i+48, j:j+48].copy(), mask[i:i+48, j:j+48].copy()


def train(args):
    torch.manual_seed(7)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    images, masks = zip(*patches(args.dataset, np.random.default_rng(7)))
    pixels = torch.tensor(np.stack(images), device=device).permute(0, 3, 1, 2).float() / 255
    target = torch.tensor(np.stack(masks), device=device).long()
    model = nn.Sequential(
        nn.Conv2d(3, 16, 1), nn.ReLU(),
        nn.Conv2d(16, 16, 3, padding=1), nn.ReLU(),
        nn.Conv2d(16, 16, 3, padding=1), nn.ReLU(),
        nn.Conv2d(16, 3, 1),
    ).to(device)
    if args.resume:
        model.load_state_dict(torch.load(args.resume, weights_only=True, map_location=device))
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.003)
    criterion = nn.CrossEntropyLoss(weight=torch.tensor([1., 3., 1.], device=device), ignore_index=255)
    for step in range(args.steps):
        ids = torch.randint(len(target), (48,), device=device)
        # Match the renderer's black/white exposure overlays.
        shift = torch.rand(48, 1, 1, 1, device=device) * 0.8 - 0.4
        batch = pixels[ids] * (1 - shift.abs()) + shift.relu()
        loss = criterion(model(batch), target[ids])
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        if step % 250 == 0:
            print(step, float(loss.detach()))
    args.output.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), args.output / "sandbox.pt")
    model = nn.Sequential(model.cpu().eval(), nn.Softmax(dim=1))
    torch.onnx.export(model, torch.zeros(1, 3, 360, 640), args.output / "sandbox.onnx",
                      input_names=["pixel_values"], output_names=["probabilities"], opset_version=17, dynamo=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--output", type=Path, default=Path("models"))
    parser.add_argument("--steps", type=int, default=1500)
    train(parser.parse_args())
