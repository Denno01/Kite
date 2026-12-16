"""Train the sandbox-only segmentation baseline from offline paired Raylib renders."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn

PATCH = 96


def network(width=24):
    """Full-resolution probabilities at roughly the cost of a half-resolution network. A person 120 m away is
    only 3 x 9 pixels at 1280x720, so the image cannot be reduced before the first layer."""
    return nn.Sequential(
        nn.Conv2d(3, width, 4, stride=2, padding=1), nn.ReLU(),
        nn.Conv2d(width, width, 3, padding=1), nn.ReLU(),
        nn.Conv2d(width, width, 3, padding=1), nn.ReLU(),
        nn.Conv2d(width, 12, 1), nn.PixelShuffle(2),
    )


def patches(directory, rng):
    """Yields rgb, class mask (255 = ignore) and a per-pixel weight that keeps tiny subjects relevant."""
    for manifest in sorted(directory.glob("*.jsonl")):
        for line in manifest.read_text().splitlines():
            record = json.loads(line)
            stem = directory / record["name"]
            rgb = cv2.imread(str(stem) + ".png")[:, :, ::-1]
            bg = cv2.imread(str(stem) + "-bg.png")[:, :, ::-1]
            foreground = (rgb != bg).any(axis=2)
            height, width = foreground.shape
            mask = np.zeros_like(foreground, dtype=np.uint8)
            mask[foreground] = 255  # ignore unlabelled silhouettes
            weight = np.ones_like(mask)
            centres = [(rng.integers(width), rng.integers(height))]
            # Include edges, roofs and distant objects in the background samples.
            rows, cols = np.nonzero(cv2.Canny(bg, 40, 80))
            if len(rows):
                for idx in rng.integers(len(rows), size=4):
                    centres.append((cols[idx], rows[idx]))
            for label in record["labels"]:
                box = label["Box"]
                if box["Class"] not in (0, 1):
                    continue
                x, y = (box["X"] + 1) * width / 2, (box["Y"] + 1) * height / 2
                w, h = box["HalfWidth"] * width / 2, box["HalfHeight"] * height / 2
                area = np.s_[max(0, int(y-h)-1):int(y+h)+2, max(0, int(x-w)-1):int(x+w)+2]
                inside = foreground[area]
                mask[area][inside] = box["Class"] + 1
                weight[area][inside] = np.clip(400 // max(1, int(inside.sum())), 1, 20)
                for _ in range(3):
                    centres.append((x + w * rng.uniform(-1, 1), y + h * rng.uniform(-1, 1)))
            for x, y in centres:
                # Jitter so that small subjects are not always in the middle of the patch.
                i = int(np.clip(y - PATCH * rng.uniform(.2, .8), 0, height - PATCH))
                j = int(np.clip(x - PATCH * rng.uniform(.2, .8), 0, width - PATCH))
                cut = np.s_[i:i+PATCH, j:j+PATCH]
                yield rgb[cut].copy(), mask[cut].copy(), weight[cut].copy()


def mistakes(directory, model, device, rng):
    """Patches of empty backgrounds where the model sees a subject."""
    for path in sorted(directory.glob("*-bg.png")):
        bg = cv2.imread(str(path))[:, :, ::-1].copy()
        with torch.no_grad():
            image = torch.tensor(bg, device=device).permute(2, 0, 1)[None].float() / 255
            wrong = (model(image).softmax(1)[0, 0] < 0.8).cpu().numpy()
        rows, cols = np.nonzero(wrong)
        if not len(rows):
            continue
        for idx in rng.integers(len(rows), size=min(6, len(rows))):
            i = int(np.clip(rows[idx] - PATCH * rng.uniform(.2, .8), 0, bg.shape[0] - PATCH))
            j = int(np.clip(cols[idx] - PATCH * rng.uniform(.2, .8), 0, bg.shape[1] - PATCH))
            cut = np.s_[i:i+PATCH, j:j+PATCH]
            yield bg[cut].copy(), np.zeros((PATCH, PATCH), np.uint8), np.where(wrong[cut], 5, 1).astype(np.uint8)


def tensors(samples):
    images, masks, weights = zip(*samples)
    return [torch.tensor(np.stack(images)).permute(0, 3, 1, 2), torch.tensor(np.stack(masks)), torch.tensor(np.stack(weights))]


def fit(model, data, steps, device):
    pixels, target, weight = data
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.003)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, steps, eta_min=0.0001)
    criterion = nn.CrossEntropyLoss(ignore_index=255, reduction="none")
    for step in range(steps):
        ids = torch.randint(len(target), (48,))
        # Match the renderer's black/white exposure overlays.
        shift = torch.rand(48, 1, 1, 1, device=device) * 0.8 - 0.4
        batch = pixels[ids].to(device).float() / 255
        batch = batch * (1 - shift.abs()) + shift.relu()
        labels, scale = target[ids].to(device).long(), weight[ids].to(device).float()
        loss = (criterion(model(batch), labels) * scale).sum() / (scale * (labels != 255)).sum()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
        if step % 250 == 0:
            print(step, float(loss.detach()), flush=True)


def train(args):
    torch.manual_seed(7)
    rng = np.random.default_rng(7)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    data = tensors(patches(args.dataset, rng))
    print(len(data[0]), "patches on", device)
    model = network().to(device)
    if args.resume:
        model.load_state_dict(torch.load(args.resume, weights_only=True, map_location=device))
    fit(model, data, args.steps, device)
    for _ in range(args.mining):
        hard = tensors(mistakes(args.dataset, model, device, rng))
        print(len(hard[0]), "patches with false alarms added")
        data = [torch.cat(pair) for pair in zip(data, hard)]
        fit(model, data, args.steps // 2, device)
    args.output.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), args.output / "sandbox.pt")
    model = nn.Sequential(model.cpu().eval(), nn.Softmax(dim=1))
    torch.onnx.export(model, torch.zeros(1, 3, args.height, args.height * 16 // 9), args.output / "sandbox.onnx",
                      input_names=["pixel_values"], output_names=["probabilities"], opset_version=17, dynamo=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--output", type=Path, default=Path("models"))
    parser.add_argument("--steps", type=int, default=6000)
    parser.add_argument("--mining", type=int, default=2, help="extra rounds on the false alarms of the previous one")
    parser.add_argument("--height", type=int, default=720, help="input height of the exported 16:9 model")
    train(parser.parse_args())
