"""Run independently from Studio with python -m tools.image_evidence."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2

from .benchmark import evaluate
from .contract import load_request, save_response
from .dataset import MODELS, build_dataset, capture_studio
from .detectors import NAMES, create_detector


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("capture", help="capture benchmark STEP parts using Studio")
    capture.add_argument("--client", type=Path, required=True)
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--cases", nargs="+", choices=MODELS, default=list(MODELS))
    dataset = commands.add_parser("dataset", help="build calibrated inputs and independent reference labels")
    dataset.add_argument("--captures", type=Path, required=True)
    dataset.add_argument("--output", type=Path, required=True)
    dataset.add_argument("--cases", nargs="+", default=["box", "u-channel", "cylinder"])
    detect = commands.add_parser("detect", help="run one detector on a versioned request")
    detect.add_argument("--request", type=Path, required=True)
    benchmark = commands.add_parser("benchmark", help="score a detector on a dataset manifest")
    benchmark.add_argument("--dataset", type=Path, required=True)
    benchmark.add_argument("--tolerance", type=int, default=2)
    benchmark.add_argument("--keep-examples", action="store_true")
    for command in (detect, benchmark):
        command.add_argument("--detector", required=True, choices=NAMES)
        command.add_argument("--output", type=Path, required=True)
        command.add_argument("--model-root", type=Path)
        command.add_argument("--checkpoint", type=Path)
        command.add_argument("--device", default="cuda")
    args = parser.parse_args()
    cv2.setNumThreads(2)
    if args.command == "capture":
        capture_studio(args.client.resolve(strict=True), args.output.resolve(), args.cases)
        return
    if args.command == "dataset":
        build_dataset(args.captures.resolve(), args.output.resolve(), args.cases)
        return
    detector = create_detector(args.detector, args.model_root, args.checkpoint, args.device)
    if args.command == "detect":
        request = load_request(args.request)
        save_response(args.output, args.detector, detector(request), request.image.shape[:2])
    else:
        if args.tolerance < 0:
            parser.error("--tolerance must be nonnegative")
        evaluate(args.dataset, args.output, args.detector, detector, args.tolerance, args.keep_examples)


if __name__ == "__main__":
    main()
