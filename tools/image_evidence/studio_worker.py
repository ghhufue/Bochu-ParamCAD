"""Batch transport for Studio using the public per-image evidence protocol."""

from argparse import ArgumentParser
import sys
from pathlib import Path

if not __package__:
    # The bundled interpreter runs in isolated mode and does not add the
    # script's package root to sys.path.
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.image_evidence.contract import apply_roi, load_request, read_json, save_response
from tools.image_evidence.opencv_rgb import opencv_rgb, thin


def main(batch_path: Path) -> None:
    for entry in read_json(batch_path)["jobs"]:
        request_path = batch_path.parent / entry["request"]
        try:
            request = load_request(request_path)
            result = apply_roi(request, opencv_rgb(request))
            save_response(batch_path.parent / entry["output"], "opencv-rgb", result, request.image.shape[:2])
        except Exception as exc:
            raise RuntimeError(f"{entry['photo']}: {exc}") from exc


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("batch", nargs="?", type=Path)
    parser.add_argument("--check", action="store_true", help="Check that OpenCV can process an edge map")
    args = parser.parse_args()
    if args.check:
        import numpy as np
        thin(np.zeros((16, 16), dtype=bool))
    elif args.batch:
        main(args.batch)
    else:
        parser.error("a batch JSON path is required")
