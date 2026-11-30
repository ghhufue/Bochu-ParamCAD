"""RGB edge detector shared by Studio and the image evidence benchmark."""

import cv2
import numpy as np

from .contract import Evidence, Request


def thin(mask: np.ndarray, minimum: int = 10) -> np.ndarray:
    mask = cv2.ximgproc.thinning(mask.astype(np.uint8)*255)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    keep = stats[:, cv2.CC_STAT_AREA] >= minimum
    keep[0] = False
    return keep[labels]


def opencv_rgb(request: Request) -> Evidence:
    gray = cv2.cvtColor(request.image, cv2.COLOR_RGB2GRAY)
    filtered = cv2.GaussianBlur(gray, (5, 5), .85)
    edges = cv2.Canny(filtered, 12, 30, L2gradient=True)
    return Evidence({"unclassified": thin(edges != 0)})
