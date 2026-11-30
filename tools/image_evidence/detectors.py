"""Detector adapters. The two RGB models receive only image and calibration."""

from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from .contract import Evidence, Request, apply_roi
from .geometry import pixel_rays, unit
from .opencv_rgb import opencv_rgb, thin

NAMES = ("opencv-rgb", "dsine", "rindnet", "pidinet", "opencv-rgbd")


def normal_edges(normals: np.ndarray, degrees: float) -> np.ndarray:
    strength = np.zeros(normals.shape[:2], dtype=np.float32)
    for axis in (0, 1):
        f = normals if axis == 0 else normals.transpose(1, 0, 2)
        output = strength if axis == 0 else strength.T
        inner = 1-(f[:-2]*f[2:]).sum(axis=-1)
        np.maximum(output[1:-1], inner, out=output[1:-1])
    return thin(strength > 1-np.cos(np.deg2rad(degrees)))


def face_camera(normals: np.ndarray, rays: np.ndarray) -> np.ndarray:
    normals = unit(np.nan_to_num(normals, nan=0, posinf=0, neginf=0).astype(np.float32))
    normals[(normals*rays).sum(axis=-1) > 0] *= -1
    return normals


def opencv_rgbd(request: Request) -> Evidence:
    if request.depth_mm is None:
        raise ValueError("opencv-rgbd requires measured depth")
    rays = pixel_rays(request.K, request.depth_mm.shape)
    if request.distortion.any():
        K = request.K.copy()
        K[:2, 2] -= .5
        y, x = np.mgrid[:rays.shape[0], :rays.shape[1]]
        rays[..., :2] = cv2.undistortPoints(np.stack((x, y), axis=-1).astype(np.float32),
                                          K, request.distortion).reshape(*rays.shape[:2], 2)
    points = (rays*(request.depth_mm[..., None]*.001)).astype(np.float32)
    plane = cv2.rgbd.RgbdPlane_create(cv2.rgbd.RgbdPlane_RGBD_PLANE_METHOD_DEFAULT, 8, 320, .0008)
    labels, coefficients = plane.apply(points)
    valid = np.isfinite(request.depth_mm)
    regions = [(labels == index) & valid for index in np.unique(labels) if index != 255]
    normals = np.zeros((*labels.shape, 3), dtype=np.float32)
    if coefficients is not None:
        coefficients = coefficients.reshape(-1, 4)
        for index in np.unique(labels):
            if index != 255:
                normals[(labels == index) & valid] = coefficients[index, :3]
    boundary = np.zeros_like(valid)
    for a, b in [(np.s_[:, :-1], np.s_[:, 1:]), (np.s_[:-1, :], np.s_[1:, :])]:
        # Missing depth is not a candidate geometric edge.
        boundary[a] |= valid[a] & valid[b] & (labels[a] != labels[b]) & (labels[a] != 255) & (labels[b] != 255)
    return Evidence({"crease": thin(boundary)}, regions, face_camera(normals, rays))


@contextmanager
def local_model(root: Path):
    sys.path.insert(0, str(root.resolve()))
    try:
        yield
    finally:
        sys.path.pop(0)


def torch_image(torch, rgb, device):
    tensor = torch.from_numpy(rgb.transpose(2, 0, 1).copy()).to(device=device, dtype=torch.float32)[None]/255.
    mean = tensor.new_tensor([.485, .456, .406])[None, :, None, None]
    std = tensor.new_tensor([.229, .224, .225])[None, :, None, None]
    return (tensor-mean)/std


class Dsine:
    def __init__(self, root: Path, checkpoint: Path, device: str):
        import geffnet
        import torch

        self.torch = torch
        self.device = torch.device(device)
        if self.device.type != "cuda":
            raise ValueError("This upstream DSINE model revision requires CUDA")
        with local_model(root):
            from models.dsine.v02 import DSINE_v02

            # The full checkpoint already contains the encoder weights.
            create_model = geffnet.create_model
            settings = SimpleNamespace(NNET_encoder_B=5, NNET_decoder_NF=2048, NNET_decoder_BN=False,
                                       NNET_decoder_down=8, NNET_learned_upsampling=True,
                                       NNET_output_dim=3, NNET_feature_dim=64, NNET_hidden_dim=64,
                                       NRN_prop_ps=5, NRN_num_iter_train=5, NRN_num_iter_test=5,
                                       NRN_ray_relu=True)
            with patch.object(geffnet, "create_model", lambda name, **_: create_model(name, pretrained=False)):
                self.model = DSINE_v02(settings)
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)["model"]
        self.model.load_state_dict({name.removeprefix("module."): value for name, value in state.items()})
        self.model.to(self.device).eval()
        self.model.pixel_coords = self.model.pixel_coords.to(self.device)

    def __call__(self, request: Request) -> Evidence:
        if request.distortion.any():
            raise ValueError("DSINE needs rectified input with updated calibration")
        torch = self.torch
        h, w = request.image.shape[:2]
        if max(h, w) > 1984:
            raise ValueError("DSINE adapter grid supports dimensions up to 1984 pixels")
        x_pad = (-w) % 32
        y_pad = (-h) % 32
        left, top = x_pad//2, y_pad//2
        image = cv2.copyMakeBorder(request.image, top, y_pad-top, left, x_pad-left, cv2.BORDER_CONSTANT)
        tensor = torch_image(torch, image, self.device)
        K = torch.as_tensor(request.K.copy(), dtype=torch.float32, device=self.device)[None]
        # Upstream adds 0.5 when converting from integer-center intrinsics.
        K[:, 0, 2] += left-.5
        K[:, 1, 2] += top-.5
        with torch.inference_mode():
            normals = self.model(tensor, intrins=K, mode="test")[-1][0, :, top:top+h, left:left+w]
            normals = normals.permute(1, 2, 0).cpu().numpy()
        normals = face_camera(normals, pixel_rays(request.K, (h, w)))
        return Evidence({"crease": normal_edges(normals, 20)}, normals=normals)


class RindNet:
    def __init__(self, root: Path, checkpoint: Path, device: str):
        import torch

        self.torch = torch
        self.device = torch.device(device)
        with local_model(root):
            from modeling.rindnet import MyNet

            self.model = MyNet()
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)["state_dict"]
        self.model.load_state_dict({name.removeprefix("module."): value for name, value in state.items()})
        self.model.to(self.device).eval()

    def __call__(self, request: Request) -> Evidence:
        h, w = request.image.shape[:2]
        image = cv2.copyMakeBorder(request.image, 0, (-h) % 32, 0, (-w) % 32, cv2.BORDER_REFLECT_101)
        tensor = torch_image(self.torch, image, self.device)
        with self.torch.inference_mode():
            _, *scores = self.model(tensor)
            maps = {name: thin(score[0, 0, :h, :w].cpu().numpy() >= .40)
                    for name, score in zip(("occlusion", "crease", "reflectance", "illumination"), scores, strict=True)}
        return Evidence(maps)


class PiDiNet:
    def __init__(self, root: Path, checkpoint: Path, device: str):
        import torch

        self.torch = torch
        self.device = torch.device(device)
        with local_model(root):
            from models.pidinet import pidinet

            self.model = pidinet(SimpleNamespace(config="carv4", dil=True, sa=True))
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)["state_dict"]
        self.model.load_state_dict({name.removeprefix("module."): value for name, value in state.items()})
        self.model.to(self.device).eval()

    def __call__(self, request: Request) -> Evidence:
        tensor = torch_image(self.torch, request.image, self.device)
        with self.torch.inference_mode():
            score = self.model(tensor)[-1][0, 0].cpu().numpy()
        return Evidence({"unclassified": thin(score >= .40)})


def create_detector(name: str, root: Path | None = None,
                    checkpoint: Path | None = None, device: str = "cuda"):
    if name == "opencv-rgb":
        detector = opencv_rgb
    elif name == "opencv-rgbd":
        detector = opencv_rgbd
    else:
        if root is None or checkpoint is None:
            raise ValueError(f"{name} requires a local source checkout and full checkpoint")
        detector = {"dsine": Dsine, "rindnet": RindNet, "pidinet": PiDiNet}[name](root, checkpoint, device)
    return lambda request: apply_roi(request, detector(request))
