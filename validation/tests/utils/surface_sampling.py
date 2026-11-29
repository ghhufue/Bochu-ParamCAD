"""Area sampling parameters, position noise, and validation point-cloud I/O."""

from dataclasses import dataclass
import json
import math
import random

DEFAULT_SPACING_MM = .5
DEFAULT_SAMPLING_SEED = 4500


def validate_seed(seed):
    if type(seed) is not int or not 0 <= seed <= 2**32 - 1:
        raise ValueError("Seed must be an unsigned 32-bit integer")


@dataclass(frozen=True)
class SamplingOptions:
    count: int | None = None
    spacing_mm: float | None = None
    density_points_per_mm2: float | None = None
    sampling_seed: int = DEFAULT_SAMPLING_SEED

    def __post_init__(self):
        validate_seed(self.sampling_seed)
        if sum(value is not None for value in (self.count, self.spacing_mm, self.density_points_per_mm2)) > 1:
            raise ValueError("Choose count, spacing_mm, or density_points_per_mm2")
        if self.count is not None and (type(self.count) is not int or self.count <= 0):
            raise ValueError("Point count must be a positive integer")
        for value in (self.spacing_mm, self.density_points_per_mm2):
            if value is not None and (not math.isfinite(value) or value <= 0):
                raise ValueError("Spacing and density must be positive and finite")
        if self.count is None and (not math.isfinite(self.nominal_density) or self.nominal_density <= 0):
            raise ValueError("The requested spacing yields an unsupported density")

    @property
    def nominal_spacing_mm(self):
        if self.count is not None:
            raise ValueError("Fixed-count sampling does not specify a nominal spacing")
        if self.density_points_per_mm2 is not None:
            return 1 / math.sqrt(self.density_points_per_mm2)
        return self.spacing_mm if self.spacing_mm is not None else DEFAULT_SPACING_MM

    @property
    def nominal_density(self):
        if self.density_points_per_mm2 is not None:
            return self.density_points_per_mm2
        inverse = 1 / self.nominal_spacing_mm
        return inverse * inverse

    def count_for_area(self, area_mm2):
        if not math.isfinite(area_mm2) or area_mm2 <= 0:
            raise ValueError("Surface area must be positive and finite")
        if self.count is not None:
            return self.count
        requested = area_mm2 * self.nominal_density
        if not math.isfinite(requested):
            raise ValueError("Requested point count must be finite")
        return max(1, math.ceil(requested))

    def metadata(self, area_mm2, point_count):
        return {
            "unit": "mm",
            "sampling_mode": "fixed_count" if self.count is not None else "uniform_area",
            "sampling_seed": self.sampling_seed,
            "surface_area_mm2": area_mm2,
            "interior_point_count": point_count,
            "nominal_spacing_mm": self.nominal_spacing_mm if self.count is None else None,
            "nominal_density_points_per_mm2": self.nominal_density if self.count is None else None,
            "effective_density_points_per_mm2": point_count / area_mm2,
        }


@dataclass(frozen=True)
class NoiseOptions:
    sigma_mm: float = 0.
    seed: int = DEFAULT_SAMPLING_SEED
    axes: str = "xyz"

    def __post_init__(self):
        validate_seed(self.seed)
        if not math.isfinite(self.sigma_mm) or self.sigma_mm < 0:
            raise ValueError("Position noise sigma must be nonnegative and finite")
        if self.axes not in ("xy", "xyz"):
            raise ValueError("Noise axes must be xy or xyz")

    def offsets(self, generator):
        return tuple(generator.gauss(0, self.sigma_mm) for _ in self.axes)

    def metadata(self):
        return {"noise_model": "gaussian_position", "noise_sigma_mm": self.sigma_mm,
                "noise_seed": self.seed, "noise_axes": self.axes}


def write_cloud_metadata(path, value):
    path.with_suffix(".json").write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                                        encoding="utf-8")


def write_ply(path, positions):
    with path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write(f"ply\nformat ascii 1.0\nelement vertex {len(positions)}\nproperty double x\n"
                     "property double y\nproperty double z\nend_header\n")
        stream.writelines(" ".join(format(value, ".17g") for value in row) + "\n" for row in positions)


def perturb_positions(positions, options):
    generator = random.Random(options.seed)
    for position in positions:
        noisy = list(position)
        for axis, offset in enumerate(options.offsets(generator)):
            noisy[axis] = float(noisy[axis]) + offset
        yield noisy


def add_ply_noise(source, target, options, metadata):
    """Perturb XYZ in an ASCII sample PLY while keeping its normals and row order."""
    if source.resolve() == target.resolve():
        raise ValueError("Noise output must differ from the clean PLY")
    with source.open(encoding="ascii") as original, target.open("w", encoding="ascii") as noisy:
        header = []
        for line in original:
            header.append(line)
            if line.strip() == "end_header":
                break
        if (len(header) < 3 or header[0].strip() != "ply" or header[1].strip() != "format ascii 1.0"
                or header[-1].strip() != "end_header"):
            raise ValueError("Expected an ASCII sample PLY")
        properties = [line.split()[-1] for line in header if line.startswith("property ")]
        if properties[:3] != ["x", "y", "z"]:
            raise ValueError("Expected X, Y and Z as the first three PLY coordinates")
        noisy.writelines(header)
        rows = (line.split() for line in original)
        for row in perturb_positions(rows, options):
            noisy.write(" ".join(value if isinstance(value, str) else format(value, ".17g") for value in row) + "\n")
    write_cloud_metadata(target, {**metadata, **options.metadata()})
