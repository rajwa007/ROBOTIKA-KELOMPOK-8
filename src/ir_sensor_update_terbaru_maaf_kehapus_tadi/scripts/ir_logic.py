"""Pure helper for converting Gazebo LaserScan intensities to digital IR."""
import math
from typing import Optional, Tuple


def classify_black(intensities, black_intensity_threshold: float) -> Optional[Tuple[int, float]]:
    """Return (0/1, mean intensity), or None if no finite intensity is present.

    Lower retro-reflectivity is treated as black. Example: black collision
    laser_retro=0.1, white floor laser_retro=0.9, threshold=0.25.
    """
    valid = [float(v) for v in intensities if math.isfinite(float(v))]
    if not valid:
        return None
    intensity = sum(valid) / len(valid)
    return (1 if intensity <= black_intensity_threshold else 0, intensity)
