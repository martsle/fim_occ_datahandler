import numpy as np
from numpy.typing import NDArray

from .fim_base_geometry import Geometry

class Solid(Geometry):
    def translate(self, offset: NDArray[np.float64]) -> None:
        return super().translate(offset)


class SweptAreaSolid(Solid):
    pass