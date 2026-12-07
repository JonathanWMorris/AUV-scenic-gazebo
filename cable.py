"""
Build one static Gazebo cable from the section poses sampled by Scenic.
This was done to improve the speed of the simulation because one bottleneck was
that when Scenic was determining the behaviour of the AUV it had to read all the different
links separetly but now it's combined into one object.
"""

from copy import deepcopy
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from weakref import finalize
from xml.etree import ElementTree as ET

from scenic.core.distributions import distributionFunction


class CableModelFile(os.PathLike):
    """Own the generated SDF for as long as the sampled scene can be simulated."""

    def __init__(self, tree):
        # Keep the directory alive through spawning. __fspath__ lets the Gazebo
        # interface consume this sampled model like any other SDF filename.
        directory = TemporaryDirectory(prefix="auv-cable-")
        finalize(self, directory.cleanup)
        self.path = Path(directory.name) / "cable.sdf"
        tree.write(self.path, encoding="utf-8", xml_declaration=True)

    def __fspath__(self):
        return str(self.path)


@distributionFunction
def cable_model_file(poses) -> CableModelFile:
    tree = ET.parse(Path(__file__).with_name("cable_segment.sdf"))
    model = tree.getroot().find("model")
    model.set("name", "cable")
    link = model.find("link")
    # Clone the template's visual and collision together at each sampled pose.
    # Removing the originals avoids an extra section at the model origin.
    templates = list(link)
    for template in templates:
        link.remove(template)

    for index, (center, yaw) in enumerate(poses, start=1):
        x, y, z = center
        # The cable model is spawned with identity pose in Gazebo. Rotate
        # the capsule from +Z to +X, then align it with Scenic's +Y heading.
        pose = f"{x} {y} {z} 0 {math.pi / 2} {yaw + math.pi / 2}"
        for template in templates:
            shape = deepcopy(template)
            shape.set("name", f"{template.get('name')}_{index}")
            shape.find("pose").text = pose
            link.append(shape)
    return CableModelFile(tree)
