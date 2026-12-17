`metal_with_gripper/`: the visual meshes of the Metal Arm from
[metal-python-ros](https://github.com/makermods-robotics/metal-python-ros/tree/ef4181f1305cbcfc63431d3bcfb96f5fb7f72763/metal_ros2/src/metal_description)
(MIT), simplified to 45% of their triangles. `model.json` places them as the URDF there does: `link` counts from the
base (0), `origin` is three rows of a 3x4 pose in that link, and `slide` is how far a jaw moves when fully open.
