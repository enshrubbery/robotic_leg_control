# Robot legs exported from SOLIDWORKS

Source: the saved Legs_prototype_324.SLDASM assembly. Zero joint positions
reproduce its saved pose. This export includes 69 component instances with
geometry and two AK70-10 hip-pitch motor housings. The thigh and calf meshes
use the simplified truss exports from new_parts.zip at the assembly placements.
The two meshless virtual
parts are omitted. The four rod subassemblies each include the CAD's
324 mm shaft and both fittings, with 350 mm between mate centers.

- robot_legs.urdf uses ROS package mesh paths.
- robot_legs_relative_paths.urdf uses paths relative to the URDF.
- robot_legs.xml is the fixed-base MuJoCo model with four closed rod linkages.
- preview.png shows the exported starting pose.
- cad_transforms.json and cad_mates.json store the SOLIDWORKS data used by
  generate_urdf.py. Run generate_mjcf.py after regenerating the URDF.

URDF uses a link tree, so one end of each rod is represented separately in
loop_closures.json. The MuJoCo model constrains both ends. Joint limits and
mass assumptions are carried over from the previous model and should be
verified for hardware use. Small rigidly mounted parts are grouped into
their parent links. Rod end spin about the pin is represented by the
existing spherical-joint approximation.
