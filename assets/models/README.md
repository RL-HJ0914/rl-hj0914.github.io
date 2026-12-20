# Robot meshes

`raibo2.json` holds simplified visual meshes of the Raibo2 quadruped for the animation at the top of the page:
torso, and the hip, thigh, shank and foot of the front-left leg. The other three legs are drawn as mirror images.

They were made from the visual STL files referenced by the robot's URDF: small loose parts removed, then
decimated in Blender from about 310,000 to about 25,000 triangles in total, and stored as 16-bit positions
plus 16-bit triangle indices (base64 inside the JSON; layout described in its `format` field).
Joint offsets and limits used by the animation are in `assets/js/foothold-sim.js`.

If the file is missing, the animation draws the robot from simple shapes instead.
