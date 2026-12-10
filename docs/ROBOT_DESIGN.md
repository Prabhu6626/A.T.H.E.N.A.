# Mechanical design

ATHENA-1 is a free-standing laboratory humanoid with a nominal straight-leg height of 1.704 m, hip spacing of 206 mm and a modeled mass of 55.05 kg. These are design values from the link geometry and inertial declarations. The standing controller bends the knees, reducing height.

![Static assembly and detail views from the repository meshes](media/assembly.png)

The chest carries the ATHENA1 instrument plate, split clavicle covers, machined vent slats and a dorsal electronics enclosure and a split, rear-access battery cassette. The abdomen exposes the lumbar spindle and harnesses. The head packages binocular-style lens housings, an active RGB-D aperture, audio grille, microphone ports and an emissive status strip. Audio ports and LEDs are visual details. The head camera is a single registered RGB-D sensor.

Each limb uses a structural core, a tapered outer cover, a flanged actuator with a bolt circle, external routing and a distal diameter change that exposes the next joint. Shins have a shin guard. Thighs have a separate knee plate. Wrist housings transition into padded palms. The foot uses a flared toe box, heel return and elastomer tread.

## Asset workflow

The 13 metric COLLADA 1.4.1 files are editable source geometry. Each file contains indexed triangles, vertex normals and per-material groups. The forms use cross-section lofts, beveled perimeter plates, swept cables and revolved joint details. Both sides instance the limb assets. Finger segments scale with digit length. Mesh coordinates use Z up and the link's proximal joint as the origin. An editor with COLLADA import can edit the material groups and preserve the metric origin on export. The baked meshes ship directly with the robot.

The material model uses diffuse, specular, shininess and emission channels. Full PBR texture sets are planned. The design allocates a cuboid mass envelope to each mechanical link. Positive diagonal inertia tensors are calculated from the envelope dimensions. Collision boxes approximate the shell and contact surfaces, while internal gimbal carriers have inertia only. The fingers, palm and soles participate in physics.

## Changing dimensions

Change the joint origin and mass envelope in `body.xacro`, then update the leg solver if either 400 mm segment changes. A joint range change also affects `simulation.xacro`, `joints.json` and the MoveIt limits. The contract suite compares controller order and URDF limits. The illustration shows the static assembly from its mesh data. Material appearance under Ogre2 and mechanical clearances throughout the range of motion require target inspection.
