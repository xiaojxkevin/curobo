# Rizon 4s with GRAV and Xense

The native configuration is `rizon4s_grav_xense.yml`. It uses metres and radians.
The kinematic tree starts at `rizon4s_base_link` and exposes `grasp_tcp`.
The TCP is 0.325898381 m along the wrist Z axis with a half turn about Z.

## Joint model

The seven arm axes are active. The GRAV drive `left_outer_knuckle_joint` is locked at
−0.01 rad by default. Five URDF mimic joints move with the drive. Changing the lock value
before model construction selects a different fixed grasp. The solver can return the
locked joint along with the arm positions. Use the joint names to select active positions.

## Collision model

The 369 link-local spheres cover 35 convex hulls, including the GRAV base on link 7
and the Xense housings, adapters and pads on the two finger mounts. The `part` tag
identifies the source hull for coverage checks. Payload geometry belongs to the task.

Self-collision exclusions cover adjacent arm links, the wrist and its attached hand,
and linkages on each side of the hand. The inner bars and mounts also have four
cross-hand exclusions. At the −0.13573 rad carry posture their fitted spheres overlap,
while the original opposing convex hulls have at least 5.22 mm of separation along a
coordinate axis. These exclusions assume a fixed grasp. Planning finger closure or
testing finger contact requires separate collision checks.

## Provenance

The arm frames and limits match the GenManip left robot and the Flexiv URDF.
The tree incorporates GRAV mimic joints, Xense mounting frames and a fixed grasp TCP.
The source USD SHA-256 is
`158f79ab4981f54e1848a3c21858538c79e025fd0f295312bb26ab8964aecbce`.
The package contains kinematics and sphere approximations only. CAD, render meshes
and physics properties are external. See [NOTICE.txt](NOTICE.txt) and [LICENSE](LICENSE).
