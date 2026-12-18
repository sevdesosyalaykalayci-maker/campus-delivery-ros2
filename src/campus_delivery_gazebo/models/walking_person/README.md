# walking_person

Animated person for the pedestrians of the South Campus world (Görev 1).

- `meshes/walk.dae`: skin and walking animation (Collada, 2.3 MB), unchanged.
- Source: Gazebo Fuel model "Walking actor" by chapulina,
  https://fuel.gazebosim.org/1.0/chapulina/models/Walking%20actor
- License: Creative Commons Zero v1.0 Universal (CC0 1.0, public domain dedication),
  https://creativecommons.org/publicdomain/zero/1.0/
- Downloaded 2026-12-17.  Kept in the repository so the simulation needs no internet.

Walking speed and animation are matched in `src/pedestrian_walker.cc`
(`animation_x_vel` 4.58837 s of animation per metre, the value Gazebo's FollowActor demo uses
for this model).
