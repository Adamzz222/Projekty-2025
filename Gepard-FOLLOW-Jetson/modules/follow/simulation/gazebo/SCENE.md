# Scene contract

Aktualny profil: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](../../AR0234.md).

Default scenario `random` creates a session-local SDF with an open 260 × 240 m
driving pad and markings. A seeded generator supplies a bounded, smooth car
route with varied bends, cruising, braking and stops. Each run generates a new
seed unless `--seed` is provided; the same seed and speed reproduce the route.
The car does not rotate in place. The pad has no obstacle-avoidance logic.

Scenario `slalom` uses `tools/gazebo_world.py` to replace the circular road with
a smooth figure-eight road and course markers, using the same
`slalom_geometry(theta)` as the car. The original circular road below is
retained for `circle` / `maneuvers` only.

`random` vision defaults to and is capped at 100/9 m/s (40 km/h), with reverse
segments separated by stops. Slalom and random ground-truth default to 6 m/s,
capped at 10 m/s. `circle` and `maneuvers` default to and are capped at 3 m/s.
Vision uses a 6 m following offset and 30 m height. The comparison ground-truth
mode uses 10 m for speeds above 3 m/s, otherwise 2 m, at 8 m height. The car starts north of the drone
by that nominal distance, facing north. Runtime route geometry is shifted
consistently so the initial desired drone position remains at the origin.

- World: `gepard_follow`; drone: `iris`; car: `follow_car`.
- World origin: WGS84 latitude 50°, longitude 19°, elevation 200 m MSL.
- ENU world: east = x, north = y, up = z. NED heading `h` maps to Gazebo yaw `pi/2 - h`.
- Car model +X points forward; its origin sits at road level (`z=0`).
- The car is moved kinematically through Gazebo's `/world/gepard_follow/set_pose` service. Its wheels are visual primitives, with no tyre or engine dynamics.
- Base circular road: centre ENU (15, 2); centreline radius 15 m; width 6 m. Base car pose is ENU (0, 2, 0), heading north. The launcher generates scenario-specific runtime geometry as described above.
- The Iris starts at ENU (0, 0, 0.195), heading north. Its motion is simulated by Gazebo physics and the official ArduPilot JSON FDM plugin. Do not update the drone pose from MAVLink to create an animation.
- Include `simulation/gazebo/models` and the checked-out `ardupilot_gazebo/models` in `GZ_SIM_RESOURCE_PATH`. Include the upstream plugin build directory in `GZ_SIM_SYSTEM_PLUGIN_PATH`.
- Upstream `iris_with_ardupilot/model.sdf` defaults to UDP `127.0.0.1:9002`. The launcher should make a runtime copy and use an isolated free port; it must not edit the upstream checkout in place.
- `--view fpv` adds a real RGB sensor to the runtime copy of the nested `iris_with_standoffs::base_link`. In the comparison mode `--target-source ground-truth` it renders 960 × 540 at 20 Hz on `/gepard/drone_camera/image`; no mass or joint is added. The fixed camera faces forward and down, with pitch selected for the nominal following distance and 8 m height. It moves with the physical drone, including attitude changes. The default vision configuration is described below.
- Gazebo's ImageDisplay shows that sensor topic in a large, movable, resizable panel over the external 3D view. `--view chase` selects the external camera following the car; `--view overview` keeps an overview. These views do not change the target-data source.
- The 3D GUI retains orbit/zoom controls, model selection, camera tracking and marker support. Right-clicking a model provides the camera-follow menu.
- The GUI Screenshot plugin exposes `/gui/screenshot` (`gz.msgs.StringMsg` request with the existing output directory in `data`; `gz.msgs.Boolean` response), allowing a capture of the actual rendered scene for verification. Its response acknowledges the request; wait for the PNG to appear before treating capture as complete.

The local scene and car contain only boxes, cylinders and a ground plane, with no external textures or assets. The drone is referenced from the official [ArduPilot Gazebo repository](https://github.com/ArduPilot/ardupilot_gazebo), specifically [iris_with_ardupilot](https://github.com/ArduPilot/ardupilot_gazebo/blob/main/models/iris_with_ardupilot/model.sdf) and its nested `iris_with_standoffs` model. Those upstream models, plugin and meshes retain their original licensing; this module does not vendor copies. The world systems follow the configuration of upstream [iris_runway.sdf](https://github.com/ArduPilot/ardupilot_gazebo/blob/main/worlds/iris_runway.sdf). GUI plugin names/configuration follow the official [Gazebo Sim 8 GUI configuration](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/gui/gui.config).

Default `--target-source vision` uses the camera's decoded ArUco ID 0 on an
80 cm board (64 cm code, 8 cm white margin) and original Gepard geometry.
The RGB sensor uses 1920x1200 at 30 Hz, HFOV pi/2, fixed pitch 75 degrees down;
the annotated display is 960x600. The roof marker surface is 1.412 m above ground.
Own-aircraft pose is synchronized using Gazebo timestamps. Car ground truth
stays in the evaluation harness. `--target-source ground-truth` selects the
previous analytic input instead. See [VISION.md](../../VISION.md).

The default vision profile includes a rectangular operating area. Red lines
mark the exact boundary; dashed yellow lines show the 5 m interior margin.
They have no collision geometry. The module uses own-FC position and velocity
to request LOITER before its predicted stopping envelope reaches the boundary.
Image effects add luminance noise (sigma 3/255), Gaussian blur (0.35 px), and a
10% uniform contrast veil before decoding; the veil is not volumetric fog.

