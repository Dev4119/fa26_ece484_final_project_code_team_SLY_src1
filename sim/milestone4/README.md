# Highbay stop-sign fixture

The sign face uses the diffuse texture from [OSRF gazebo_models, stop_sign](https://github.com/osrf/gazebo_models/tree/master/stop_sign), by Cole Biesemeyer and Nate Koenig. The experiment builds an octagonal face and post in metres for Gazebo Harmonic's Ogre 2 renderer. World generation and scoring use the original Highbay track and vehicle footprint. Model poses belong to the fixture and scorer only.

## Marked-lap fixtures and cameras

The supplementary roadside meshes use the upstream OSRF [standing person](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/person_standing) and [walking person](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/person_walking). The walking pose travels back and forth along a 1.6 m sidewalk segment on simulation time. The world retains Highbay’s six original construction cones. The separate intrusion fixture adds a cone in the driving path.

In the Jazzy simulator container, prepare the models and scene plugin once from the project root.

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/m4_fetch_people.py results/milestone4_stop_sign/assets/osrf_people
cmake -S sim/milestone4/roadside_actor -B results/milestone4_stop_sign/assets/actor_build
cmake --build results/milestone4_stop_sign/assets/actor_build -j2
```

The marked-lap harness launches the stock vehicle with two additional rigidly mounted observer sensors. A colocated Gazebo `visible_2d` camera supplies held-out front-view labels to the scorer. The chase camera observes the vehicle from behind. These sensors have no collisions and publish no commands. The recorder pairs front predictions with the actual RGB exposure stamp and projects the measured local path, selected boundaries and Pure Pursuit target into the chase view. The footer and per-frame log identify any unavailable layers. To regenerate the videos and audit both streams from a completed experiment, run the following with the trial output directory as `OUT`.

```bash
python3 scripts/m4_lap_media.py render "$OUT"
python3 scripts/m4_lap_playback.py "$OUT"
```

From the host, run the three short trials and the independent two-lap trial using the prepared Jazzy environment and Ultralytics 8.3.203. Supply a new results directory on each invocation.

```bash
bash scripts/m4_highbay.sh suite results/milestone4_stop_sign/two_lap/reproduction_01
```

All four accepted V4 trials used the same driving fingerprint. [Bend with roadside pedestrians and cones](qualification_v4/bend.json) · [Obstacle in the driving path](qualification_v4/intrusion.json) · [Two approaches to the same sign](qualification_v4/repeat.json) · [Full two laps](qualification_v4/two_laps.json) · [Source and model digests](qualification_v4/driving_version.json)
