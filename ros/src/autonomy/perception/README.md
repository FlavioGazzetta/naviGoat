# Perception: Pete

Pete's eyes. Two ROS 2 nodes answer two kinds of request from the user, and the [middleman](../../core) tells them what to do through `/mode` and `/goal`:

- **Object detection**: "Pete, take me to the chair". It finds the object with YOLO-World and tells navigation where it is.
- **Scene description**: "Pete, what's in front of me?". It describes the view in a sentence or two, which Pete says aloud.

Each node's flowchart is in its section below. The diagrams' sources are [object_detection.drawio](object_detection.drawio) and [scene_description.drawio](scene_description.drawio), and [pete_nodes.drawio](pete_nodes.drawio) shows how all of Pete's nodes connect. They open in [draw.io](https://app.diagrams.net) or the draw.io extension for VS Code.

## What is in this folder

| File | Runs when | Does |
| --- | --- | --- |
| [object_detection.py](object_detection.py) | `/mode` is `perception` | Looks for the `/goal` object and publishes where it is, or that it is not there |
| [scene_description.py](scene_description.py) | `/mode` switches to `description` or `description detail` | Describes the camera view on `/scene_description` |
| [yolo_server.py](yolo_server.py) | always | Holds YOLO-World on the GPU, loaded once, and answers over HTTP on port 8767. Object detection and the people tracker both use it, so neither loads a model itself |
| [launch/perception.launch.py](launch/perception.launch.py) | | Starts the three above (and the camera with `camera:=true`) |
| [social_perception/](social_perception) | `people:=true` | Enid's people tracker, used by social navigation and person following |

## Topics

| Topic | Type | Direction | |
| --- | --- | --- | --- |
| `/mode` | `std_msgs/String` | in | `perception` starts a search for the goal, `description` a short description, `description detail` a longer one. Anything else and the nodes stay idle |
| `/goal` | `std_msgs/String` | in | the object to look for, e.g. `chair`. A new goal, or the same one sent again, starts a fresh search |
| `/object_mapping` | `geometry_msgs/PointStamped` | out | where the object was last seen, in metres from the camera (x forward, y left, z up, frame `camera_link`). Sent once, at the end of a search that found it |
| `/object_status` | `std_msgs/String` | out | at the end of every search: `found:<object>` or `not_found:<object>` |
| `/scene_description` | `std_msgs/String` | out | what Pete says, e.g. "An office with a chair ahead and a desk on your left." |
| `/object_detection/image/compressed` | `sensor_msgs/CompressedImage` | out | while searching: what YOLO looked at, with its boxes drawn on (see [Watching a search](#watching-a-search)) |
| `/camera/color/image_raw`, `/camera/depth_registered/image_rect`, `/camera/color/camera_info` | `sensor_msgs` | in | from the camera (see [hardware/camera](../../hardware/camera)), depth aligned to colour |

## Object detection

YOLO-World is an open-vocabulary detector: it looks for objects by name, so the user can ask for anything.

<p align="center"><img src="object_detection.png" alt="Object detection flowchart" width="560"></p>

**What YOLO looks for.** It is always given a list of 80 everyday objects as well as the goal ([core/catalog.py](../../core/catalog.py), shared with the middleman). With only the goal word, anything similar would be labelled as the goal, such as a cup when Pete looks for a bottle. Things people wear or carry (backpack, handbag, glasses and five more) are added only when they are the goal, because otherwise they take over the boxes of people. About 85 other names are mapped to the list's words, such as sofa to couch and chairs to chair. A word that is not on the list is added in the background, which takes a few seconds on the Jetson, and the search starts once it is ready.

**Where it looks.** YOLO looks at 640 pixels, half the camera's 1280. The whole frame at that size loses the detail of small or far objects, and the full frame at 1280 costs about four times as much per look. So each look shows YOLO a different part of the frame:

- **The whole frame** on the first look and every third look after it. Big and near objects are found here at once.
- **A quarter of the frame** on the looks in between, taking the corners in turn. Objects in it appear twice as large. Each quarter reaches a random distance past the middle (`tile_reach`), so an object on a border is not cut in the same place every time.
- **A close-up** of about four times the object's size, once it has been seen. A small object appears much larger, and a thing that only looked like the goal from far away is seen in enough detail to drop out.

**Following one object.** Pete follows one object by where its box is in the picture, so it does not jump between two chairs. When it loses the object (6 missed close-ups in a row, `lost_looks`), it goes back to the whole frame. When the goal is seen for the first time it picks the nearest one, or the one YOLO is surest of if none has a depth reading yet.

**When it counts as found.** The object needs 3 sightings (`confirm_frames`), at least one of them in a close-up, and a depth reading. Sightings count even before a depth reading exists: the depth camera often has no value on small, dark or shiny objects, and far ones were never confirmed when every sighting needed its own reading.

**How long it searches.** 5 seconds (`search_time`). It finishes early once it is sure (6 sightings, 3 of them in close-ups), and it carries on for up to 3 more seconds (`extra_time`) while it is following an object that is not confirmed yet. If the camera stops sending pictures, the search still ends.

**Where the object is.** The distance is the median of the depth readings in the middle half of the box. Where the box has too few readings, it uses the whole box and then a ring around it, taking the nearer readings, which belong to what the object stands on or leans against. Across a search, only the most direct readings count. The distance and the box's position give x, y and z with the camera's calibration (`camera_info`), sent once on `/object_mapping` when the search ends.

## Scene description

<p align="center"><img src="scene_description.png" alt="Scene description flowchart" width="620"></p>

**The picture.** The model is sent one 1024 × 1024 picture: the whole view on top, and close-ups of the two busiest parts of the frame below it. A 3 × 2 grid is laid over the frame and each part is scored with plain OpenCV, in a few milliseconds:

- **Edges** (Canny): how much of the part is outlines. Furniture, people and clutter score high, a bare wall close to nothing.
- **Colour variety**: the spread of the two colour channels in Lab space, which leaves brightness out, so shadows do not count.

The two highest-scoring parts are cut from the full-size frame, a sixth wider on every side so that an object on a border is not cut in half, and the prompt says where each one is (on your left, straight ahead, on your right). One combined picture is about three times quicker for the local model than three separate ones.

**The model.** Claude Haiku 5.5 when there is an API key and a connection. Without a key, offline, or with no answer within 4 seconds, the local LFM2.5-VL 1.6B answers instead, through Ollama (about 0.9 GB in memory). Both get the same picture and instructions, from [core/llm.py](../../core/llm.py). With a key, the camera picture is sent to Anthropic and leaves the robot.

**What Pete says.** It starts with the kind of place, then what is ahead and the useful details with where they are. It always mentions people, obstacles, steps and doors when it sees them. It never gives distances and never says that a road is safe to cross.

- **Short** (`description`, the default): one or two sentences, asked for in 25 words.
- **Detailed** (`description detail`, when the user says "in detail", "detailed" or "everything"): four to six sentences, with colours, what is on tables and shelves, and any text it can read.

If the camera picture is not arriving, Pete says so instead of describing an old picture: "I cannot see right now, the camera picture is not arriving." With neither model available it says "I cannot reach the vision model."

## The YOLO server

[yolo_server.py](yolo_server.py) keeps PyTorch, CUDA and YOLO in memory once for everything on the machine, the way Ollama serves the language model. It has no ROS in it.

| Request | |
| --- | --- |
| `GET /health` | `{"ok": true, "words": 80}` |
| `POST /words` | a JSON list of the words to look for from now on. List words are instant; any other word takes a few seconds |
| `POST /detect?w=..&h=..&imgsz=..&conf=..` | a picture as raw BGR bytes; returns the boxes and YOLO's time |

An object search has priority: while one is running, the people tracker's requests are turned away (`yield=1`), so the search has the whole GPU. By default the server only answers on its own machine; `--host 0.0.0.0` opens it to others, without a password.

On the robot, the camera and the YOLO server run on Jetson 1, which starts them with navigation. Pete runs on Jetson 2 with `camera:=false yolo_url:=http://10.42.0.136:8767` and asks for pictures only while it searches or describes (`camera_on_demand`), so the cable between the Jetsons is not filled with camera pictures all the time.

## Setup

Pete's extras (YOLO-World, PyTorch, Ollama and the local vision model, several GB) are built into the image only when asked for, so the normal image stays small:

```bash
docker build -f docker/Dockerfile.dev --build-arg PETE=true -t navigoat:dev .
```

Start the container with the GPU:

```bash
# laptop (needs the NVIDIA Container Toolkit)
docker run --rm -it --name navigoat-dev --network=host --gpus all -v "$PWD:/workspace" navigoat:dev bash
# Jetson
docker run --rm -it --name navigoat-dev --network=host --runtime nvidia --gpus all -v "$PWD:/workspace" navigoat:dev bash
```

For Claude Haiku, put the API key in `~/pete.env` (see [core](../../core)). Without it, Pete uses the local model only.

## Run

On the robot, Pete starts with everything else from [core/start_pete.sh](../../core/start_pete.sh), and at boot from its service: see [core](../../core).

On its own, inside the container:

```bash
ros2 launch /workspace/ros/src/autonomy/perception/launch/perception.launch.py
```

| Argument | Default | |
| --- | --- | --- |
| `camera` | `false` | `true` also starts the camera ([hardware/camera](../../hardware/camera)) |
| `search_time` | `5.0` | seconds of each search |
| `yolo_url` | `http://127.0.0.1:8767` | the YOLO server to ask. The default starts one here; another machine's address uses that one and starts none |
| `camera_on_demand` | `true` with another machine's YOLO server, otherwise `false` | listen to the camera only while searching or describing |

Scene description starts first. The YOLO server and object detection start once its local model has loaded: on the Jetson the GPU shares memory with everything else, and if YOLO loads first, Ollama puts most of the model on the much slower CPU.

Acting as the middleman by hand:

```bash
ros2 topic pub --once /goal std_msgs/msg/String "{data: chair}"
ros2 topic pub --once /mode std_msgs/msg/String "{data: perception}"
ros2 topic echo /object_status
ros2 topic echo /object_mapping

ros2 topic pub --once /mode std_msgs/msg/String "{data: idle}"
ros2 topic pub --once /mode std_msgs/msg/String "{data: description}"
ros2 topic echo /scene_description
```

A node ignores a mode it is already in, so send `idle` in between to describe again.

### Watching a search

On a laptop on the same network, `python3 ros/src/hardware/camera/view_camera.py` shows the camera, and while a search runs, what YOLO sees:

- **Blue rectangle**: the part of the frame YOLO looked at (a quarter or a close-up; none for the whole frame).
- **Yellow box**: the object being followed, no distance yet.
- **Green box**: the object being followed, with its distance.
- **Grey boxes**: other objects of the same kind, with YOLO's confidence.

## Parameters

| Parameter | Default | |
| --- | --- | --- |
| **object_detection** | | |
| `search_time` | `5.0` | seconds of each search |
| `extra_time` | `3.0` | up to this many more seconds while following an object that is not confirmed yet |
| `confirm_frames` | `3` | sightings before `found`, at least one in a close-up |
| `sure_hits` | `6` | sightings (3 in close-ups) after which the search ends early |
| `confidence` | `0.25` | YOLO's minimum confidence. Tested on COCO128: 0.15 found 2 more of 18 bottles but called 5 more other things a bottle |
| `image_size` | `640` | the size YOLO looks at |
| `tiles` | `true` | quarters between the whole-frame looks. `false`: always the whole frame |
| `tile_reach` | `0.15` | how far past the middle a quarter may reach, as a share of the frame's height |
| `lost_looks` | `6` | missed close-ups in a row before the object is dropped |
| `lost_after` | `1.0` | seconds without a sighting before the close-up stops |
| `yolo_url` | `http://127.0.0.1:8767` | the YOLO server |
| `camera_on_demand` | `false` | listen to the camera only while searching |
| `frame_id` | `camera_link` | frame of `/object_mapping` |
| **scene_description** | | |
| `camera_on_demand` | `false` | listen to the camera only while describing; then it waits up to 5 s for a new picture |
| `vlm_model` | `lfm2.5-vl:1.6b` | the local Ollama model, used when Claude Haiku is not available |
| **both** | | |
| `mode_name` | `perception` / `description` | the `/mode` value each node reacts to |
| `image_topic`, `depth_topic`, `mode_topic`, `goal_topic`, ... | see [Topics](#topics) | topic names |

## How well it works

Measured offline, on recordings from the robot's camera in one room, so every version saw the same pictures:

- **Object detection**, 20 searches per object: a chair at 1.9 m was found every time, a backpack at 1.9 m in 70% of searches and a monitor at 7 m every time, placed at 6.99 m. The chair was found in a median of 0.75 s. 40 searches for ten objects that were not there reported nothing. The first version found only the chair.
- **Scene description**, six photographs with 27 important things in them: the short reply mentioned 24, the detailed one all 27, each with one serious mistake. The first version, with the whole frame only, mentioned 13.

## Jetson notes

- The standard PyTorch ARM build warns that it does not support the Orin (compute capability 8.7). It does run on the GPU. NVIDIA's Jetson wheels on `pypi.jetson-ai-lab.io/sbsa/cu130` are built for Thor and Spark only and do not work on the Orin.
- The first start is slow: Ollama compiles its GPU code for the Orin (about 2 minutes) while it loads the model. Keep the same container running between runs, or mount a folder at `/root/.nv` so the compiled code is kept.
- Building the image on the Jetson takes about an hour. Run it inside `tmux`, so a dropped SSH connection does not stop it.
