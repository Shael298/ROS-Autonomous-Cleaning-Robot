# Robotics Tidy-Up

A ROS package that implements autonomous room-tidying behaviour on a TurtleBot3 using a SMACH state machine and YOLOv4 object detection. The robot navigates a multi-room environment, identifies misplaced objects using its camera, and carries them to the correct rooms.

## Overview

The robot is given a room to tidy via an actionlib goal. It then:

1. Navigates to the target room
2. Announces its arrival using text-to-speech
3. Searches the room by moving through waypoints
4. Uses YOLOv4 to detect objects in its camera feed
5. When a misplaced object is found, navigates to the correct room and delivers it
6. Returns to the tidy room and repeats until two objects have been relocated
7. If a person is detected, the robot speaks aloud — stating what it's carrying or which room it's tidying

## Environment

The map contains six rooms:

| Room | Contents |
|------|----------|
| Kitchen | Microwave, refrigerator, bottle, sink, fork, banana, sandwich, chair |
| Garage | Bicycle, car, sports ball, skateboard, motorbike |
| Bedroom 1 | Bottle, laptop, suitcase, TV monitor, sports ball, skateboard, chair, bed |
| Bedroom 2 | Bottle, laptop, handbag, TV monitor, sports ball, skateboard, chair, bed |
| Living Room | TV monitor, remote, book, clock, chair |
| Bathroom | Toothbrush, toilet, sink |

## Architecture

### State Machine (`states.py`)

The behaviour is implemented as a SMACH state machine with the following states:

```
NAVIGATE_TO_ROOM → ANNOUNCE_ARRIVAL → SEARCH_FOR_OBJECTS
                                              ↓
                                      PUBLISH_FEEDBACK
                                              ↓
                                      DELIVER_OBJECT
                                              ↓
                                    RETURN_TO_TIDY_ROOM
                                              ↓
                                      CHECK_PROGRESS → (done) → succeeded
                                              ↓
                                     (continue) → SEARCH_FOR_OBJECTS
```

SMACH userdata is used to share state across states (current object, destination room, tidied objects list).

### Action Server (`tidy_up_server.py`)

- Exposes the `/tidy_room` actionlib server
- Handles navigation via `move_base`
- Subscribes to YOLO detections
- Manages text-to-speech via a ROS topic
- Tracks position using TF transforms for proximity checking

### YOLO Detector (`yolo_v4_detector.py`)

- Subscribes to the camera image topic
- Runs YOLOv4 inference at a configurable rate (default 3 Hz)
- Publishes detected object labels as a comma-separated string
- Filters detections by confidence threshold (default 0.25, 0.6 for persons)

### Action Definition (`action/TidyUp.action`)

```
# Goal
string room
---
# Result
string[] objects
string[] rooms
---
# Feedback
string object
string room
```

## Project Structure

```
├── action/
│   └── TidyUp.action         # Actionlib message definition
├── scripts/
│   ├── tidy_up_server.py     # Main action server and navigation logic
│   ├── states.py             # SMACH state machine and room/object data
│   └── yolo_v4_detector.py  # YOLOv4 ROS node
├── launch/
│   └── student_nodes.launch  # Launch file for all nodes
├── CMakeLists.txt
└── package.xml
```

## Requirements

- [Apptainer](https://apptainer.org/) (formerly Singularity) — the provided container image includes ROS, Darknet/YOLOv4, and the Stage simulator. All commands below should be run inside this container
- ROS Noetic (or Melodic)
- Python 3
- [Darknet YOLOv4](https://github.com/AlexeyAB/darknet) with `yolov4.weights` and `yolov4.cfg`
- ROS packages: `smach`, `smach_ros`, `actionlib`, `move_base`, `cv_bridge`, `tf`
- A Stage simulator environment with the corresponding map and video node

## Setup & Running

1. Clone into your catkin workspace:
   ```bash
   cd ~/catkin_ws/src
   git clone https://github.com/Shael298/Robotics-Tidy-Up.git second_coursework
   ```

2. Build:
   ```bash
   cd ~/catkin_ws && catkin_make
   source devel/setup.bash
   ```

3. Launch the nodes (assumes the simulator and video node are already running):
   ```bash
   roslaunch second_coursework student_nodes.launch
   ```

4. Send a goal to start tidying a room:
   ```bash
   rostopic pub /tidy_room/goal second_coursework/TidyUpActionGoal "goal: {room: 'kitchen'}"
   ```
   Valid room names: `kitchen`, `garage`, `bedroom-1`, `bedroom-2`, `living-room`, `bathroom`

## Configurable Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `image_topic` | `/camera/image` | Camera input topic |
| `detections_topic` | `/part4/detections` | YOLO detections output topic |
| `yolo_cfg` | `/opt/darknet/cfg/yolov4.cfg` | YOLOv4 config path |
| `yolo_weights` | `/opt/darknet/yolov4.weights` | YOLOv4 weights path |
| `gpu_id` | `0` | GPU index for inference |

## Technologies

- Python 3
- ROS (Robot Operating System)
- SMACH (state machine library for ROS)
- YOLOv4 / Darknet
- actionlib
- move_base (navigation stack)
- TF (transform library)
- OpenCV / cv_bridge

## Author

Shael Kumar
