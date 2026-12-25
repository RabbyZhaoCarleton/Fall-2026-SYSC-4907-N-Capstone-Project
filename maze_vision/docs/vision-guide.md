# Object classification: how it works

`maze_vision` looks at the camera stream, finds the objects, and says which class each one is and which exit it goes to (proposal 2.3.3, FR-6 and FR-7). It runs on the **GCS laptop**, so the Raspberry Pi stays free for SLAM and navigation.

## 1. Where it fits

```mermaid
flowchart LR
    CAM[Pi Camera, camera_ros on the Pi] -->|/camera/image_raw/compressed over Wi-Fi| CL[object_classifier]
    CAM -->|/camera/camera_info| CL
    CL -->|/gcs/classification JSON| TM[task_manager]
    CL -->|/gcs/classification| GUI[GUI camera tab]
```

| Topic | Type | Direction |
|---|---|---|
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | in |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | in, optional (calibration) |
| `/gcs/classification` | `std_msgs/String` holding JSON | out, one per frame that shows an object |

The robot's camera isn't started by anything in the repository yet. `camera_ros` publishes exactly these topics when its node is called `camera`.

### The JSON

```json
{"object_class": "red_cube", "exit_id": "exit_A", "color": "red", "shape": "polygon",
 "size_cm": 5.6, "confirmed": true, "consistent_frames": 5, "confidence": 0.98,
 "bbox": [180, 143, 71, 72], "contour": [[180, 150], "..."],
 "x": 0.42, "y": 0.10, "frame_id": "base_footprint", "stamp": 1798176880.25,
 "image_width": 640, "image_height": 480, "needs_new_view": false,
 "objects": [{"object_class": "red_cube", "...": "..."}, {"object_class": "blue_cylinder", "...": "..."}]}
```

The top level is the **target** (the nearest object), in the format the GUI already reads. `objects` lists everything in view, because the mission scans all objects at the entrance together. `x`, `y` is where the object stands, in metres from the robot. **Only act on entries with `confirmed: true`.**

## 2. The five steps

1. **Pre-processing.** Scale to 640 px wide, blur lightly, convert to HSV. HSV separates colour (hue) from brightness, so a shadow changes the picture less.
2. **Segmentation.** One mask per colour in `objects.yaml`. Opening removes specks, closing fills holes. Red needs two ranges because it sits at both ends of the hue scale.
3. **Features.**
   * *Size and position:* the lowest point of the outline is where the object touches the floor. The ray through that pixel is followed until it hits the floor (`geometry.py`, proposal 2.3.4). That gives the distance, and the distance turns pixels into centimetres.
   * *Shape:* the outline is squeezed into fewer straight sides. A cube or prism fits into six sides with almost no extra area (under 1.4 %). A cylinder's curved ends don't (over 2.2 %). In between, the shape counts as *unsure*.
4. **Classification.** Colour, shape and size are looked up in `objects.yaml`.
5. **Confirmation** (`tracker.py`). The class must be the same in 5 frames in a row. If nothing is confirmed after 3 seconds, `needs_new_view` turns true.

### Differences from the proposal, and why

* **Corner counting** ("4 corners = square") was tried first and got about 76 % on the test pictures: a cube seen at an angle shows up to 6 corners, and small, blurred cubes looked round. The six-sides test replaced it.
* **`cv_bridge` isn't used.** The stream is already JPEG, and OpenCV decodes that directly.

## 3. Setting it up in the test area

1. **Measure the camera mount** (height, tilt, distance from the robot's middle) and set it in `config/classifier.yaml`.
2. **Set the colours** under the real lights:
   ```bash
   ros2 run maze_vision capture red_cube --count 20
   ros2 run maze_vision color_range ~/maze_images/red_cube/*.jpg --box 300 200 40 40
   ```
   Copy the result into `config/objects.yaml`.
3. **Set the classes**: names, shapes, sizes and exits, in the same file.
4. **Measure the accuracy** (proposal 4.4). Take 50 pictures per class plus 50 of `none` (walls, tape, empty floor), then:
   ```bash
   ros2 run maze_vision evaluate ~/maze_images
   ```

**Choosing objects:** keep one colour per class. The colour then decides, and the shape only has to rule out nonsense. Avoid orange, brown and yellow, which look like cardboard.

## 4. Running it

```bash
ros2 launch maze_vision classifier.launch.py              # robot camera
ros2 launch maze_vision classifier.launch.py fake:=true   # drawn pictures, no robot needed
ros2 topic echo /gcs/classification --field data
```

## 5. Results so far

On 2,000 **drawn** pictures (random poses 20 to 60 cm away, five kinds of light, three backgrounds, a quarter of them empty):

| | Result |
|---|---|
| Correct | 98.4 % |
| Wrong class (would go to the wrong exit) | 0 |
| Object reported when there was none | 0 |
| Time per picture | about 3 ms on a PC |

Every mistake was a missed object, which only means it looks again.

**These are not the numbers for the report.** Drawn objects have perfect colours and no reflections. NFR-5 (90 %) has to be shown with step 4 above, using real pictures.

## 6. Questions you may be asked

* **Why not a neural network?** The objects have known colours and shapes, so simple rules work, need no training pictures, and every decision can be explained.
* **What if the Wi-Fi drops?** No new results arrive, and the task manager only uses recent ones, so nothing is picked up on old information.
* **What if two objects touch?** Different colours give separate masks. Two of the same colour form one outline that isn't solid, which is rejected.
* **Why is the size of a turned cube larger?** The size is the width *as seen*. A 5 cm cube seen corner-on is 7 cm wide. The size ranges allow for that.
