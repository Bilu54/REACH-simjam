# REACH vision: find a shelf item in an RGB-D frame

`src/models/vision.py` locates a requested grocery item on the shelves from one
`shelf-cam` frame and returns its centre in world millimetres. It is pure Python
(numpy + OpenCV) with no Viam imports, so it runs inside `simjam-test` or offline.
It is not wired into `run_task` yet; REACH's config is unchanged.

## Camera

`sim/shelf-cam.json` is the exact component used for the measurements below
(`viam-labs:mujoco-sim:camera`, depth on):

- Position (-500, 450, 1000) mm, aimed at (450, 0, 950) mm: behind the robot and
  450 mm to its left, so the mast at x = 150 and the handover table don't hide
  the items.
- 480 x 640 portrait, 86 deg vertical FOV: all three shelves (150 to 1670 mm) fit
  in one frame, at about 2.6 mm per pixel at the shelf front.
- It sees roughly |y| < 700 mm of shelving.

## Method (`find_item`)

1. **Colour mask.** Convert the item's prop colour (from sim-world's `props`
   config, looked up by name with `prop_info`) to HSV. Keep pixels within 6 hue
   steps of it (hue wraps, for red), with at least 60 % of its saturation and
   value >= 30. A 3 x 3 morphological open removes specks.
2. **Largest blob.** Connected components; keep the biggest (min 30 px), and only
   pixels with depth > 0.
3. **Depth gate.** Drop blob pixels whose depth is more than 80 mm from the
   blob's median. Edge pixels otherwise pick up the shelf's back panel and pull
   the height up (this caused 56 to 95 mm errors on the top shelf before the gate).
4. **Front surface point.** Median depth deprojected through the blob's median
   pixel, transformed to the world.
5. **Centre in x/y.** Push that point back along the horizontal viewing direction
   by `depth_offset_mm`: 0.87 x radius for a cylinder (the median of a cylinder's
   visible front surface sits about 0.87 r in front of its axis), half the
   thickness for a box.
6. **Centre in z.** Top edge of the blob in the world (98th percentile of the
   deprojected pixels' z) minus half the item's height. The top edge stays in
   view, while an item's bottom can hide behind a shelf's front lip.
7. Returns `None` when the item isn't visible (no blob, or too few pixels).

`prop_info(world_attributes, name)` returns the colour, `depth_offset_mm` and
`half_height_mm` from the prop's `type`, `size` and `scale`, so the item set can
change without code changes.

## Intrinsics and pose

- **Intrinsics:** from the camera's `GetProperties`. The module computes them
  from `fov_deg` and the image size: fx = fy = (H / 2) / tan(fov / 2) =
  343.16 px, ppx = 240, ppy = 320 for this camera. `Intrinsics.from_any` accepts
  Viam's `IntrinsicParameters` (`focal_x_px`, `center_x_px`, ...) or a dict. If the
  depth image differs in size from the colour image, depth is resized
  (nearest-neighbour) and the intrinsics are scaled to match.
- **Depth:** the camera's raw depth image, millimetres, 0 where nothing is in
  view (`ViamImage.bytes_to_depth_array()`).
- **Camera pose:** a 4 x 4 camera-to-world transform built with
  `look_at_pose(position_mm, target_mm)` from the same `position` and `target`
  as the config (in mm). Camera axes follow Viam's convention: +Z forward,
  +Y down, +X right, world up = +Z. If shelf-cam moves, update both points.

## Measured error against `get_prop_pose`

> **Where these numbers come from:** measured on the supermarket scene on the test
> machine **REACH-vision**, not on REACH. REACH-vision has the same three props,
> handover table and shelf-cam as REACH, but its shelves come from a 2.4 m supermarket
> scene file instead of REACH's shelf obstacles, and it has no arm. Nothing has been
> measured on REACH itself.

Setup: REACH-vision, a copy of REACH's sim-world with the same three props, the
handover table and shelf-cam, plus a 2.4 m supermarket scene file in place of
the shelf obstacles (same shelf heights and front edge; filler stock visual-only,
in colours away from the items'). No arm in the scene.

Each trial: place the props (spawn pose, or `set_prop_pose` to a random x in
430 to 620 mm and y in -300 to 300 mm on each item's own shelf), wait 1 s, take
one frame, run `find_item`, compare with `get_prop_pose`. Error is the 3D
distance between centres. 3 seeds (7, 21, 42) x 4 placements x 3 items =
36 trials. The spawn placement is the same in every seed.

| Item | Trials | Found | Mean error | Max error |
|---|---|---|---|---|
| `hot_sauce` (low shelf) | 12 | 10 | 5.6 mm | 12.8 mm |
| `spice_jar` (mid shelf) | 12 | 12 | 2.0 mm | 3.7 mm |
| `protein_bar_box` (top shelf) | 12 | 12 | 5.6 mm | 7.8 mm |
| All | 36 | 34 | 4.3 mm (median 4.1) | 12.8 mm |

All 34 detections are within the 20 mm target. The 2 misses are `hot_sauce` at
y = -258 and -285 mm on the low shelf, hidden behind the handover table: `None`
is the correct answer there.

Earlier, on REACH's plain-box shelves with the same camera (one seed, before the
depth gate, 12 trials): 12/12 found, median 4.2 mm, max 8.8 mm.

## Limits

- Not tested with the arm in the scene: take the frame with the arm at home,
  before it reaches in.
- Colour-based: anything else in an item's hue near its shelf can be mistaken for
  it. Keep other objects away from red, orange and purple.
- MuJoCo depth is ideal (no noise or holes): real RGB-D cameras will be worse.

## Calling it from `run_task`

```python
from .vision import find_item, look_at_pose, prop_info

imgs, _ = await self.shelf_cam.get_images()   # arm at home
by = {i.name: i for i in imgs}
rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(by["color"].data, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
depth = np.asarray(by["depth"].bytes_to_depth_array(), np.float32)
intr = (await self.shelf_cam.get_properties()).intrinsic_parameters
info = prop_info(world_attrs, item_name)      # world_attrs = sim-world's attributes
xyz_mm = find_item(rgb, depth, intr, look_at_pose([-500, 450, 1000], [450, 0, 950]),
                   info["color"], depth_offset_mm=info["depth_offset_mm"],
                   half_height_mm=info["half_height_mm"])
```

Needs `numpy` and `opencv-python-headless` in `requirements.txt`.
