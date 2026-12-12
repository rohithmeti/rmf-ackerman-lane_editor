# RMF Lane Maker

Draw straight RMF lanes on a ROS map and export the fleet's `0.yaml` directly
(no site editor, no `building.yaml`, no converter).

```bash
cd ~/fms_lane_maker && python3 -m http.server 8000
# open http://localhost:8000/rmf_lane_maker.html
```

Demo with the current fleet graph on the CAAR lab hall map:
`http://localhost:8000/rmf_lane_maker.html?map=testmap/caarlab_hall_edited.yaml&graph=testmap/limo1_nav_graph_0.yaml`

![The lane maker with the fleet graph on the hall map](docs/images/09_rmf_lane_maker.jpg)

## Screen
Top bar: open, undo, export. Left: tools. Right: the selected item, then folded sections *Checks*, *Robot size*,
*Map* and *Options* (click a heading to open it). The line at the bottom of the map says what the current tool does.

## Use
1. **Map**: select the `.yaml` and `.pgm` together. Scale and origin come from the yaml (0.05 m/px = 20 px/m).
2. **Optional**: open an existing `0.yaml` to edit it. Waypoint order, names and flags are kept.
3. Draw:

| Key | Tool |
|---|---|
| `L` | lanes: click, click, click; `Esc` or right-click ends. Clicking a lane splits it |
| `F` | line with N points: click start, click end, type the number of points (or the gap), `Enter` |
| `P` | single waypoint |
| `K` | parking spot (+ holding point), named `parking1`, … |
| `D` | charger dock (charger + parking + holding point), named `dock1`, … |
| `V` | select or drag; edit name, x, y, flags; one-way / two-way / reverse |
| `X` | delete |
| `T` / `S` | switch unidirectional / bidirectional, straight H/V on/off |

Arrows show the driving direction: blue with one arrow = one-way, green with two opposite arrows = two-way.
Tick *Unidirectional* or *Bidirectional* (only one can be on). Drawing over an existing lane, or selecting it (`V`),
changes it to that choice; *Reverse* flips a one-way lane.

While drawing lanes, the pointer shows the new length and how it compares with the previous one, and snaps to
the same length when close.

**Waypoints**: each one is named with a number, including unnamed ones in a file you open, so tasks can use it
as the location name. Tap a waypoint with `V`, type a new name and press `Enter` (`Esc` cancels). *Every waypoint is a holding point* is on by default, so new waypoints (and ones opened from a file)
can be waited on. Untick it to choose them yourself. Select a waypoint (`V`) to add *Location* (a typed name),
*Parking spot* or *Charger*, or to remove its holding point. A place name is kept when you turn it into a dock.

**Robot size**: type the robot's length and width and every charger dock is drawn as a robot of that size, to map
scale, with its footprint circle (solid) and vicinity circle (dashed). This also sets the footprint radius that
covers the body. Select one dock to give it another size, a facing angle (drawing only) or a preset radius
(limo 0.20 / 0.60, hiwonder 0.18 / 0.60). Checks flag spots too close for two robots. RMF reads sizes from the
fleet config `profile`; the `robot_*` keys in `0.yaml` are only used by this tool.

![A dock selected, drawn at the robot's size](docs/images/10_rmf_dock_selected.jpg)

**Sideways map**
- *Straighten view (°)* turns the screen and the H/V snapping until the walls are upright. Coordinates stay in the
  map frame, so nothing changes on the robot. Use this one.
- *Map origin yaw (°)* changes the map frame itself. Waypoints stay on the same pixels and get new coordinates, and
  the RMF Site Editor top-left origin is computed for you. *Export map yaml* and use that file on the robots too.
  Nav2 costmaps and AMCL may ignore a non-zero origin yaw, so test before relying on it.

4. Read **Checks** (click one to jump there): duplicate names, dead ends, waypoints unreachable from a charger,
   lanes too close to walls, lanes crossing without a waypoint.
5. **Export 0.yaml** (or JSON).

Task names are the waypoint names, and each dock's name must match `charger:` in the fleet config
(`limo1_dock`, `limo2_dock`, …). The drawing autosaves in the browser.

## Put it into the fleet
The limo, limo1, limo2, hiwonder and turtlebot fleet folders each hold their own copy of the same graph.
Replace all of them, or the fleets will plan on different lanes. Then restart the adapters.

```bash
cd ~/ros2_fleet/src
for f in limo_rmf_fleet limo1_fleet limo2_fleet hiwonder_rmf_fleet turtlebot_rmf_fleet; do
  cp $f/nav_graph/0.yaml $f/nav_graph/0.yaml.bak
  cp ~/Downloads/0.yaml  $f/nav_graph/0.yaml
done
```

## Files
| File | Input → output |
|---|---|
| `rmf_lane_maker.html` | map + clicks (or a `0.yaml`) → `0.yaml`, `nav_graph.json` |
| `rmf_graph_core.js` | the logic: read/write graph, checks |
| `tests/test_rmf.js` | `node tests/test_rmf.js [0.yaml]` → round-trip and drawing checks |

Limits: one level, no doors or lifts (they are not carried over), a non-zero origin yaw is untested on robots.
