
### Depthless objects during room mapping

MAP_ROOM asks the vision model for a qualitative relation to a visible landmark
(e.g. dumbbells on the floor below the TV). A unique landmark with measured depth
can anchor an **estimated vicinity**, even when the dumbbells have no depth.
Historical landmark coordinates require a strong identity match in the current
image. Ambiguous, low-confidence, or unmeasured anchors remain unlocalized.

Chat reports the relation; the live SLAM map and saved map evidence show a small
amber diamond beside the landmark, labeled as estimated. The stored 2 m vicinity
is only a heuristic; no metric circle is drawn. This is not a measured object
position or calibrated uncertainty bound. Image-relative
left/right is retained as text, not converted into invented map offsets. These
regions never set `localized=true` and are not navigation or pickup targets.
Measured locations take precedence. This is qualitative landmark association,
not multi-view triangulation or a guarantee of duplicate-free object identities.

### Optional native 3D obstacle layer

The map panel checkbox **Enable 3D depth obstacles** is off by default. Select it
before **Start live SLAM + navigation**. It adds a separate Nav2 VoxelLayer to
both local and global costmaps, retaining the vendor LiDAR layers and native TEB
controller settings. Unchecked uses the previous LiDAR-only configuration.

To change modes, finish/stop the mission, disconnect the map, reconnect, select
the option and start navigation again. This restarts live SLAM and creates a new
map session. The setting is not persisted across page reloads; an active stack's
mode is reflected in the checkbox. No running navigation is reconfigured.

Depth points from the existing transformed camera stream mark obstacles from
5 cm to 1.2 m above the map floor, within 3 m. The layer requires ongoing depth
updates; the UI reports cloud freshness separately from mode configuration.
The SLAM occupancy image remains LiDAR-based; depth affects navigation costmaps.
This experimental option needs stationary costmap verification with the actual
chair/table and arm pose before a navigation trial. It cannot detect surfaces
outside camera view, with invalid depth, or above its configured height range.
It does not yet add semantic keep-out polygons covering entire furniture.

### Approach a detected object

Example chat: **Approach the detected door, stop 0.6 metres away, and face it.**
The LLM receives the current-session SQLite object catalog and generates an
`APPROACH_OBJECT` action with the full object ID and requested distance. Missing,
ambiguous or estimated-only locations require clarification; no coordinates are
invented. Runtime resolves the ID again against the current map session.

The skill samples standoff poses on the robot's side of the measured point and
uses native route preview to select a reachable pose. Review the purple route,
confirm clearance, and use **Start reviewed route**. There is no new run button.
Distance is XY distance from the robot base origin to the stored measured surface
point, not bumper-to-door clearance. Final checks allow 15 cm distance error and
8 degrees facing error. It does not open/cross doors or visually re-detect the
object on arrival; stored object locations may change if furniture moves.
