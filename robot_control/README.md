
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
