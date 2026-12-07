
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
