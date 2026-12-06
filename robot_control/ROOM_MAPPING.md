# MAP_ROOM

Chat examples:

- `Map the room, then return to where you started.`
- `Map the room with the camera 45 degrees above the horizon, using at most 3 viewpoints, then return to start.`

Defaults: camera elevation 60 degrees above the robot's level base horizon;
five viewpoint centres **including the initial position**. The count is 1–20.
The LLM compiles `MAP_ROOM` with `camera_elevation_degrees` and
`max_viewpoints`; it does not generate navigation coordinates. The existing
mission Run/Stop and clearance review authorize this bounded autonomous skill.
No per-viewpoint approval or extra button is introduced.

Start live SLAM before running. The arm/gripper must be empty and the overhead
sweep reviewed. The camera angle is solved from optical-frame and wrist-axis
transforms and verified after movement. Unreachable angles are rejected, not
silently replaced. Absolute elevation and this full workflow require physical
commissioning on the actual robot; software tests do not establish that 60
degrees is mechanically reachable or collision-free.

## Execution

1. Remember the starting map pose and heading.
2. At each viewpoint, use the starting/arrival heading as 0 degrees. Turn the
   base to 0, -90, +90 degrees (negative is clockwise). Rotations use bounded
   <=40-degree steps through the existing swept-footprint checks.
3. At each heading, tilt the camera to the requested elevation, capture a fresh
   image, obtain VLM labels/boxes, and ground them with registered RGB-D and TF.
   Restore the arm before the next turn or any navigation.
4. Select a known-free frontier standoff position, with footprint clearance.
   Proposals have a 1.2 m spacing margin; measured arrivals must be >=1 m from
   every previously captured viewpoint. Nav2 must provide a route and executes
   it with native obstacle avoidance. A route is not a guarantee of arrival.
5. Stop selecting viewpoints when the count is reached, no sampled frontier
   candidate meets spacing/clearance, or no candidate has a Nav2 route. These
   outcomes do **not** certify complete room coverage. Open doorways are not
   semantic room boundaries; use the count limit in an appropriately bounded
   area. Exploration time is bounded at 300 seconds per allowed viewpoint,
   plus a 300-second reserve for return.
6. Return to the original position and heading, verified within 15 cm / 8°.
   Cancellation, lease loss, stale sensing, a changed map session or an
   unverified arm pose prevents automatic return and reports NEEDS_HELP.

The tablet/browser must remain awake for the existing heartbeat and VLM
interface. This skill does not change that architecture.

## Persistent memory

`session_logs/room_maps.sqlite3` stores:
- `maps`: latest occupancy-grid snapshot for each SLAM session;
- `objects`: stable IDs and last-seen localized object records;
- `observations`: all detections, including those lacking reliable depth.

`session_logs/room_mapping_<id>/` stores captured JPEGs and mission JSON.
Map markers use only measured localized records. Same normalized label within
30 cm is associated with an existing marker; separate objects in the same
capture retain distinct IDs. This is conservative geometric association, not
perfect visual re-identification. Nearby identical objects and SLAM drift can
still cause identity errors. Different SLAM sessions are never merged without
map registration. Unlocalized detections are recorded but not fabricated on the
map. A 60-degree upward camera may chiefly see upper walls/ceiling; command a
lower angle when the objects of interest are near the floor.

## Loading the update

The Python gateway must start with the updated code. Reconnect the map adapter
to load the new onboard worker and arm support, then start a fresh live-SLAM
session. Do not reconnect during another operation. Refresh the HTML page for
the new worksheet and UI adapter. No separate installation is needed for SQLite.

## Software checks

`python3 -m unittest robot_control.test_room_mapping robot_control.test_arm_scan robot_control.test_object_inventory robot_control.test_search_interfaces`

Also run the existing Node mission-planner, mission-UI and search-UI tests.

### Optional depth during inventory

At each camera pose, MAP_ROOM attempts a synchronized RGB-D capture for 3 seconds. If unavailable, it uses a fresh RGB image for LLM recognition and continues. Unlocalized detections retain their photo, capture pose, timestamp and map ID in observations; they do not receive invented object coordinates or exact object markers. Depth grounding failures also preserve detections as unlocalized. Navigation still requires pose, LiDAR, odometry and obstacle avoidance. Other search and manipulation skills keep their existing RGB-D requirements.
