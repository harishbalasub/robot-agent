ROSOrin red-cube experiment

These are experimental ROS 2 scripts for the specific robot at 192.168.1.177,
not a finished general robot API or persistent executor. No LLM runs in them.
Run in the robot's ROS environment. Source files live here; test copies were
transferred to /tmp on the robot.

observe_red_cube.py: read-only HSV red segmentation, matched RGB/depth,
calibration/TF reporting and forward lidar measurement. Color/shape filtering
finds red candidates; it is not a trained semantic cube detector.
approach_red_cube.py: dry-run by default; --execute enables a short straight
approach. Target loss, alignment, sensor freshness, odometry, front clearance,
travel and elapsed-time bounds guard movement. Stale frames cause zero velocity.
plan_red_grasp.py: IK planning by default; --execute performs open/approach/
descend/close/lift. IK feasibility is not collision checking or grasp verification.

Hardware-specific assumptions: Aurora align_mode=true (checked live), mono16
millimeter depth, ROSOrin lidar mounting yaw=pi (checked using TF), vendor hand-
to-camera matrix, gripper pulses 150=open and 560=close. Recalibrate before
reusing on other hardware. These scripts are not an emergency-stop system.

Observed trial: red target initially ~0.47m ahead of base. Approach completed
with ~0.152m odometry travel on the final run, after earlier short attempts
stopped on sensor checks. Pickup motion ran, but the post-grasp camera appeared
to show the cube on the floor. Physical retention is NOT confirmed. Do not
advertise this experiment as a successful autonomous pick.

Next work: verified grasp calibration/feedback, persistent sensor executor,
command arbitration, cancellation, and integration with the desktop chatbot.

Follow-up: user observed the fingers closing just above the cube. Added an
explicit --grasp-height-offset-m option, bounded to [-0.015, 0] metres and
defaulting to zero. A proposed -0.01 m correction has NOT been executed or
validated. After moving the empty arm to init and then camera_up, the cube
was absent from the camera view; planning rejected the missing target.
Base was not commanded to move during this follow-up. Reacquire the target
and check calibration before attempting another grasp.

Hardware diagnosis: /controller_manager/servo_states reports cached COMMANDS,
not measured positions. Kinematics using these states can be wrong when a
joint fails to move. Before reboot, actual shoulder position stayed at 413
despite a 630 target; do not assume a height offset fixes the missed grasp.
The vendor get_state voltage query crashes the hardware driver (missing
bus_servo_read_voltage); torque query also references a missing method.
Use get_position only. The driver was recovered temporarily, then the user
rebooted the robot. After reboot, measured IDs 1,2,3,4,5,10 were
501,723,44,150,500,502, close to saved init 500,725,50,150,500,500.
External Logitech camera /dev/video2 confirmed a raised forward/downward
gripper pose. No motion was commanded during the post-reboot check.
The alternate grasp-controller home (630,151,70 for joints 2-4) should not
replace the saved init simply because earlier commands failed physically.

Post-reboot retry: added get_position-only checks before execution and after
each movement (20 pulse tolerance; closure exempt because an object may stop
the fingers). Zero height offset used. Above and descent passed: descent
targets [490,118,427,333,504], measured [492,115,426,331,504]. Lift aborted:
shoulder target 234, actual 202. External camera confirmed cube still on
floor, gripper empty. No further motion sent. Pickup remains unsuccessful;
target calibration and shoulder tracking require investigation. The check
aborts subsequent commands; it is not an active servo stop or stall watchdog.

Requested follow-up: 2cm farther forward, slightly lower. Added bounded
--forward-offset-m [0,.02]; proposed arm-target adjustment is +.02m X and
-.01m grasp Z, with base stationary. NOT executed: subsequent actual shoulder
reading remained 202 versus last target 234. Other actual joints 1,3,4,5:
492,443,203,504. Resolve tracking discrepancy before applying this adjustment.

After calibration-tool closure, normal bringup was restarted; actual init
positions 2-4 settled at 722,49,148, and external camera confirmed init.
Latest requested retry: dry plans with +.02m forward and -.01m grasp height
returned NO grasp IK solution, at both preferred pitches 80 and 45 degrees.
Target arm XYZ was [.28156,-.01124,.00651], grasp Z -.00349.
No base or arm motion was sent for this retry. Added bounded --pitch-deg
30..80 planning option and slowed future arm movements to 5 seconds.
Do not execute an empty grasp solution or relax joint bounds to force it.

Latest execution: --step-2cm approach completed at odometry travel .020125m
(3cm maximum travel, .02m/s, sensor guards). Fresh adjusted arm target
[.270814,-.010243,.006258], grasp Z -.003742, became reachable.
Pickup used +.02m X / -.01m Z and five-second arm movements. Above and
descent checks passed (descent actual IDs1..5 [493,97,387,416,504]). Lift
failed again: shoulder target228, actual137. Desktop webcam confirmed empty
gripper and cube on floor. No further attempts or home commands sent.
Arm remains extended near cube; base stopped. Investigate recurring shoulder
tracking failure before more physical retries; grasp calibration also unresolved.

2026-11-20 session: reboot verified actual init positions
[501,724,44,150,500,503]. Cube is now on a box (external camera), initially
base XYZ [.3967,.0223,.0893], beyond arm reach. Added --raised-box approach
mode with .10m travel cap and .02m/s. Approach moved a short distance then
stopped on stale camera/target loss; finally published zero velocity.
Fresh observer afterward found base XYZ [.3791,.0213,.0882] but image age
6.5s. Driver logs show repeated Aurora 930 USB disconnect/reconnect,
bulk_transfer failed -4 and Get frames errors. No arm motion/pick attempted.
Resolve onboard camera USB stability before resuming approach/grasp.

2026-11-20 latest user-directed reposition:
Returned to init [500,725,50,150,500,500] with actual IDs 1,2,3,4,5,10
[499,724,49,150,501,494], all within tolerance. Then ran bounded forward
2 cm approach with raised-box checks; odometry travel 0.0205278692 m.
Base stopped. No grasp executed after this reposition. Earlier compensated
open-gripper descent reached [495,106,446,379,504], but cube retention was
not tested. Any saved pending grasp from before base movement is obsolete;
obtain a new camera observation and plan for the next pickup attempt.

2026-11-20 SUCCESS: red cube pickup visually verified by desktop camera.
After the additional 0.02053 m base approach, fresh init observation depth
0.268 m, center (324,190). Used --depth-compensation-m=.045, no other
position offsets. Target [0.2864113,-0.0095256,0.0219643].
Grasp pulse [492,119,460,333,504], actual [493,116,452,331,503].
Closed gripper to560 only after external image; lifted over5s to
[492,248,441,247,504], actual [493,234,440,247,504] (within20 tolerance).
External /tmp/red-cube-lift-result.jpg clearly shows cube held in gripper
above the box with an air gap. Robot left stationary holding cube at lift
pose. Do not open gripper or run init without considering held object.
Staged helper /tmp/finish_rosorin_grasp.py local and robot; pending grasp
plan has been consumed, do not repeat it. This verifies this attempt only,
not general calibration or repeatability.

2026-11-20 placement: returned held cube to grasp pose, actual
[493,118,452,331,503]; external image confirmed cube on box. Opened gripper
150; camera confirmed release. Raised empty arm to lift, actual
[493,231,439,247,504]. User requested init. Init command failed verification:
target IDs1,2,3,4,5,10=[500,725,50,150,500,500], actual
[498,365,82,167,500,492]. No further motion commanded. Shoulder failure
recurs after successful pickup/place; no claim calibration fixed.

2026-11-20 second pickup: read-only initial check now showed correct init
[500,724,49,149,500,492], without an additional movement command. Reason
for recovery from previous short init remains unknown. Fresh target
[.2805297,-.0131476,.0207054] with .045 depth compensation. Grasp targets
[488,136,431,336,504], actual [489,132,430,333,504]. Closed560; camera
confirmed contact. Lift targets [488,254,437,236,504], actual
[489,219,430,235,504]. Shoulder error35 exceeds20; script aborted further
commands. Camera /tmp/cube-repeat-lifted.jpg shows cube held and raised
from its original resting position, but lower than intended. Left held;
no additional motion. Do not claim full lift-pose success.

2026-11-20 second placement completed: fresh partial-lift feedback
[489,218,430,235,504]. Returned to grasp [488,136,431,336,504], actual
[489,134,430,333,504], confirmed cube on box, released150 with visual
confirmation. Empty-arm clearance actual [489,235,430,236,504]. Init
command again short: actual [498,365,82,167,500,492] for IDs1..5,10.
Separate read-only recheck confirmed [498,365,82,167,500,491]. No further
motion sent. Cube placed; init remains incomplete. Final desktop image
/tmp/place2-final.jpg. Previous placement helper is obsolete for new poses.

2026-11-20 alternate return trajectory trial, user authorized:
Initial actual [498,365,82,167,500]. Used vendor local ForwardKinematics
with actual pulses, not cached current pose, to examine clearance.
Waypoint1 [498,365,132,157,500] -> actual [499,365,127,157,500].
Waypoint2 [498,365,300,147,500] -> actual [499,364,290,148,500].
Desktop /tmp/clearance-step2.jpg confirms gripper suspended forward and
clear of chassis; cube still on box. Shoulder raise waypoint
[498,550,300,147,500] FAILED: actual unchanged [499,364,290,148,500].
No further movement commanded. Arm left unfolded with empty gripper
clear of base; NOT init. This suggests present shoulder nonresponse is
not resolved solely by clearance; earlier collision/protection remains
possible but unconfirmed. No torque/voltage query or reset attempted.
clearance_waypoint.py is an experimental single-waypoint executor with
before/after feedback checks, NOT a collision-aware planner. Never reuse
waypoints without checking actual pose and scene.


2026-11-22 Agentic UI dual-camera monitor
The existing ROS/Gazebo gateway now includes opt-in camera routes:
GET /api/robot/cameras/state
GET /api/robot/cameras/frame/robot
GET /api/robot/cameras/frame/workspace
POST /api/robot/cameras/start or /stop, with an empty JSON object.

Open accountable_drone_agent_ros2_v3.html?robot=rosorin on the gateway,
then Connect cameras. The normal drone page also has an expandable camera panel.
The ROSOrin-specific view hides drone mission controls to avoid implying that a
drone Behavior Tree can execute against the physical ground robot.

cameras.json maps logical robot/workspace cameras to their providers. The robot
worker subscribes to /depth_cam/rgb0/image_raw through existing key-based SSH on
ubuntu@192.168.1.177; no software installation or persistent robot files are needed.
The Logitech C270 uses its stable /dev/v4l/by-id path on the desktop. Workers emit
JPEGs in memory; streams are not automatically recorded or sent to an LLM.
Robot image header timestamps must advance. State reports age since receipt at
the gateway; this is not a calibrated sensor-to-display latency measurement.
Frames older than three seconds are rejected by the image endpoint and dimmed
with an explicit status in the UI. Disconnect closes workers and the SSH session.

This is camera monitoring, not a commissioned physical robot mission executor.
Neither worker creates ROS publishers or sends base/arm/gripper commands. The
worksheet, navigation/map view, and guarded hardware skill adapter remain separate
integration work. Do not expose this unauthenticated prototype beyond the trusted
local network.

ROSOrin room map and navigation (Nov 22)
--------------------------------------
Open accountable_drone_agent_ros2_v3.html?robot=rosorin on the same gateway.
Connect map, then Start room mapping. This launches only SLAM and managed Nav2
nodes using existing LiDAR, odometry and TF; it does not relaunch robot drivers
or move the base/arm. The initial map covers what the stationary LiDAR sees.
Tap known free space or enter map-frame X/Y and heading, then Preview path.
ComputePathToPose returns the actual Nav2 path, drawn in purple. No navigation
goal is sent by Preview. Paths are rechecked against map updates; occupied/unknown paths, stale sensing, moved start pose and old
previews prevent Navigate. Refresh the preview when requested.

Navigate requires a separate click and the room/pose/arm clearance checkbox.
A minimal Nav2 behavior tree replans at 1 Hz and follows the path. Controller
velocities use an isolated topic and pass through an onboard relay only while
this UI goal is active, with fresh pose/LiDAR and UI heartbeat (3 s limit).
Speed is capped at 0.08 m/s and 0.3 rad/s. Stop cancels this UI goal and sends
zero velocity; Disconnect also stops the adapter and its managed nodes.
This is not a hardware emergency stop and does not arbitrate other joystick or
application controllers. The provisional 0.70 x 0.50 m footprint must be checked
against the actual chassis and extended arm before movement. Initial integration
was verified with stationary SLAM and real path preview, not physical driving.

navigation.json is the robot adapter profile: SSH host, sourced ROS environments,
frames, scan/map/odom topics, isolated Nav2 output, hardware velocity topic,
footprint, limits and timeouts. Camera bindings remain in cameras.json. No YOLO,
speech, autonomous exploration, map persistence or chat-mission execution is
added by these controls. Existing arm experiments and drone plans are separate.

HTTP API: GET /api/robot/navigation/state and /map.png;
POST /api/robot/navigation/{connect,disconnect,start_mapping,preview,navigate,
cancel,heartbeat,initial_pose}. Preview takes {goal:{x,y,yaw}}; navigate takes
{preview_token,ready_confirmed:true}. Initial pose is for an existing loaded map,
not live SLAM. Sources and bindings are server configured, never supplied by a
browser command. All command routes reject cross-origin browser requests.

ROSOrin mission chat (Nov 22)
----------------------------
The robot workspace now has a bounded text-command interface below the map.
Examples: "connect map", "scan room", "go to x=0.5, y=1.0, heading=90",
"preview path", "navigate to selected target", "status", "stop".
Coordinates are map-frame metres; heading is degrees. Selecting a target in
chat updates the map fields and requests a preview only. A navigation request
in chat also previews first. Start selected route is a separate explicit button,
enabled only for a matching fresh preview, live navigation services/sensing,
and the clearance checkbox. Both map and chat Start controls use the same
validated navigation API. Nav2 may replan en route; it does not rigidly replay
an obsolete polyline. Failed previews are shown in chat as well as on the map.

This command interface uses a strict local parser, not an LLM. Unsupported
commands request a supported form rather than inventing robot actions. It does
not yet support object-name destinations, camera/VLM grounding, speech, turns,
free-form multistep missions or autonomous exploration. No physical navigation
was triggered during UI verification.

Visual mission interpretation and shared provider settings (Nov 22)
-----------------------------------------------------------------
Robot chat now reuses the drone workspace's actual LLM settings controls:
OpenAI/Gemini, editable model, API key, remember-in-this-tab and forget keys.
There is one credential state, not a second independent robot key store.
The scripted drone compiler fallback is not used for visual robot missions.

Free-form text can be compiled by the chosen LLM into a strict FIND_AND_STOP
specification preserving target description, scene references, bypass side,
initial robot reference frame, skill sequence and stop condition. Unsupported
requests require clarification. Interpretation alone cannot authorize motion.
Existing coordinate commands still use the local bounded interpreter.

IMPORTANT: this is a human-assisted visual mission workflow, not autonomous
RGB-D grounding. The LLM receives mission text, not camera images. It has not
identified or localized the box, obstacle or cube. The existing RGB-D observer
still labels depth registration unverified. A human must confirm scene
references, select a bypass waypoint on the requested side and review the
actual Nav2 path. Side validation checks the waypoint against the initial
robot heading; it does not guarantee topological right/left passage around
the obstacle. On verified waypoint arrival navigation ends, and the user must
confirm the target in a live robot camera with fresh stationary odometry.
Only then is COMPLETED_HUMAN_VERIFIED recorded. Missing target, stale sensing,
ambiguous references or navigation failure do not become mission success.

Autonomous visual grounding, depth obstacles in costmaps, geometric side-route
constraints and autonomous search remain unimplemented. Do not describe the
example red-cube mission as fully autonomous or hardware validated. No physical
robot motion or paid LLM request was made during these UI/contract tests.

Arrival tolerance updated to 0.05 m and 5 degrees, including the Nav2 goal checker
and future adapter arrival verification. DWB stopped-speed threshold is 0.02 m/s.
The UI reports live position and heading error; these are map-frame estimates,
not externally measured physical accuracy. Tighter arrival was configured and
read back while idle; physical precision has not been tested by the agent.

SPEAK skill (Nov 22)
-------------------
Chat commands: Say "Hello", Speak: I found the red cube, Stop speaking,
Speech status. Text stays literal, with case/punctuation preserved; it never
becomes a shell command or a navigation instruction. Requires no LLM key or
map connection. Limit: 500 printable characters, one speech job at a time.

speech.json configures SSH host, voice en-us, rate 155 words/minute, playback
limit 35 seconds, and ALSA pulse with a per-process PULSE_SINK selecting the
USB PnP Audio Device. No system audio defaults, volume or other robot audio
services are changed. espeak-ng synthesizes audio and aplay plays it on the
robot; this is not browser text-to-speech. The remote worker has no ROS imports
or motion interface. Text travels as JSON stdin and is not stored in the job
state. Closing stdin cancels playback. Stop speech stops only this app's job.

GET /api/robot/speech/state; POST /api/robot/speech/say {text:string};
POST /api/robot/speech/stop {}. Same-origin command checks and bounded bodies
apply. PLAYBACK_COMPLETED means the audio process finished successfully;
it does not prove a person heard the speaker. Errors appear in chat.
Optional arrival/failure announcements are off by default and can be enabled
with the chat checkbox. They announce controller status, not unverified cube
findings. Playback was tested on the robot USB output without base/arm motion.

2026-11-23: bounded occluded-object search (object-search-v7)
----------------------------------------------------------
Use the ROSOrin workspace chat: "There is a red cube behind the obstacle in
front of you. Can you find it?" Shared Gemini/OpenAI settings are used for
mission compilation and camera-image interpretation. Coordinate and speech
commands retain their local parsers. No robot movement starts on Send.

The LLM proposes {spec, tree}. The server validates the graph against a
restricted search skill/control-flow contract, then interprets that actual
graph. The current contract deliberately supports only RED_CUBE / BEHIND /
OBSTACLE_AHEAD, one unambiguous reference obstacle, 1-3 visited viewpoints,
and 30-180 seconds. This is constrained LLM planning, not an unrestricted
robot-program generator. Unsupported or ambiguous requests require clarification.

Execution: OBSERVE_RGBD -> RESOLVE_REFERENCE_OBSTACLE -> Fallback(
VERIFY_TARGET, BoundedSearch(SELECT_VIEWPOINT, VALIDATE_PATH, NAVIGATE,
OBSERVE_RGBD, VERIFY_TARGET)) -> STOP_AND_VERIFY_STATIONARY -> REPORT_WITH_EVIDENCE.
Failures stop and request help; missing stop feedback yields STOP_UNVERIFIED.
The initial robot pose anchors "behind" throughout execution. User object
location is a prior, never an observed fact. Candidate side viewpoints come
from measured obstacle geometry; the LLM never supplies robot coordinates.
Nav2 must supply a fresh path through mapped free space, with conservative
whole-footprint clearance and the selected-side constraint. Inaccessible
candidates are rejected; the alternate side can be tried within the budget.

Search uses /depth_cam/rgb0/image_raw, its CameraInfo, and
/depth_cam/depth0/points (configured under search_sensors in navigation.json).
The onboard read-only observer projects measured point-cloud points into RGB
using camera intrinsics/distortion and timestamped TF; it does not assume that
RGB and depth pixels are aligned. RGB/cloud timestamps must agree within
120 ms. A VLM supplies only a normalized image bounding box and semantic
confidence. Onboard checks require red pixels, consistent measured depth,
small-object dimensions, and confirmation in a second newer RGB-D observation.
The target must lie in the behind-region of the original reference obstacle.
Successful navigation alone cannot complete the search.

Managed Nav2 local/global costmaps include the depth point cloud as an obstacle
source, in addition to LiDAR. RGB-D/scan/odometry/localization freshness,
selected-side path/pose constraints, UI heartbeat, and time/viewpoint budgets
are checked during execution. A search owns this UI's navigation until it
ends or is stopped. Run search requires a separate physical-clearance review;
the provisional footprint and extended arm still need hardware commissioning.
Do not use an unrelated teleoperation controller concurrently.

Endpoints: /api/robot/search/{contract,state,prepare,start,heartbeat,vision,cancel}
and /frame.jpg?id=... . SearchManager owns the executor; internal remote worker
RPCs scene_snapshot, ground_target, search_path_check and search_mode are not
exposed through the normal navigation HTTP command whitelist. The browser
that starts a search owns a transient heartbeat lease and handles VLM requests.
Camera snapshots are sent to the selected LLM provider for visual verification.
No API key is stored in search state. Save search session downloads the source,
mission, proposed/validated tree, node states, validation, trace and outcome as
JSON. JPEGs and heartbeat leases are excluded; the current key is redacted.
Frames remain in bounded gateway/onboard memory rather than session exports.

Verification: 24 new controlled search, camera-projection, and interface tests;
10 existing robot interface tests; 70 existing drone tests; existing JS chat,
route-readiness and visual-mission tests passed. Fixtures cover either side,
blocked paths, absent/ambiguous targets, fixed reference frames, stale sensing,
stop verification, malformed trees, depth registration, image proxy payloads,
lease checks and navigation ownership. No paid LLM request or physical search
was run during this change: robot 192.168.1.177 was offline. Camera calibration,
TF, depth obstacle layers and physical footprint must be verified on the robot
before claiming successful real-world search. Earlier human-confirmation-only
visual workflow notes above describe the previous implementation.

Follow-up: synchronized RGB/cloud buffering now selects a matching fresh pair rather than comparing only the latest messages. Run preflight reports synchronized-pair availability. Side NAVIGATE goals use an inward 90-degree heading from the initial robot frame (+90 right, -90 left); the tree displays its argument rules and resolved map coordinates/heading. The specific failed skill reason is preserved in the outcome. Two added regressions verify delayed-frame pairing and heading transformation.

object-search-v8: fixed the browser heartbeat payload to contain exactly mission_id and lease_token (the start response also contains status, which must not be forwarded). Protected the new lease from state responses requested before Start. Heartbeat rejections are visible in chat. test_search_ui.cjs executes the shipped browser module with controlled HTTP responses and checks start, accepted heartbeats, stale polling and terminal lease cleanup; it never commands hardware.

Stationary sensing recovery: a missing synchronized pair now waits up to five seconds only while fresh odometry confirms zero velocity, no active/pending navigation, and connection, LiDAR, localization and UI heartbeat remain healthy. Moving sensing loss still fails immediately; persistent stationary loss is bounded. WAITING_FOR_SENSING/SENSING_RECOVERED are recorded. Live read-only route previews on Nov 23 returned two right-side centerline routes, but the conservative circular full-footprint check rejected occupied and unknown cells, including near the starting pose. This is not verified physical-route clearance; do not claim navigation is ready solely because Nav2 returns a path.

object-search-v9: search/normal-navigation alignment and live viewpoint preview
----------------------------------------------------------------------------
The additional search check no longer wraps the configured 0.70 x 0.50 m
rectangular footprint in a 1.13 m diameter circle. It checks the padded body
rectangle across translation and interpolated heading changes, using fresh
Nav2 global-costmap lethal cells rather than the raw SLAM map. Inflation costs
are not counted as additional physical obstacles (Nav2 still applies them).
The static layer now clears cells under the configured robot footprint,
consistent with the obstacle layers; no exterior obstacle is erased by search.
The footprint remains provisional and is not a substitute for arm/body review.

Policy matches normal Nav2 operation: the route centreline must be mapped free
(apart from unknown cells already under the initial body); observed obstacles
cannot intersect the swept body. Unknown peripheral cells are reported, rather
than equated with occupied cells. They are not evidence of free floor. The
local costmap retains normal obstacle handling, RGB-D/LiDAR freshness checks,
footprint collision critic and velocity/heartbeat gate. This policy therefore
requires the explicit room/arm clearance review in the UI. It is not a claim
that the entire swept footprint has been mapped free. The global costmap tracks
unknown space; the rolling local map uses the normal free-background policy.

Preview search viewpoints invokes /api/robot/search/preview with only
preferred_side=AUTO|LEFT|RIGHT. It captures the measured reference, computes
viewpoints, requests Nav2 path previews and validates server-owned route poses
bound to preview tokens; it never enables search mode or sends NavigateToPose.
The pane lists PASS/BLOCKED, target coordinates, heading, and the first blocking
cell or unknown peripheral-cell count. The map is set to a passing route when
one is available. Run still replans and revalidates before issuing movement.
Ordinary SLAM map updates during planning are accepted only when the route
remains free in the current map; a changed/occupied path is rejected.

Live stationary verification on Nov 23: the app preview returned PASS for both
right-side routes and BLOCKED for both left-side routes. The right-side target
heading was about 94 degrees in the current map frame (90 degrees inward from
the starting heading). This verifies planning/clearance and UI integration,
not physical navigation or completed target search. No movement or paid LLM
request was issued during this change. Tests also cover rectangular versus
circular clearance, arm and turning collisions, occupied/unknown cells,
Nav2 cost conversion, preview-token binding and read-only preview operations.

Final v9 verification: 50 robot tests and 70 drone tests passed, along with the
JS search start/heartbeat/stale-poll/route-selection checks and existing chat,
route-readiness and visual-mission regressions. Three consecutive live RIGHT
previews each returned two passing routes (6/6); their paths also passed the
requested-side constraint. The app's AUTO preview displayed RIGHT PASS/PASS,
LEFT BLOCKED/BLOCKED and selected a passing right target on the map. Costmap
startup returns under the initial footprint are rechecked at most four times
while stationary (WAITING_FOR_COSTMAP); persistent collisions remain failures.
The checker is re-run before movement. Private local diagnostic output is in
/tmp/rosorin_search_route_preview_runs.json and /tmp/rosorin_search_routes_v9.png.
These outputs are stationary planning evidence, not hardware execution success.

object-search-v10: adaptive loop, explicit scan recovery, folded-arm footprint
---------------------------------------------------------------------------
This replaces the v7-v9 fixed viewpoint pass. The constrained LLM proposal must
now include the adaptive contract returned by /api/robot/search/contract:

Sequence OBSERVE_RGBD, RESOLVE_REFERENCE_OBSTACLE,
  Fallback VERIFY_TARGET,
    BoundedSearch [OBSERVE_RGBD,
      Fallback VERIFY_TARGET,
        Sequence SELECT_VIEWPOINT, VALIDATE_PATH, NAVIGATE,
                 OBSERVE_RGBD, VERIFY_TARGET,
        Sequence SELECT_SCAN_HEADING, VALIDATE_ROTATION, ROTATE_RELATIVE,
                 OBSERVE_RGBD, VERIFY_TARGET],
  STOP_AND_VERIFY_STATIONARY, REPORT_WITH_EVIDENCE.

The actual graph is interpreted, including its LLM-selected IDs. It remains a
locally constrained skill/control-flow contract, not unrestricted LLM planning.
Regenerate the mission once after upgrading from the older contract. Idle UI
shows the supported loop contract, explicitly labelled as not an LLM mission.

Each iteration obtains a fresh scene, verifies the target, tries new measured
side/staging viewpoints, and can fall back to a 30-degree scan turn. Rejected
path candidates can be reconsidered against fresh sensing; visited and failed
navigation destinations are not selected again within 15 cm. Successful visited
viewpoints, navigation attempts, scan turns and iteration count are distinct.
The initial pose/reference obstacle remain fixed for the BEHIND relation.
Budgets: mission max_viewpoints=1..3 navigation attempts, at most 3 scan turns,
at most 2 consecutive stationary refresh rounds, at most max_viewpoints+4
iterations, and the original 30..180 second mission deadline. Persistent unsafe
routes/turns, sensor failure, cancellation or exhausted budgets stop safely.
The UI shows iteration/navigation/scan counters; logs retain up to 1,000 events.

Scan execution uses a server-owned preview_rotation with current XY and a
bounded relative heading. A pure turn checks the complete observed-obstacle
footprint sweep immediately before execution. NavigateToPose/FollowPath performs
the turn through the managed controller; the hardware velocity relay enforces
zero linear X/Y and angular speed <=0.15 rad/s for rotation-only previews.
Translation during search is capped at 0.03 m/s; normal manual navigation keeps
its configured 0.08 m/s cap. Scan validation cannot be bypassed by the loop.
preview_rotation remains internal RPC; /api/robot/search/preview_scan is a
read-only public preview and never sends NavigateToPose. A physical Run remains
explicit and requires room/arm/scan-turn clearance review.

Camera freshness now separates stationary synchronized image/depth pairing from
motion-stream freshness. Stationary visual grounding still requires a matched
fresh pair. During motion, raw RGB/cloud receipts must stay within 1.5 seconds;
pixel pairing is not needed by Nav2 point-cloud obstacle avoidance. Persistent
loss stops the worker's velocity gate. A managed navigation interruption due
to a transient depth gap can stop, verify stationary, reacquire sensing and
return control to the search fallback. Other fatal guard failures still abort.

Footprint root cause: the previous 0.70 x 0.50 m provisional extended-arm
rectangle was being used even though the user confirmed the physical arm was
folded close to the chassis on Nov 23. Read-only URDF collision-mesh/TF bounds
were approximately X[-0.143,0.144], Y[-0.106,0.106]. /joint_states comes from
joint_state_publisher, so its pose is not treated as independent physical arm
feedback. The user confirmation is required evidence for using the compact
profile. The selected COMPACT_FOLDED profile is 0.40 x 0.32 m, with margin around
those bounds. The EXTENDED profile remains available. Select it before extending
the physical arm. No arm servo command is issued by changing a profile.

The UI profile control calls /api/robot/navigation/footprint_profile with a
supported enum and arm_pose_confirmed=true. Only idle updates are permitted.
The worker publishes the polygon to both Nav2 footprint inputs and blocks Run
until both published footprints acknowledge the expected padded dimensions.
Profile changes invalidate previews and cached costmaps. Default profile in
navigation.json currently reflects the user's folded-arm confirmation.

Another corrected mismatch: NavFn/global-grid waypoint orientations are not a
certified motion trajectory for this holonomic base. Translation preflight now
checks known-free global route centres and the configured start/goal footprints.
Nav2's explicitly configured DWB ObstacleFootprint critic checks actual candidate
motion trajectories; do not claim global preflight certifies all swept space.
Pure scan turns have an enforced in-place trajectory and retain the full sweep
check. Nav2 global costmap is the collision source, with lethal cells separated
from inflation costs; unknown peripheral floor remains subject to live local
sensing and human clearance review. Observed endpoint collisions and unknown
route centres remain rejection conditions. Hardware footprint remains an
operator-confirmed model, not a physically measured calibration certificate.

New tests include blocked-route -> scan -> refreshed observation -> new route ->
navigation -> verified target, target found during scan without translation,
unsafe scan rejection, recovery from fresh map data, failed-navigation recovery,
finite search budgets, no repeat visits, stale sensing, in-place velocity gate,
footprint confirmation, and global-yaw-versus-controller-trajectory semantics.
test_search_integration.py runs the actual manager, adapter, lease and BT graph
with fake ROS transport/vision; it is not physical-robot or paid-provider testing.

Final v10 validation (Nov 23): 66 robot-control and 70 drone Python tests passed;
search UI, navigation chat, route readiness and visual mission JS checks passed.
The stalled Aurora RGB-D driver was restarted alone, preserving its arguments;
robot and workspace camera feeds and synchronized RGB-D recovered. No motor,
arm, LiDAR or robot bringup restart was performed. Final stationary live previews
accepted right_adaptive_3 and right_adaptive_4, rejected three occupied goals,
and accepted the swept 30-degree right scan. These previews commanded no motion.
No physical search or paid LLM mission generation was executed during validation.
Read-only previews hold exclusive navigation ownership to avoid replacing an
active mission preview token. Refresh v10 and prepare a new mission to use the
new bounded-search BT contract; older prepared trees retain their old structure.

v11 (Nov 25): adaptive viewpoint candidates now include poses 0.35/0.65 m past
the measured far edge, aimed into the behind-obstacle region. Executor and UI
prefer validated reveal poses over side staging; all route/footprint checks
remain required. Preview labels distinguish reveal and staging destinations.
Run readiness now states each blocker. Terminal missions offer Prepare again,
which reuses the specification/proposed tree through normal prepare validation,
resets clearance consent and requires no provider call. A successful preview
alone never authorizes Run. Stationary observation retries future-TF errors for
at most two seconds with fresh safety checks; it does not substitute latest TF
for timestamped transforms or hide unrelated errors. Focused regression suite:
38 Python tests plus search UI, navigation chat, readiness and mission JS checks.

v12 readiness repair (Nov 25): inherited SLAM settings rebuilt maps at 10 Hz
and accepted stationary scans. Managed parameters now use map_update_interval=1,
transform_publish_period=.05, minimum_time_interval=.2, minimum_travel_distance=.05,
and minimum_travel_heading=.05. Sensor freshness limits remain unchanged.
Run requires 2 seconds of continuously passing UI preflight; a failed check or
polling gap resets that interval immediately. Clearance consent remains required.

The Aurora PointCloud2 is 8,192,000 bytes. An onboard 12-second comparison received
96 reliable clouds (maximum gap .165 s), but no best-effort clouds; depth images
continued arriving. Observer cloud subscription now uses RELIABLE, KEEP_LAST(1).
Nav2 consumes /agent_ui/search/depth_points: XYZ only, one representative per
occupied 2.5 cm camera-frame voxel, preserving the source timestamp/frame. All
finite source points within 4.5 m are considered, including those omitted by the
separate grounding sample cap. RGB-D grounding retains the full source cloud.
Tests cover padding, voxel coverage and large-cloud coverage beyond that cap.
Do not replace the transport fix by accepting stale depth/localization.

The camera-only process was restarted with matching supported ir_fps=10 and
rgb_fps=10 overrides; original argv is backed up onboard in
/tmp/agent_ui_aurora_before_v12.json. No motor, arm or LiDAR restart was performed.
These camera rate overrides apply to the current process; original robot bringup
files were not modified. After transport repair, 40 half-second live samples all
passed RGB-D and localization; maximum cloud age .168 s. Independent compact
cloud probe received 59 messages in 8 seconds, maximum gap .146 s, 7,680-byte
latest message. No search/motion was executed. Prepared mission preserved.

v13 navigation repair (Nov 25): the failed hardware trace showed a changing
NavigateToPose route rejected by the selected-side guard. A later move incorrectly
accepted the previous action's cached ARRIVED while physically far from its new
goal. The trace is preserved in session_logs/rosorin_turnback_20261125.

Search now sends the validated preview path directly to the Nav2 FollowPath
action with controller SearchFollowPath. It does not globally replan inside that
action; local ObstacleFootprint checks remain active and a controller failure
returns to the bounded search for a fresh plan. The normal manual navigation
controller retains its alignment settings. The dedicated holonomic search
controller disables PathAlign/GoalAlign heading preferences, adds Twirling cost,
and uses 21 angular samples; RotateToGoal still handles the final observation
heading. This avoids preferring rotation toward grid path tangents in transit.

Each navigation request returns a unique action_id. Arrival requires that ID,
ARRIVED, no pending/cancelling action, fresh pose/connection, and measured goal
position within .05 m and heading within 5 degrees. Old action callbacks cannot
overwrite a newer result. New actions wait for cancellation to settle. Scan turns
ignore unrelated /plan messages and stale global paths, while keeping the pure
rotation sweep and runtime pose/sensor/side guards. A pending cancel at zero
instantaneous velocity does not qualify as a verified stop. Event payloads are
copied so earlier iteration visit lists cannot mutate after later successes.

Regression tests exercise cached ARRIVED -> current NAVIGATING -> verified
arrival, matching action with wrong pose, stale pose/heading/identity, scan versus
old global plan, cancellation acknowledgement, and immutable visit history.
No physical navigation or search was executed as part of this repair.

Further v13 stationary/observed-run findings: a user-started run after loading
FollowPath held its initial heading during lateral travel but stalled on progress
before the reveal viewpoint. Its scan arrival was correctly matched to current
action/pose, with no falsely completed viewpoint. The failed follow-up trace is
saved alongside the prior trace. Intermediate adaptive STAGING poses now hold
the mission-start heading rather than turning inward before clearing the box.
REVEAL destinations retain their look-behind heading. Transit checks now sweep
the actual configured rectangle along the route at starting heading, followed
by a destination turn, instead of accepting only centres/endpoints. The exact
same search_route_poses contract creates the FollowPath goal. Live DWB footprint
checks remain responsible for actual trajectories; no collision guard is removed.
Physical search completion is still unverified; do not describe this as a
successful hardware mission.

v14 motion refinement (Nov 25), superseding v13 holonomic transit: user reported
sideways skidding and requested the smoother previous motion behavior. Installed
original nav2_controller_dwb.yaml had min/max_vel_y=0; the search profile had
introduced strafing. SearchFollowPath is now forward-only: vx 0..0.03 m/s, vy=0,
angular limit .2 rad/s, linear acceleration/deceleration .08 m/s^2 and angular
.3 rad/s^2. PathAlign is restored to 32 for forward steering, GoalAlign remains
zero to avoid steering toward the final view before arrival; Twirling scale=1.
The search velocity gate rejects sideways/reverse transit requests rather than
silently modifying a collision-checked trajectory. Scan linear output stays zero.

search_route_poses now produces forward legs and explicit corner/final turns;
the identical sequence is swept in preflight and submitted to FollowPath.
Intermediate staging destinations retain mission-start heading at arrival;
reveal destinations look behind the obstacle. Actual DWB trajectory collision
checks remain active. Hardware smoothness has not been certified by stationary
previews or software tests.

RGB-D pairing now selects a fresh synchronized buffered cloud whose timestamped
map transform is already available. A newer cloud with unavailable future TF is
skipped; latest-TF substitution and stale-frame acceptance are not used. Tests
cover delayed TF, no available TF, and freshness expiration.

Camera raising: installed pro/depth_camera.urdf.xacro fixes camera_connect_joint
to arm link4. There is no independent camera lift joint. The current UI controls
base navigation and read-only cameras; it does not command the arm. Published
joint-state defaults have not been established as measured physical feedback.
No arm movement, camera-height change or claimed calibration was performed.

v15 reference clarification (Nov 25): ambiguous measured obstacle clusters remain
ambiguous; the system no longer leaves the operator without a clarification UI.
Choose reference obstacle obtains numbered depth clusters, distance/lateral
position, top view and a camera snapshot. POST reference_options accepts {},
select_reference accepts only capture_id/candidate_id from that capture. No
coordinates or fabricated geometry can be submitted. Both operations are idle
only and never issue navigation or arm commands.

Choices are bound to the prepared mission and expire after 120 seconds. Selection
requires robot motion below .05 m/.1 rad since capture and a matching fresh depth
cluster. The selected cluster is matched again when previewing/executing; changed
or non-distinct matches fail closed. Selecting prepares the same mission again,
clears UI clearance consent, and logs HUMAN_REFERENCE_SELECTED. Exact retries
retain the choice; a changed mission clears it. Known reference ambiguity blocks
Run until selection. Camera snapshots stay in the local gateway, with no provider
call needed for reference clarification.

v16 motion rollback (Nov 25, explicitly requested): default search_motion_profile
is LEGACY_NAV2. This restores the earlier app DWB FollowPath profile reached via
NavigateToPose and its original app acceleration/alignment settings, removing
the dedicated SearchFollowPath profile from execution. The earlier app profile
(not raw vendor YAML) uses max linear .08, max angular .3, linear acceleration .2,
angular acceleration .5, PathAlign=32, GoalAlign=24 and no Twirling critic. Existing
search relay cap .03 was present before today's experiments and is preserved.
Known-free centres and endpoint footprint preflight replace experimental explicit
corner/endpoint turn sequencing; DWB ObstacleFootprint still checks actual motion.
Rotation-only scans retain sweep checking. The forward-only profile remains
available as FORWARD_ONLY in configuration but is not the default or active path.

Reliable depth reception, compact Nav2 depth feed, time-matched camera transforms,
action-specific measured arrival checks, cancellation acknowledgement, human
reference choice and live side guards are retained. Today's files were saved in
robot_control/backups/20261125_before_motion_restore before changing them. No
exact dated Nov 24 snapshot exists locally or in available GitHub history; GitHub
latest snapshot Nov 16 predates navigation_worker.py. This is the earlier app
configuration reconstructed from the pre-today session record, not a claimed
byte-for-byte dated rollback. Hardware motion is not executed by deployment.

v17 goal-based navigation simplification (Nov 25, explicitly requested): search
and manual navigation now use the same NavigateToPose/DWB pipeline and configured
.08 m/s cap. Removed the extra .03 m/s search relay cap. The agent supplies the
selected map x/y/yaw and monitors the current action's measured arrival. Translation
previews report Nav2's planner result without a separate agent swept-turn/path
checker. Search no longer injects obstacle-side corridor constraints or cancels
Nav2 replans based on an agent-computed side boundary. Preferred side selects
viewpoint goals, not a hard constraint on the route Nav2 may take. A strict route
exclusion would belong in Nav2 costmaps/planner constraints, not a competing
agent controller. Safety freshness, heartbeat stop, footprint acknowledgement,
Nav2 live obstacle avoidance and final target evidence remain. Explicit scan
turns still validate their in-place footprint sweep and block translation.
This supersedes the v16 note about preserving the .03 m/s search cap.

Object search v19 — SCAN_RELOCALIZE recovery
The inspectable tree now has a single bounded recovery branch after an approach
(selection, planning or navigation) fails. Stop and verify stationary, save the
recovery-start heading, then visit heading offsets +45, 0, -45, 0 degrees. Thus
both extremes refer to the same starting heading and every leg is at most 45deg.
Each leg requires a fresh rotation-only preview and footprint sweep; the velocity
relay disables translation. Measured heading must be within 5deg, and base drift
must stay within 5cm. The original mission anchor and preferred side are retained.
After the sweep, require a new map message plus fresh map/costmap/localization
stable for 2 seconds, within a 10-second verification window. Recheck the same
obstacle from fresh depth, discard the old plan and SELECT_VIEWPOINT anew. A scan
helps observation; this does not prove globally correct localization or resolve
an ambiguous reference. If localization is unavailable to validate a safe turn,
wait/stop; do not rotate blind. User cancellation and stale-sensing safety stops
do not enter this branch. Recovery runs at most once per mission, and all travel
attempts and scan time count against the existing mission budget. A fresh prepare
is required because old LLM tree proposals have different structure. Reconnect
and restart mapping to load new onboard scan limits/map update counters. No arm
movement is involved. Hardware motion has not been verified by software tests.

Object search v20 — consecutive recovery budget (supersedes v19 one-time limit)
Allow three consecutive SCAN_RELOCALIZE recoveries while trying to reach a
viewpoint. A verified arrival resets that counter. A later search viewpoint can
therefore recover again. Retain the existing up-to-three REACHED viewpoint budget;
failed drives are counted separately, with at most four attempts per reach stage
(initial drive plus three recovery drives). All actions consume the mission's
existing deadline, currently at most 180 seconds. The tree shows each recovery
branch and traces log consecutive/total recoveries and arrival resets. No cube
verification occurs before arrival. No battery-based budget is claimed: battery
reserve is not integrated into this robot search contract yet. Longer missions
still require a separate extension of the mission time/viewpoint schema.

Native navigation v1 — default backend NATIVE_TEB
The UI now submits destinations through the manufacturer's
/navigation_controller/set_pose (interfaces/SetPose2D), using degrees for the
native yaw field. Native rotation shim + TEB, velocity smoother and AMCL replace
the app's DWB controller. OpenClaw is not required or launched. The room map
preserved from the successful native trial is bundled in maps/native_room.*;
native_initial_pose is the last verified pose from that trial. Start native
navigation can load this saved map in SAVED_MAP mode; LIVE_SLAM is now the default and builds a new
room. A changed room/physical pose needs an updated map/initial-pose workflow.
The legacy DWB code remains available only through configuration.

The source vendor launch/controller files are left untouched. A temporary launch
uses the native implementation with the tested low-speed settings, actual robot
footprint, 5cm/5deg arrival checks, and a small TEB penalty margin appropriate for
8cm/s. Its smoothed velocities are explicitly remapped into the existing bounded,
heartbeat-gated relay; there is no direct native output to /cmd_vel that bypasses
the gate. Native action UUID/status, not the uncorrelated reach_goal Boolean,
controls completion. A native bridge wrapper removes the vendor demo callback's
36-second default-goal publication. User Stop cancels the native Nav2 action and
publishes zero. Onboard events are retained by the gateway.

Collision avoidance uses native LiDAR costmaps, matching the successful trial.
RGB-D remains required for cube/reference observations, not obstacle marking in
this backend. Depth obstacle costmaps are explicitly reported disabled; do not
mistake fresh RGB-D recognition for depth-based collision avoidance. Human arm/
room-clearance confirmation remains required. Profile changes must be applied
before starting native navigation so TEB's footprint model stays consistent.
Stationary scan recovery waits for refreshed native costmaps and fresh stable
localization; the saved static map need not republish a new message.

Connect map -> Start native navigation -> preview/review -> authorize movement.
The backend cannot run beside another navigation stack. No movement is issued
on Connect, Start, or Preview. Navigation service and loaded backend/controller
are exposed in robot state. Config/helper/map data travel over SSH stdin rather
than oversized command-line arguments. Reconnect after backend/code changes.

Live SLAM default (2026-11-25)
-----------------------------
mapping_mode=LIVE_SLAM starts the installed async SLAM Toolbox using the robot's
SLAM parameters, alongside the native set_pose/rotation-shim/TEB navigation stack.
AMCL, map_server, the bundled room snapshot and preset initial pose are not used
in this mode. Startup is stationary; the native bridge waits for Nav2 rather
than AMCL. Each restart starts a fresh mapping session; map persistence and
semantic obstacle-memory correction across loop closures are not implemented.

SELECT_VIEWPOINT now starts with nearby STAGING candidates, maintaining the
mission-start heading. The first move must be <=0.85 m from the current pose;
if no staging route passes live clearance checks, it does not fall back to a
distant REVEAL destination. After measured arrival and refreshed observations,
subsequent selection prefers a reveal viewpoint. The recorded overshoot scene
now selects a first destination about 0.50 m away rather than 1.13 m away.

Refresh the UI, Connect map, then Start live SLAM + navigation. Preview the
selected target and authorize movement separately. Fresh transforms are not
proof of correct localization; physical mission completion still requires
measured arrival and target evidence.

Native navigation ownership
---------------------------
During a native action, the app no longer pauses/cancels for its own TF, LiDAR,
odometry, RGB-D freshness, or obstacle-side checks. Native Nav2 owns navigation
and its SUCCEEDED result determines navigation completion; the app does not
overrule it using a delayed pose copy. User Stop, connection heartbeat, velocity
bounds and mission deadlines remain. Observation and target-verification skills
still require sensing when invoked after navigation.

Native failure -> mission replan (2026-11-25)
-------------------------------------------
The native NavigateToPose tree replans paths at 1 Hz but has no internal
spin/backup/wait recovery loop. A controller failure ends the action and is
reported to the mission agent. The native progress checker uses 5 cm of
translation within 15 seconds, replacing the vendor 50 cm/10 second threshold.
This is Nav2 supervision; app TF/sensor gating remains disabled during motion.

The explicit recovery tree retains SCAN_RELOCALIZE after failed navigation:
stop -> stationary +/-45 degree scan -> refresh observations and confirm the
same reference obstacle -> SELECT_VIEWPOINT -> VALIDATE_PATH -> NAVIGATE.
The failed target is excluded and recovery remains bounded to three attempts.
Native Nav2 returns controller failure promptly; app sensor/localization gating
remains disabled during navigation. Refresh and prepare a new mission after
this tree-contract restoration.

Human-confirmed search viewpoints (2026-11-26)
---------------------------------------------
Every SELECT_VIEWPOINT in the live robot adapter stops and waits for a fresh
map target and heading chosen by the user. Tap the map, edit Heading, then
choose Use orange target and heading for search. The orange direction line
shows the selected heading. Confirmation previews the route, submits a
mission/request-scoped goal, and navigation uses those exact coordinates.
Invalid routes ask again, without automatic scan or movement. Subsequent
viewpoints need new confirmations; old responses cannot authorize a new goal.
The existing SCAN_RELOCALIZE recovery branch is retained. User waiting counts
toward the existing mission deadline, and Stop/UI-heartbeat cancellation still
works while waiting. Automatic preview suggestions are advisory only.

Plan timestamp diagnosis and launch fix (2026-11-26)
--------------------------------------------------
The vendor navigation_base.launch.py overrides default_nav_to_pose_bt_xml via
RewrittenYaml, selecting config/navigate_to_pose_minimal.xml after params.yaml
is loaded. That one-shot Sequence produces a single path. TEB uses its header
timestamp, which expires from the transform buffer during longer actions.

Stationary comparison reproduced failure with the actual vendor default after
10.7 seconds and one path. The intended PipelineSequence/RateController tree
produced 13 fresh paths over 13 seconds without that failure. Hardware command
monitoring saw no nonzero wheel commands and odometry translation remained zero.
The fix updates the launch-time rewrite in our temporary launch copy, without
editing vendor files, extending transform history, or altering mission recovery.
Startup refuses an unknown override pattern rather than silently using a
different navigation tree. Evidence: session_logs/plan_timestamp_diagnosis_20261126.

Camera arm search scan (2026-11-28)
After arriving at a confirmed viewpoint, the search first checks its current
camera view. If no target is verified, the visible SCAN_CAMERA_ARM fallback
checks up 20 degrees at center, left 30 degrees, then right 30 degrees from
center. The base remains stopped. The original measured arm pose is restored
before subsequent navigation. Each view runs the same VLM + two-frame RGB-D
verification, including the original behind-obstacle region constraint.

The onboard driver reads actual bus-servo feedback for all five arm joints,
checks published joint states against it, derives the upward wrist direction
from camera TF, and bounds all planned pulses before any movement. Only joints
1 and 4 are commanded; the shoulder, elbow, roll and gripper are unchanged.
A capture must be newer than measured settling. Cancel holds the last arm pose;
it does not initiate a return sweep. Navigation remains blocked while a scan
pose is outstanding. After inspecting clearance, use Restore camera arm to
return to the remembered initial pose. Do not disconnect/restart an interrupted
scan and assume that the physical arm has been restored.

Restart the gateway, reconnect navigation, refresh the page, and generate a new
search tree to load this contract. Existing prepared trees must be regenerated.
The Run clearance confirmation now explicitly includes the camera-arm sweep.
Read-only robot preflight passed; the physical sweep has not been exercised.

Camera-arm skill library and resilient recognition
-------------------------------------------------
The robot skill library is robot_control/skill_library.json, published by
/api/robot/search/contract and displayed under Robot skill library in the UI.
SCAN_CAMERA_ARM inventory mode completes center/up, left/up, right/up captures
and restores the measured initial arm pose. Search mode may stop early once
the target is verified. Invalid individual object claims are rejected without
losing valid siblings. Provider errors/timeouts are logged per capture and do
not cancel remaining views; incomplete recognition is not verified absence.
Motion, feedback, cancellation and connection errors retain stop behavior.

Supervised PICK_OBJECT / PLACE_OBJECT (2026-11-28)
------------------------------------------------
Chat "Pick up the red cube" prepares a read-only preview. The Pick and place
panel explicitly confirms open/approach, close/lift, and visual retention.
"Place the object back" previews a return to the original grasp pose only;
confirm lowering, support before release, visual placement, and arm restoration.
No autonomous base positioning or arbitrary destination surfaces are supported.

manipulation.py runs inside the existing onboard navigation worker. It uses a
single red connected component, calibrated RGB/depth projection, measured-joint
FK and the vendor hand-eye matrix. Unlike the old trial script, it does not add
the experimental 45 mm depth correction to already registered point-cloud depth.
That changed sensing path requires a supervised physical trial; it is not yet
claimed to have reproduced the previous successful grasp. The preview exposes
target coordinates and the image. IK feasibility is not collision checking.

Each phase is token-bound; approach reobserves the cube, previews expire in
30 seconds, unchanged base pose is required, arm motion uses measured feedback,
and browser heartbeat loss or cancellation stops further phases. The gripper
is not automatically opened on faults. The source pose remains reserved until
placement and explicit arm restoration. A persistent robot /tmp lock prevents
fresh pickup/navigation after reconnect during an incomplete manipulation;
operator inspection/recovery is required, never blind replay of saved poses.
No arm or base motion is executed by deployment or tests.

Conditional pickup approach (2026-11-28)
--------------------------------------
"Pick up the red cube in front of you" now exposes a bounded pickup tree.
Reachable targets skip base navigation. A centered, height-compatible target
just beyond reach proposes up to 20 cm forward toward a 26 cm arm-frame
standoff. User can edit the orange target/heading, preview again, and explicitly
confirm route and clearance. Changes beyond 20 cm forward / 3 cm sideways /
8 degrees are rejected by this pickup-only contract. No arbitrary exploration.
Existing Nav2 preview, native navigation and 15 cm / 8 degree arrival tolerances
are reused without modifying controller settings. Thus very short moves may
finish before grasp range is reached. Only correlated ARRIVED triggers a fresh
RGB-D/IK preview; if still out of reach, pickup asks for a new review and never
moves the arm on the old target. No automatic repeated approaches.
The pickup tree is a local, bounded skill contract; no LLM invents coordinates.
Previous navigation/search/camera/speech/place behavior is retained. Files from
before this extension are in backups/20261128_before_pickup_approach/.

Pickup precision and shared mission UI (2026-11-28)
-------------------------------------------------
A real approved 7.2 cm pickup approach completed immediately because it fell
inside the normal 15 cm arrival tolerance. Pickup now explicitly uses its own
Nav2 XML, PickupFollowPath (TEB, 4 cm/s) and PickupGoalChecker (2 cm / 8 deg).
The normal FollowPath, goal_checker and native set_pose path retain existing
settings. Both use the same map, obstacle avoidance and velocity relay. Pickup
sends a correlated NavigateToPose action with its explicit tree, checks measured
arrival within 2.5 cm, then reobserves before any arm action. No global dynamic
parameter changes and no open-loop drive workaround.

There is no separate pick/place panel. The shared mission specification, tree,
route preview, evidence, Prepare again, Run/Continue, Stop and Save controls
show the active mission. Pickup owns the panel until another mission is selected;
search rendering cannot overwrite its tree. Search handlers are restored when
switching back. No new pickup buttons are added to the page.

Automatic pre-close alignment (2026-11-28)
----------------------------------------
The shared pickup flow no longer asks a human to confirm the cube is between
the fingers. After approved approach, measured arm joints and a newer RGB-D
observation must agree with the planned target within 15 mm before automatic
close/lift. Missing/occluded target or tracking failure stops further movement.
This is visual alignment evidence, not a finger-contact sensor. Post-lift human
retention confirmation remains. Tests cover stale frames, target displacement,
and preventing closure after failed verification; physical validation is pending.
The earlier Codex pickup used external-camera inspection and different depth
handling; its success does not establish this new onboard check's reliability.

RETURN_ARM_TO_INIT chat recovery
-------------------------------
Chat "Return arm to init" (or "bring the arm back to init position") directly
requests bounded staged recovery, including from NEEDS_HELP. No new UI button.
Actual gripper position must already be open; the skill never releases an object.
Actual arm feedback determines the path; unsupported poses and low endpoint
clearance are rejected. Each waypoint checks feedback; errors hold measured
joints. Success verifies init before deleting the persistent manipulation lock.
The base stays stationary. Starting mapping remains available while manipulation
is locked so stationary pose feedback can be restored after a gateway restart;
base navigation remains blocked. This endpoint-clearance check is not a full
robot collision model. Recovery uses the staged sequence physically exercised
in this session, with measured-pose bounds.
