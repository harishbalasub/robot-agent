# Room mapping skill

Say: “Map the room and record the objects you find.”

Default: hold the camera horizontal (0 degrees), capture once at the initial position, then choose safe viewpoints preferably 1 metre apart, with 0.75 metre frontier fallback with randomized arrival headings. Native planning validates each goal. Capture up to 5 pictures total (initial position counts), identify objects with the LLM, store observations and show each photo/detection list in chat. Stop earlier if no eligible viewpoints remain; this does not guarantee full room coverage.

Try synchronized depth for 3 seconds at each capture. If unavailable, use a fresh RGB picture and record unlocalized observations with the capture pose. Only measured object positions receive exact SLAM object markers. Existing same-label spatial association reduces duplicate localized markers; it is not visual object re-identification. Database: `session_logs/room_maps.sqlite3`; photos and mission trace: `session_logs/room_mapping_<id>/`.

The camera is set once and held during travel. Run confirms clearance for that held pose. Return to the original pose, then restore the arm when the mission completes. Stop or unsafe state prevents automatic movement. The default count and camera elevation remain configurable in the mission text.

If native Nav2 aborts a viewpoint, confirm the robot is stationary, refresh the map, exclude the failed destination and its 0.5 m neighborhood, and try another candidate. Prefer a direction at least 60 degrees away from the rejected destination when available. Allow up to 10 consecutive native navigation failures without meaningful movement. Reset this counter whenever the measured stopped pose is at least 0.5 m from the previous progress checkpoint, even if the destination was not reached; rotations and small pose jitter do not reset it. The mission deadline still bounds exploration. Failures do not consume the capture/viewpoint count. Stop, connection and arm-feedback errors do not trigger this recovery. Chat reports each native failure and retry. After exhausting candidates or the retry limit, attempt the existing return-to-start procedure; unknown return cells are still rejected.

Loading updates requires restarting the existing gateway and reconnecting the robot adapter; starting live SLAM creates a fresh map. Keep the browser awake for the existing heartbeat and LLM image requests. Physical commissioning is still required.
