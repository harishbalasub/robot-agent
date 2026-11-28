"""Pickup-only geometry and visible execution contract; no controller changes."""
import math
TREE='''Sequence PICK_OBJECT
  LOCATE_RED_CUBE (fresh RGB-D)
  Fallback GET_WITHIN_REACH
    Condition CUBE_IN_GRASP_VOLUME
    RepeatWithHumanConfirmation UNTIL_CUBE_IN_REACH
    Sequence OPTIONAL_BASE_APPROACH
      SELECT_PREGRASP_POSE (suggestion or human map target)
      HUMAN_CONFIRM_OR_EDIT_MAP_TARGET
      VALIDATE_PATH (existing Nav2 preview)
      NAVIGATE (existing native controller; failure returns to approach review)
      VERIFY_ARRIVAL
      LOCATE_RED_CUBE_AGAIN (fresh RGB-D; never reuse pre-drive grasp)
      Condition CUBE_IN_GRASP_VOLUME
  VALIDATE_GRASP_IK
  HUMAN_CONFIRM_ARM_APPROACH
  OPEN_AND_APPROACH
  VERIFY_GRASP_ALIGNMENT (fresh RGB-D + measured arm pose; stop if unverified)
  CLOSE_AND_LIFT
  HUMAN_VERIFY_HELD'''
def in_reach(target):
    x,y,z=target
    return .18<x<.32 and abs(y)<.05 and -.015<z<.08

def approach_goal(target,pose):
    if len(target)!=3 or any(not math.isfinite(v) for v in target):raise ValueError('Invalid measured cube position')
    if in_reach(target):return None
    x,y,z=target
    if not -.015<z<.08:raise ValueError('Cube height is outside grasp range; base navigation cannot correct its height')
    forward=x-.26
    distance=math.hypot(forward,y)
    if x<=0 or distance>.75:raise ValueError('Cube is outside the supported local pickup area (75 cm); navigate closer first')
    return {'x':pose['x']+forward*math.cos(pose['yaw'])-y*math.sin(pose['yaw']),'y':pose['y']+forward*math.sin(pose['yaw'])+y*math.cos(pose['yaw']),'yaw':pose['yaw']}

def validate_approach(start,goal):
    if any(not math.isfinite(goal[k]) for k in ('x','y','yaw')):raise ValueError('Invalid approach goal')
    distance=math.hypot(goal['x']-start['x'],goal['y']-start['y'])
    turn=abs(math.atan2(math.sin(goal['yaw']-start['yaw']),math.cos(goal['yaw']-start['yaw'])))
    if distance>.75 or (distance<.001 and turn<math.radians(1)):
        raise ValueError('Choose a different pickup target within 75 cm of the robot; preview its route before running')
