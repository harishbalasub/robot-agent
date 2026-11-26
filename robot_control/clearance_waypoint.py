import json,time,sys,rclpy
from rclpy.node import Node
from servo_controller_msgs.msg import ServosPosition
from servo_controller.bus_servo_control import set_servo_position
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd
expected=json.loads(sys.argv[1]); goal=json.loads(sys.argv[2])
assert len(expected)==len(goal)==5 and all(20<=v<=980 for v in goal)
rclpy.init();n=Node('staged_grasp_completion')
try:
 p=n.create_publisher(ServosPosition,'/servo_controller',1)
 c=n.create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
 assert c.wait_for_service(timeout_sec=4),'No feedback service'
 end=time.monotonic()+3
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 assert p.get_subscription_count(),'No controller'
 def verify(pulses):
  req=GetBusServoState.Request()
  for sid in range(1,6):
   q=GetBusServoCmd();q.id=sid;q.get_position=1;req.cmd.append(q)
  f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
  assert f.done() and f.result() is not None,'No actual feedback'
  res=f.result();assert res.success and len(res.state)==5,'Incomplete feedback'
  assert all(len(s.position)==1 for s in res.state),'Missing joint position'
  actual=[s.position[0] for s in res.state]
  print(json.dumps({'target':pulses,'actual':actual}),flush=True)
  assert all(abs(a-b)<=20 for a,b in zip(actual,pulses)),'Motor mismatch; halted'
 verify(expected)
 set_servo_position(p,4.0,tuple(enumerate(goal,1)))
 end=time.monotonic()+5
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 verify(goal)
 print('WAYPOINT_VERIFIED',flush=True)
finally:n.destroy_node();rclpy.shutdown()
