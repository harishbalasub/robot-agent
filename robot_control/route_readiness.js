(function(root){
function routeReadiness(s,g,busy,confirmed,missionAllows=true){
 const no=(code,message)=>({ready:false,code,message});
 if(busy)return no('PENDING','Waiting for the current request to finish.');
 if(s.active||s.navigation_pending)return no('ACTIVE','Navigation is already in progress. Use Stop to cancel.');
 if(!missionAllows)return no('MISSION_REVIEW','Complete the visual mission review in chat first.');
 if(!Number.isFinite(s.connection_age_seconds)||s.connection_age_seconds>=3)return no('CONNECTION','Robot connection is missing or stale. Connect map.');
 if(!s.pose)return no('POSE','Robot position is unavailable. Wait for live localization.');
 if(!s.navigator_available)return no('NAVIGATOR','The navigation controller is not ready.');
 if(!Number.isFinite(s.scan_age_seconds)||s.scan_age_seconds>=1.5)return no('SCAN','LiDAR observations are missing or stale.');
 if(!Number.isFinite(s.odom_age_seconds)||s.odom_age_seconds>=1.5)return no('ODOM','Odometry is missing or stale.');
 const p=s.preview;
 if(!p||s.status!=='PATH_READY')return no('PREVIEW',s.status==='PREVIEW_EXPIRED'?'Preview expired after 30 seconds. Click Preview selected target again.':'No current route. Click Preview selected target.');
 if(p.map_id!==s.map?.id)return no('MAP','The map changed. Preview the selected target again.');
 if(!Number.isFinite(s.preview_age_seconds)||s.preview_age_seconds>=30)return no('EXPIRED','Preview expired after 30 seconds. Click Preview selected target again.');
 if(Math.hypot(s.pose.x-p.start.x,s.pose.y-p.start.y)>.15)return no('MOVED','Robot moved since planning. Preview the target again.');
 if(Math.abs(g.x-p.goal.x)>=.002||Math.abs(g.y-p.goal.y)>=.002||Math.abs(g.yaw-p.goal.yaw)>=.001)return no('TARGET','Target changed. Preview this target again.');
 if(!confirmed)return no('CLEARANCE','Route ready. Tick “I checked clearance and robot pose for this route” here to enable Start selected route.');
 return {ready:true,code:'READY',message:'Ready. Start selected route will move the robot.'};
}
root.routeReadiness=routeReadiness;
})(typeof module==='object'?module.exports:window);
