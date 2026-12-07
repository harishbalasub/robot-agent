/* One worksheet-grounded mission compiler. Local adapters implement skills, not language. */
(()=>{
const $=id=>document.getElementById(id),bridge=window.RobotChatBridge,planner=window.RobotMissionPlanner;
if(!bridge||!planner)return;
const original={};for(const id of ['searchRun','searchPreview','searchCancel','searchReprepare','searchSave'])original[id]=$(id).onclick;
let proposal=null,source='',worksheet=null,library=null,phase='IDLE',delegated=false,activeSkill=null,version=0,nodeStates={},events=[],history=[],route=null,routeApproved=false,deadline=0,skillDetail='';
const retryable=()=>proposal?.status==='READY'&&['FAILED','NEEDS_HELP','CANCELLED'].includes(phase);
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
async function api(path,body){const r=await fetch('/api/robot/'+path,body===undefined?{cache:'no-store'}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const data=await r.json();if(!r.ok)throw Error(data.error||'Robot request failed');return data;}
function treeText(){if(!proposal)return '';const nodes=new Map(proposal.nodes.map(n=>[n.id,n]));function line(id,d=0){const n=nodes.get(id);return '  '.repeat(d)+(nodeStates[id]||'PENDING')+' · '+n.type+(n.type==='Action'?' '+n.skill+' '+n.parameters_json:'')+'\n'+n.children.map(c=>line(c,d+1)).join('');}return proposal.root?line(proposal.root):proposal.message;}
let startupWaiting='';
function decorate(){if(!proposal)return;$('searchContents').hidden=false;$('searchEmpty').hidden=true;$('searchTree').textContent='LLM mission behavior tree\n'+treeText()+(delegated&&skillDetail?'\n\nActive skill execution detail:\n'+skillDetail:'');$('searchSpec').textContent=JSON.stringify({source,compiler:'LLM_WITH_ROBOT_WORKSHEET',worksheet_version:worksheet?.version,proposal},null,2);const search=delegated&&['FIND_OCCLUDED_OBJECT','MAP_ROOM'].includes(activeSkill)?window.RobotSearchUI.status():null;$('searchStatus').textContent='Mission: '+phase+(activeSkill?' · '+activeSkill:'')+(startupWaiting?' — '+startupWaiting:search?.outcome?.reason?' — '+search.outcome.reason:'');$('searchReprepare').disabled=phase==='RUNNING';$('searchSave').disabled=false;}
function render(){if(!proposal)return;$('searchContents').hidden=false;$('searchEmpty').hidden=true;for(const id of ['searchRun','searchPreview','searchCancel'])$(id).hidden=false;window.RobotSearchUI?.renderReference?.();if($('searchViewpointChat'))$('searchViewpointChat').hidden=true;$('scanInventory').hidden=true;$('inventoryStartStatus').hidden=true;$('searchPreviewScan').hidden=true;$('navConfirmViewpoint').hidden=true;$('searchRun').textContent=route?'Start reviewed route':phase==='RUNNING'?'Running…':retryable()?'Retry mission':'Run mission';$('searchRun').disabled=phase!=='PREPARED'&&!retryable()&&!route||!$('searchClearance').checked;$('searchPreview').hidden=true;$('searchCancel').textContent='Stop';$('searchValidation').textContent=proposal.status==='READY'?'PASS · declared skills, typed parameters, tree structure, reachability and unresolved assumptions checked locally. Runtime checks still apply.':proposal.message;$('searchRunReadiness').textContent=phase==='PREPARED'?'Review the LLM tree and clearance, then Run. No motion has started.':phase==='RUNNING'?(route?'Review the purple route and click Start reviewed route.':'Executing the active skill.'):(events.at(-1)?.message||proposal.message);$('searchReprepare').textContent='Replan with worksheet';decorate();}
async function prepare(text){
 if(phase==='RUNNING'||window.RobotSearchUI?.isActive()||window.RobotManipulationUI?.status()?.status==='BASE_NAVIGATING')throw Error('Stop the active mission before replanning.');
 const key=$('apiKey').value.trim();if(!key)throw Error('Enter the selected provider API key. Chat missions are compiled by the LLM using the robot worksheet.');
 const reviewedSpec=proposal&&text===source?$('searchSpec').textContent:null;const request=++version;phase='COMPILING';delegated=false;route=null;
 // A new request must never display the previous proposal or its execution artifacts.
 proposal=null;activeSkill=null;nodeStates={};events=[];window.RobotSearchUI?.resetPresentation?.();
 for(const id of ['searchSpec','searchTree','searchValidation','searchTrace','searchRoutePreview','searchReferenceOptions','inventoryResults'])$(id).textContent='';
 $('searchEvidence').hidden=true;$('searchReferencePanel').hidden=true;$('searchViewpointChat').hidden=true;
 $('searchSpec').textContent=reviewedSpec||JSON.stringify({mission:text},null,2);$('searchTree').textContent='Generating behavior tree…';$('searchStatus').textContent='Generating behavior tree…';$('searchRun').disabled=true;$('searchPreview').disabled=true;$('searchReprepare').disabled=true;$('searchContents').hidden=false;$('searchEmpty').hidden=true;
 render();try{bridge.say('Agent','Compiling your mission with the robot worksheet and skill library. No motion will start.');
 [worksheet,library]=await Promise.all(['/robot_control/worksheet.json','/robot_control/skill_library.json'].map(async path=>{const r=await fetch(path,{cache:'no-store'});if(!r.ok)throw Error('Robot worksheet or skill library unavailable');return r.json();}));
 const catalog=await api('search/objects').catch(e=>({objects:[],error:e.message}));
 const nav=bridge.getNavigationState?.()||{};const context={detected_objects:catalog.map_session===nav.bt_path?(catalog.objects||[]):[],object_catalog_error:catalog.error,map_session:nav.bt_path,connection:nav.status,pose:nav.pose,manipulation:window.RobotManipulationUI?.status()?.status,conversation:history.slice(-6)};
 const call=$('provider').value==='openai'?callOpenAI:callGemini;
 const candidate=await call(key,$('model').value.trim(),text,{domain:'ground_robot',prompt:planner.prompt(text,worksheet,library,context),schema:planner.schema(worksheet)});
 if(request!==version)return;planner.validate(candidate,worksheet,library);
 proposal=JSON.parse(JSON.stringify(candidate));source=text;const clearance=$('searchClearance').parentElement;if(clearance?.lastChild?.nodeType===3)clearance.lastChild.textContent=proposal.nodes.some(n=>n.skill==='MAP_ROOM')?' I confirm the arm/gripper is empty and room, arm sweep and overhead clearance are checked. Run authorizes autonomous viewpoint navigation and camera scans.':proposal.nodes.some(n=>n.skill==='WAVE_AND_SPEAK')?' I confirm the gripper is empty, the arm is at init, and the raised arm path and overhead space are clear.':' I reviewed the current mission and checked room, chassis and arm clearance.';phase=candidate.status==='READY'?'PREPARED':candidate.status;delegated=false;activeSkill=null;route=null;nodeStates={};events=[];history.push({user:text,agent:candidate.message});$('searchClearance').checked=false;render();
 bridge.say('Agent',candidate.status==='READY'?'Worksheet-grounded behavior tree prepared. Review it below before Run.':candidate.message);$('robotSearch').scrollIntoView({block:'start',behavior:'smooth'});
 }catch(e){if(request===version){phase='COMPILATION_FAILED';$('searchTree').textContent='Behavior tree generation failed. See chat for details.';$('searchEmpty').hidden=false;$('searchEmpty').textContent='Mission planning failed. See the chat message and try again.';events.push({time:new Date().toISOString(),message:e.message});render();}throw e;}
}
function check(v){if(v!==version)throw Error('Mission cancelled');if(Date.now()>deadline)throw Error('Mission execution deadline exceeded');}
async function waitFor(v,read){while(true){check(v);const result=await read();if(result!==undefined)return result;await sleep(500);}}
async function runSkill(skill,p,node,v){
 startupWaiting='';check(v);activeSkill=skill;delegated=false;route=null;skillDetail='';render();
 if(['PICK_OBJECT','PLACE_OBJECT','RETURN_ARM_TO_INIT'].includes(skill)){
  delegated=true;await window.RobotManipulationUI.prepareSkill(skill);decorate();
  return waitFor(v,()=>{const s=window.RobotManipulationUI.status();if(s.error||['NEEDS_HELP','FAILED','CANCELLED'].includes(s.status))throw Error(s.error||s.status);if(skill==='PICK_OBJECT'&&s.status==='HOLDING'||skill==='PLACE_OBJECT'&&s.status==='PLACED'||skill==='RETURN_ARM_TO_INIT'&&s.status==='IDLE')return true;});
 }
 if(skill==='FIND_OCCLUDED_OBJECT'||skill==='SCAN_CAMERA_ARM'){
  window.RobotManipulationUI.releaseMission();delegated=true;
  const previousId=window.RobotSearchUI.status()?.id;
  if(skill==='FIND_OCCLUDED_OBJECT')await window.RobotSearchUI.prepare(p.mission);
  else await $('scanInventory').onclick();
  if(!window.RobotSearchUI.status()?.id||window.RobotSearchUI.status().id===previousId)throw Error('The skill did not prepare a new job; review its clarification or error.');
  return waitFor(v,()=>{const s=window.RobotSearchUI.status();if(s.status==='SUCCEEDED')return true;
   // Reference ambiguity is an interactive pause, not a terminal skill failure.
   // Keep the delegated search controls and original tree until selection and Run.
   if(skill==='FIND_OCCLUDED_OBJECT'&&s.status==='NEEDS_HELP'&&(s.reference_required||/Multiple obstacles|Selected obstacle changed|refresh obstacle choices/i.test(String(s.outcome?.reason||'')))){decorate();return undefined;}
   if(['NEEDS_HELP','FAILED','CANCELLED','COMPLETED_WITH_WARNINGS'].includes(s.status))throw Error(s.outcome?.reason||s.status);});
 }
 if(skill==='MAP_ROOM'){
  window.RobotManipulationUI.releaseMission();
  deadline=Date.now()+(p.max_viewpoints*300+360)*1000;
  const poseDeadline=Date.now()+30000;
  startupWaiting='Waiting for a fresh starting pose; no mapping movement has started.';decorate();
  try{
   while(true){
    check(v);
    if(Date.now()>=poseDeadline)throw Error('No fresh starting pose within 30 seconds. Mapping did not start; retry when localization is available.');
    const nav=await api('navigation/state');check(v);
    if(nav.mode!=='native_live_slam')throw Error('Start live SLAM before mapping the room');
    if(['DISCONNECTED','NOT_CONNECTED','ERROR'].includes(nav.status))throw Error(nav.reason||'Map connection unavailable');
    if(nav.pose&&nav.bt_path){
     try{await window.RobotSearchUI.startRoomMapping(p);check(v);break;}
     catch(error){check(v);if(error.message!=='Live map pose unavailable')throw error;}
    }
    await sleep(500);
   }
  }finally{startupWaiting='';}
  delegated=true;decorate();
  return waitFor(v,()=>{const s=window.RobotSearchUI.status();if(s.status==='SUCCEEDED')return true;if(['NEEDS_HELP','FAILED','CANCELLED'].includes(s.status))throw Error(s.outcome?.reason||s.status);});
 }
 if(skill==='START_MAPPING'){
  let s=await api('navigation/state');if(['NOT_CONNECTED','DISCONNECTED','STALE','ERROR'].includes(s.status)||!s.status){await api('navigation/disconnect',{});await api('navigation/connect',{});await waitFor(v,async()=>{s=await api('navigation/state');if(s.status==='ERROR')throw Error(s.reason);if(s.status==='CONNECTED')return true;});}
  // START_MAPPING establishes live SLAM; an existing session must retain its map.
  if(!(s.mode==='native_live_slam'&&s.owned_stack))await api('navigation/start_mapping',{});
  return waitFor(v,async()=>{const s=await api('navigation/state');if(['ERROR','MAP_START_FAILED','DISCONNECTED','STALE'].includes(s.status))throw Error(s.reason||s.status);if(s.mode==='native_live_slam'&&s.pose&&s.map&&s.planner_available&&s.navigator_available)return true;});
 }
 if(skill==='WAVE_AND_SPEAK'){
  if(p.text.length>500)throw Error('Greeting text must be at most 500 characters');
  let lease=true,heartbeatError=null;
  const pulse=async()=>{while(lease){try{await api('navigation/heartbeat',{});}catch(e){heartbeatError=e;break;}await sleep(500);}};
  const heartbeat=pulse();
  try{
   const raised=await api('navigation/manipulation',{action:'wave_raise',token:'',confirmed:true});check(v);
   if(raised.status!=='WAVE_RAISED')throw Error('Raised greeting pose was not verified');
   if(heartbeatError)throw heartbeatError;
   events.push({time:new Date().toISOString(),message:'Greeting arm raised; speaking'});decorate();
   await bridge.speakText(p.text);check(v);if(heartbeatError)throw heartbeatError;
   const returned=await api('navigation/manipulation',{action:'wave_return',token:raised.token,confirmed:true});check(v);
   if(returned.status!=='IDLE')throw Error('Return to init was not verified');
   return true;
  }finally{lease=false;await heartbeat;}
 }
 if(skill==='SPEAK'){await bridge.speakText(p.text);return true;}
 if(skill==='CHECK_CAMERA_AND_SPEAK'){const result=await bridge.checkCameraAndSpeak('Check camera for the red cube and speak the result');if(!result||result.verdict==='UNCERTAIN')throw Error('Camera result is uncertain');return true;}
 if(skill==='NAVIGATE'||skill==='APPROACH_OBJECT'){
  const result=skill==='APPROACH_OBJECT'?await api('search/preview_object',p):await bridge.previewGoal(p);
  if(skill==='APPROACH_OBJECT'){bridge.selectGoal(result.goal);bridge.showSuggestedPath?.(result.path);bridge.say('Agent','Approach '+result.object.label+' to '+p.distance_m+' m from its measured location and face it. Review the purple route, confirm clearance, then Start reviewed route.');}
 check(v);route=result.preview;routeApproved=false;$('searchClearance').checked=false;render();
  await waitFor(v,()=>routeApproved?true:undefined);let started=await api('navigation/navigate',{preview_token:route.token,ready_confirmed:true});route=null;render();
  let recoveryFailures=0,progressPose=null;
  return waitFor(v,async()=>{await api('navigation/heartbeat',{});const s=await api('navigation/state');check(v);if(started.action_id&&s.action_id!==started.action_id)throw Error('Navigation action changed');
   if(skill==='APPROACH_OBJECT'){
    if(s.bt_path!==result.map_session)throw Error('Object map session changed');
    if(s.pose&&Number.isFinite(s.pose.x)&&Number.isFinite(s.pose.y)&&s.pose.age_seconds<=2){
     if(!progressPose||Math.hypot(s.pose.x-progressPose.x,s.pose.y-progressPose.y)>=.5){progressPose={...s.pose};recoveryFailures=0;}
    }
    if(s.status==='NAVIGATION_FAILED'&&!s.active&&!s.navigation_pending&&s.reason==='Native navigation did not produce verified arrival'){
     if(++recoveryFailures>10)throw Error('Object approach paused after 10 navigation retries without 0.5 m progress');
     if(!s.pose||!Number.isFinite(s.pose.age_seconds)||s.pose.age_seconds>2)throw Error('Fresh localization required to retry object approach');
     bridge.say('Agent','Native navigation interrupted before arrival. Replanning to the same '+result.object.label+' destination (retry '+recoveryFailures+'/10 without progress).');
     events.push({time:new Date().toISOString(),message:'Retry object approach to same approved destination',goal:result.goal,attempt:recoveryFailures});
     const next=await api('navigation/preview',{goal:result.goal});check(v);
     const current=await api('navigation/state');check(v);
     if(current.bt_path!==result.map_session||current.action_id!==s.action_id||current.active||current.navigation_pending||current.status!=='NAVIGATION_FAILED')throw Error('Navigation state changed during approach recovery');
     bridge.showSuggestedPath?.(next.path);
     started=await api('navigation/navigate',{preview_token:next.preview.token,ready_confirmed:true});
     return undefined;
    }
   }
   if(s.status==='ARRIVED'){
   if(skill==='APPROACH_OBJECT'){
    const pos=s.pose,point=result.object.point;
    if(s.bt_path!==result.map_session||!pos||![pos.x,pos.y,pos.yaw,pos.age_seconds].every(Number.isFinite)||pos.age_seconds>2)throw Error('Fresh pose in the original object map is required to verify approach');
    const distance=Math.hypot(pos.x-point[0],pos.y-point[1]),yaw=Math.atan2(point[1]-pos.y,point[0]-pos.x),angle=Math.abs(Math.atan2(Math.sin(yaw-pos.yaw),Math.cos(yaw-pos.yaw)));
    if(Math.abs(distance-p.distance_m)>.15||angle>8*Math.PI/180)throw Error('Navigation ended but requested object distance/facing was not reached');
   }return true;
  }if(['NAVIGATION_FAILED','STOPPED','CANCELLED','STALE','ERROR'].includes(s.status))throw Error(s.reason||s.status);});
 }
 throw Error('No executor for '+skill);
}
async function start(){if(!$('searchClearance').checked)throw Error('Review the mission and clearance before Run.');if(window.RobotSearchUI?.isActive())throw Error('Wait for the previous operation to stop before retrying.');planner.validate(proposal,worksheet,library);nodeStates={};activeSkill=null;skillDetail='';route=null;routeApproved=false;events.push({time:new Date().toISOString(),message:'Starting mission attempt from the beginning'});phase='RUNNING';const v=++version;deadline=Date.now()+600000;render();try{const ok=await planner.execute(proposal,(s,p,n)=>runSkill(s,p,n,v),()=>v!==version,(id,status)=>{nodeStates[id]=status;events.push({time:new Date().toISOString(),id,status});decorate();});check(v);phase=ok?'SUCCEEDED':'FAILED';bridge.say('Agent','Mission '+phase.toLowerCase()+'.');}catch(e){if(v!==version)return;phase='NEEDS_HELP';for(const id of Object.keys(nodeStates))if(nodeStates[id]==='RUNNING')nodeStates[id]='FAILURE';await Promise.allSettled([api('navigation/cancel',{}),window.RobotSearchUI?.isActive()?window.RobotSearchUI.cancel():Promise.resolve()]);events.push({time:new Date().toISOString(),message:e.message});bridge.say('Agent','Mission paused: '+e.message);}finally{if(v===version){delegated=false;route=null;render();}}}
async function cancel(){version++;if(proposal){phase='CANCELLED';delegated=false;route=null;events.push({time:new Date().toISOString(),message:'User stopped mission'});render();}await Promise.allSettled([api('navigation/cancel',{}),window.RobotSearchUI?.cancel(),api('speech/stop',{})]);}
$('searchRun').onclick=async()=>{try{if(!proposal)return original.searchRun?.();if(phase==='RUNNING'){if(route){if(!$('searchClearance').checked)throw Error('Review route clearance first');routeApproved=true;return;}if(delegated)return original.searchRun?.();return;}if(phase==='PREPARED'||retryable())await start();}catch(e){bridge.say('Agent',e.message);}};
$('searchPreview').onclick=(...args)=>!proposal||delegated?original.searchPreview?.(...args):undefined;
$('searchCancel').onclick=()=>cancel().catch(e=>bridge.say('Agent',e.message));
$('searchReprepare').onclick=()=>proposal?prepare(source).catch(e=>bridge.say('Agent',e.message)):original.searchReprepare?.();
$('searchSave').onclick=()=>{if(!proposal)return original.searchSave?.();const record={source,worksheet,skill_library:library,proposal,phase,node_states:nodeStates,events,skill_state:activeSkill?.includes('OBJECT')?window.RobotManipulationUI.status():window.RobotSearchUI.status()};const {image,...state}=record.skill_state||{};record.skill_state=state;const url=URL.createObjectURL(new Blob([JSON.stringify(record,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='robot-mission.json';a.click();URL.revokeObjectURL(url);};
const previousClearance=$('searchClearance').onchange;$('searchClearance').onchange=()=>{previousClearance?.();if(proposal&&!delegated)render();};
window.RobotMissionUI={executionTrace:()=>events.map(e=>({...e})),setSkillDetail:text=>{skillDetail=text;decorate();},hasPlan:()=>!!proposal,isCompiling:()=>phase==='COMPILING',prepare,cancel,render,decorate,ownsPanel:()=>!!proposal&&!delegated};
})();
