// Room telemetry must not overwrite the retained mission's Run/Retry controls.
const fs=require('fs'),vm=require('vm'),assert=require('node:assert/strict');
const src=fs.readFileSync(__dirname+'/search_ui.js','utf8');
const elements=new Map();const $=id=>{if(!elements.has(id))elements.set(id,{checked:false});return elements.get(id)};
let owner=true;
const context={$,startPending:false,job:{id:'room',kind:'ROOM_MAPPING',active:false,status:'NEEDS_HELP',events:[],captures:[],objects:[],spec:{max_viewpoints:5},outcome:{reason:'failed'}},viewpointChat:{},bridge:{say(){}},roomEvidenceShown:new Set(),lastOutcome:null,lastEvent:null,renderConsolidatedObjects(){},window:{RobotMissionUI:{hasPlan:()=>true,ownsPanel:()=>owner,setSkillDetail(){},render(){ $('searchRun').disabled=!$('searchClearance').checked;$('searchRun').textContent='Retry mission';}}}};
vm.createContext(context);vm.runInContext(src.slice(src.indexOf('function renderRoomMapping('),src.indexOf('function renderConsolidatedObjects(')),context);
context.renderRoomMapping();assert.equal($('searchRun').disabled,true);
$('searchClearance').checked=true;
for(let i=0;i<5;i++){context.renderRoomMapping();assert.equal($('searchRun').disabled,false);assert.equal($('searchRun').textContent,'Retry mission');}
$('searchClearance').checked=false;context.renderRoomMapping();assert.equal($('searchRun').disabled,true);
owner=false;context.job.active=true;$('searchClearance').checked=true;context.renderRoomMapping();assert.equal($('searchRun').disabled,true);
context.job.active=false;context.renderRoomMapping();assert.equal($('searchRun').disabled,false);
console.log('Room polling preserves checked retry controls; active missions remain disabled.');
