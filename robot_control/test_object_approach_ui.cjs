const fs=require('fs'),vm=require('vm'),assert=require('node:assert/strict');
const source=fs.readFileSync(__dirname+'/mission_ui.js','utf8');
const calls=[],elements=new Map(),$=id=>{if(!elements.has(id))elements.set(id,{checked:true});return elements.get(id)};
let approve,arrival={status:'ARRIVED',action_id:'a',bt_path:'map',pose:{x:1.4,y:0,yaw:0,age_seconds:.1}};
const context={$ ,Math,Number,startupWaiting:'',activeSkill:null,delegated:false,route:null,skillDetail:'',routeApproved:false,check(){},render(){},bridge:{selectGoal(){},showSuggestedPath(){},say(){}},api:async(path,body)=>{calls.push(path);if(path==='search/preview_object')return {object:{label:'door',point:[2,0,1]},goal:{x:1.4,y:0,yaw:0},map_session:'map',preview:{token:'token'},path:[[0,0],[1.4,0]]};if(path==='navigation/navigate')return {action_id:'a'};if(path==='navigation/state')return arrival;return {};},waitFor:async(v,read)=>{let result=await read();if(result===undefined){await new Promise(r=>approve=r);result=await read();}return result;}};
vm.createContext(context);vm.runInContext(source.slice(source.indexOf('async function runSkill('),source.indexOf('async function start(){')),context);
(async()=>{
 const run=context.runSkill('APPROACH_OBJECT',{object_ref:'door1',distance_m:.6},null,1);
 await new Promise(r=>setImmediate(r));assert.deepEqual(calls,['search/preview_object']);assert.equal($('searchClearance').checked,false);
 context.routeApproved=true;approve();assert.equal(await run,true);assert(calls.includes('navigation/navigate'));
 calls.length=0;arrival={...arrival,pose:{x:0,y:0,yaw:0,age_seconds:.1}};
 const bad=context.runSkill('APPROACH_OBJECT',{object_ref:'door1',distance_m:.6},null,1);
 await new Promise(r=>setImmediate(r));context.routeApproved=true;approve();await assert.rejects(bad,/distance\/facing/);
 console.log('Object approach previews without motion, waits for approval and verifies standoff.');
})().catch(e=>{console.error(e);process.exitCode=1});
