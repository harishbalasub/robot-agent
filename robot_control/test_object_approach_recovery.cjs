const fs=require('fs'),vm=require('vm'),assert=require('node:assert/strict');
const source=fs.readFileSync(__dirname+'/mission_ui.js','utf8');
async function run(states){
 const calls=[];let attempts=0;const c={Math,Number,Date,events:[],startupWaiting:'',activeSkill:null,delegated:false,route:null,skillDetail:'',routeApproved:false,$:()=>({}),check(){},render(){},bridge:{selectGoal(){},showSuggestedPath(){},say(){}},api:async(path,body)=>{calls.push({path,body});if(path==='search/preview_object')return {object:{label:'door',point:[2,0,1]},goal:{x:1.4,y:0,yaw:0},map_session:'map',preview:{token:'first'}};if(path==='navigation/navigate')return {action_id:++attempts};if(path==='navigation/state')return states.shift();if(path==='navigation/preview')return {preview:{token:'retry'},path:[]};return {};},waitFor:async(v,read)=>{c.routeApproved=true;for(let i=0;i<30;i++){const r=await read();if(r!==undefined)return r;}throw Error('test exhausted');}};
 vm.createContext(c);vm.runInContext(source.slice(source.indexOf('async function runSkill('),source.indexOf('async function start(){')),c);
 try{return {ok:await c.runSkill('APPROACH_OBJECT',{object_ref:'door',distance_m:.6},null,1),calls};}catch(error){return {error,calls};}
}
const failed={status:'NAVIGATION_FAILED',reason:'Native navigation did not produce verified arrival',action_id:1,bt_path:'map',active:false,pose:{x:.5,y:0,yaw:0,age_seconds:.1}};
const arrived={...failed,status:'ARRIVED',action_id:2,pose:{x:1.4,y:0,yaw:0,age_seconds:.1}};
(async()=>{
 let r=await run([{...failed,status:'NAVIGATING',active:true},failed,failed,arrived]);assert.equal(r.ok,true);assert.equal(r.calls.filter(x=>x.path==='navigation/navigate').length,2);assert.deepEqual(JSON.parse(JSON.stringify(r.calls.find(x=>x.path==='navigation/preview').body)),{goal:{x:1.4,y:0,yaw:0}});
 for(const changed of [{...failed,status:'STOPPED'},{...failed,bt_path:'other'},{...failed,reason:'Heartbeat lost'}]){r=await run([changed]);assert(r.error);assert(!r.calls.some(x=>x.path==='navigation/preview'));}
 r=await run([failed,{...failed,status:'STOPPED'}]);assert(r.error);assert.equal(r.calls.filter(x=>x.path==='navigation/navigate').length,1);
 console.log('Approach recovery: same destination, active attempt uninterrupted, stop/map change/heartbeat respected');
})();
