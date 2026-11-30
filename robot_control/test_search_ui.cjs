// Exercise the shipped UI start/heartbeat flow with HTTP-shaped responses, no robot or provider.
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const elements=new Map();function el(id){if(!elements.has(id))elements.set(id,{value:id==='apiKey'?'test-only':id==='provider'?'gemini':'test-model',checked:true,style:{},textContent:'',after(){},append(){},scrollIntoView(){}});return elements.get(id)}
let now=0;let interval,pollTimer,heldPoll,holdNext=false;const requests=[],messages=[],selectedGoals=[];
let current={id:'job1',status:'PREPARED',active:false,validation:[{check:'fixture',passed:true}],events:[]};
const context={Date:{now:()=>now},window:{RobotChatBridge:{say:(...m)=>messages.push(m),selectGoal(){},previewGoal:async g=>selectedGoals.push(g)}},document:{getElementById:el,createElement:()=>el('panel'),body:{classList:{contains:()=>true}}},setTimeout:fn=>{pollTimer=fn},setInterval:fn=>{interval=fn},console,fetch:async(url,options)=>{
 const command=url.split('/').at(-1);let payload=options?.body?JSON.parse(options.body):undefined;requests.push({command,payload});
 if(command==='state'&&holdNext){holdNext=false;return await new Promise(resolve=>heldPoll=()=>resolve({ok:true,json:async()=>({...current,active:false,status:'PREPARED'})}));}
 let result;
 if(command==='state')result=structuredClone(current);
 if(command==='preview')result={viewpoints:[{id:'right',side:'RIGHT',goal:{x:.4,y:-.4,yaw:1.57},path:[[0,0],[.4,-.4]],clearance:{valid:true,unknown_margin_cells:2}},{id:'left',side:'LEFT',goal:{x:.4,y:.4,yaw:-1.57},error:'blocked'}]};
 if(command==='reference_options')result={capture_id:'capture-fixture',observation_id:'image-fixture',candidates:[{id:'obstacle_1',bounds:[.8,1.,-.2,.2]}]};
 if(command==='select_reference'){assert.deepEqual(Object.keys(payload).sort(),['candidate_id','capture_id']);assert.equal(payload.candidate_id,'obstacle_1');result={...current,status:'PREPARED',reference_required:false,reference_selection:{candidate_id:'obstacle_1'}};current=result;}
 if(command==='prepare'){result={...current,status:'PREPARED',active:false,events:[],outcome:null};current=result;}
 if(command==='start'){result={mission_id:'job1',lease_token:'lease-fixture',status:'RUNNING'};current={...current,status:'RUNNING',active:true};}
 if(command==='heartbeat'){assert.deepEqual(Object.keys(payload).sort(),['lease_token','mission_id']);assert.equal(payload.lease_token,'lease-fixture');result={status:'OK'};}
 return {ok:true,json:async()=>result};
}};
vm.runInNewContext(fs.readFileSync(__dirname+'/search_ui.js','utf8'),context);
const flush=()=>new Promise(resolve=>setImmediate(resolve));
(async()=>{
 await flush();assert.equal(el('searchReferencePanel').hidden,true);assert.equal(el('searchRun').disabled,true);for(let i=0;i<4;i++){now+=600;await pollTimer();}assert.equal(el('searchRun').disabled,false);
 // A state response requested before start must not erase the newly acquired lease.
 holdNext=true;const pending=pollTimer();await flush();assert(heldPoll);
 await el('searchRun').onclick();heldPoll();await pending;await flush();
 assert.equal(context.window.RobotSearchUI.isActive(),true);
 await interval();await flush();assert.equal(requests.filter(r=>r.command==='heartbeat').length,1);
 await pollTimer();await interval();await flush();assert.equal(requests.filter(r=>r.command==='heartbeat').length,2);
 assert.equal(messages.some(m=>String(m).includes('heartbeat rejected')),false);
 current={...current,active:false,status:'NEEDS_HELP',spec:{target:'RED_CUBE'},tree_proposal:{root:'search'},source:'Find cube'};await pollTimer();await interval();await flush();assert.equal(requests.filter(r=>r.command==='heartbeat').length,2);
 await el('searchPreview').onclick();assert.equal(selectedGoals.length,1);assert.equal(selectedGoals[0].y,-.4);assert(el('searchRoutePreview').textContent.includes('PASS'));assert.equal(requests.some(r=>r.command==='navigate'),false);
 assert.equal(el('searchRun').disabled,false);assert.equal(el('searchRun').textContent,'Retry mission');assert.equal(el('searchReprepare').disabled,false);const startCount=requests.filter(r=>r.command==='start').length;await el('searchRun').onclick();assert.equal(requests.filter(r=>r.command==='start').length,startCount);assert.equal(el('searchClearance').checked,false);assert.equal(el('searchRun').disabled,true);el('searchClearance').checked=true;el('searchClearance').onchange();assert.equal(el('searchRun').disabled,true);for(let i=0;i<4;i++){now+=600;await pollTimer();}assert.equal(el('searchRun').disabled,false);current.validation=[{check:'RGB-D',passed:false}];await pollTimer();assert.equal(el('searchRun').disabled,true);current.validation=[{check:'RGB-D',passed:true}];now+=600;await pollTimer();assert.equal(el('searchRun').disabled,true);for(let i=0;i<4;i++){now+=600;await pollTimer();}assert.equal(el('searchRun').disabled,false);
 current.reference_required=true;await pollTimer();await flush();assert(el('searchReferenceOptions').innerHTML.includes('Choose 1'));const startsBefore=requests.filter(r=>r.command==='start').length;await el('searchReferenceOptions').onclick({target:{closest:()=>({dataset:{referenceIndex:'0'}})}});assert.equal(el('searchClearance').checked,false);assert.equal(el('searchRun').disabled,true);assert.equal(requests.filter(r=>r.command==='start').length,startsBefore);assert(el('searchReferenceStatus').textContent.includes('obstacle_1'));
let chosen=null,selectionResets=0;context.window.RobotChatBridge.getSelectedGoal=()=>chosen;context.window.RobotChatBridge.beginViewpointSelection=()=>{selectionResets++;chosen=null;};
 current={...current,active:true,status:'RUNNING',viewpoint_request:{id:'choice1'}};await pollTimer();assert.equal(el('navConfirmViewpoint').hidden,false);assert.equal(selectionResets,1);
 await el('navConfirmViewpoint').onclick();assert.equal(requests.filter(r=>r.command==='viewpoint').length,0);
 context.window.RobotChatBridge.previewGoal=async()=>{throw Error('Manual preview must not be used while the search owns navigation');};
 chosen={x:.6,y:-.7,yaw:1.1};await el('navConfirmViewpoint').onclick();const confirmation=requests.filter(r=>r.command==='viewpoint').at(-1);assert.equal(confirmation.payload.request_id,'choice1');assert.equal(confirmation.payload.goal.yaw,1.1);
 current.viewpoint_request={id:'choice2'};await pollTimer();assert.equal(selectionResets,2);assert.equal(chosen,null);
 const inventoryBefore=requests.filter(r=>r.command==='start_inventory').length;el('apiKey').value='';await el('scanInventory').onclick();assert(el('inventoryStartStatus').textContent.includes('API key'));el('apiKey').value='test-only';el('searchClearance').checked=false;await el('scanInventory').onclick();assert(el('inventoryStartStatus').textContent.includes('clearance'));assert.equal(requests.filter(r=>r.command==='start_inventory').length,inventoryBefore);
 current={...current,id:'clarification-job',active:false,status:'NEEDS_HELP',reference_selection:null,reference_required:true,outcome:{reason:'Multiple obstacles ahead could match; clarify the reference'}};
 await pollTimer();assert.equal(el('searchReferencePanel').hidden,false);
 const prompts=messages.filter(m=>String(m).includes('Which obstacle do you mean?')).length;
 await pollTimer();assert.equal(messages.filter(m=>String(m).includes('Which obstacle do you mean?')).length,prompts);
 current={...current,status:'PREPARED',reference_required:false,reference_selection:{candidate_id:'obstacle_1'},outcome:null};await pollTimer();assert.equal(el('searchReferencePanel').hidden,true);
 current={...current,status:'NEEDS_HELP',reference_required:false,reference_selection:{candidate_id:'obstacle_1'},outcome:{reason:'Selected obstacle changed or is no longer distinct; refresh obstacle choices'}};
 await pollTimer();await flush();assert.equal(el('searchReferencePanel').hidden,false);assert(el('searchReferenceOptions').innerHTML.includes('Choose 1'));
 console.log('Search UI start, exact heartbeat payload, stale polling and terminal lease tests passed');
})().catch(e=>{console.error(e);process.exitCode=1});
