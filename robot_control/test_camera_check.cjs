const assert=require('node:assert/strict');
const {RobotCameraCheck:c}=require('./camera_check.js');
(async()=>{
assert(c.matches('Check the robot camera for a red cube and speak yes or no'));
assert(c.matches('Can you see a red cube in the camera?'));
assert(!c.matches('Find the red cube behind the obstacle'));
assert(!c.matches('Say, the camera sees a red cube'));
for(const [verdict,word] of [['VISIBLE','Yes'],['NOT_VISIBLE','No'],['UNCERTAIN','I cannot']]){
 const spoken=[];await c.run({capture:async()=> 'fresh-image',verify:async image=>{assert.equal(image,'fresh-image');return{verdict,reason:'evidence'};},speak:async text=>spoken.push(text),report:()=>{},cancelled:()=>false});assert.equal(spoken.length,1);assert(spoken[0].startsWith(word));
}
for(const fail of ['capture','verify','invalid']){
 const spoken=[];await c.run({capture:async()=>{if(fail==='capture')throw Error('stale');return 'image';},verify:async()=>{if(fail==='verify')throw Error('provider');return {verdict:'invented'};},speak:async t=>spoken.push(t),report:()=>{},cancelled:()=>false});assert(spoken[0].startsWith('I cannot'));
}
let cancelled=false,spoken=false;await c.run({capture:async()=> 'image',verify:async()=>{cancelled=true;return{verdict:'VISIBLE',reason:'cube'};},speak:async()=>{spoken=true;},report:()=>{},cancelled:()=>cancelled});assert(!spoken);
console.log('Camera check routing, evidence, verdicts, failures, cancellation passed');
})();
