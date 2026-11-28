/* Stationary camera inspection composes vision evidence with robot speech. */
(function(root){
const schema={type:'object',additionalProperties:false,required:['verdict','reason'],properties:{verdict:{type:'string',enum:['VISIBLE','NOT_VISIBLE','UNCERTAIN']},reason:{type:'string'}}};
function matches(text){return /\bred\s+cube\b/i.test(text)&&/\bcamera\b/i.test(text)&&/\b(check|see|look|visible|present)\b/i.test(text)&&!/^\s*(say|speak)\s*[,:]/i.test(text);}
async function run({capture,verify,speak,report,cancelled}){
 let result;
 try{const image=await capture();if(cancelled())return;result=await verify(image,schema);if(!result||!schema.properties.verdict.enum.includes(result.verdict)||typeof result.reason!=='string')throw Error('Invalid vision result');}
 catch(error){if(cancelled())return;report('Camera check unavailable: '+error.message);result={verdict:'UNCERTAIN',reason:'Camera or recognition unavailable'};}
 if(cancelled())return;
 const text={VISIBLE:'Yes, I see a red cube.',NOT_VISIBLE:'No, I do not see a red cube in this camera view.',UNCERTAIN:'I cannot tell whether a red cube is visible.'}[result.verdict];
 report(text+' '+result.reason);await speak(text);return result;
}
root.RobotCameraCheck={matches,run,schema};
})(typeof module==='object'?module.exports:window);
