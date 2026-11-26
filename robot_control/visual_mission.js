/* LLM proposes semantics; humans ground scene references until perception is commissioned. */
(function(){
const schema={type:'object',additionalProperties:false,required:['intent','target','reference','route_side','reference_frame','steps','stop_condition','clarification'],properties:{intent:{type:'string',enum:['FIND_AND_STOP','CLARIFY','UNSUPPORTED']},target:{type:'string'},reference:{type:'string'},route_side:{type:'string',enum:['RIGHT','LEFT','NONE']},reference_frame:{type:'string',enum:['ROBOT_AT_MISSION_START']},steps:{type:'array',items:{type:'string',enum:['OBSERVE','CONFIRM_REFERENCES','PLAN_BYPASS','NAVIGATE','FIND_TARGET','STOP']}},stop_condition:{type:'string'},clarification:{type:'string'}}};
function validateVisualSpec(spec){
 if(!spec||typeof spec!=='object'||Object.keys(schema.properties).some(k=>!(k in spec))||Object.keys(spec).some(k=>!(k in schema.properties)))throw Error('The LLM returned an incomplete mission specification.');
 for(const name of ['intent','route_side','reference_frame'])if(!schema.properties[name].enum.includes(spec[name]))throw Error('Unsupported mission '+name);
 for(const name of ['target','reference','stop_condition','clarification'])if(typeof spec[name]!=='string'||spec[name].length>2000)throw Error('Invalid mission '+name);
 if(!Array.isArray(spec.steps)||spec.steps.some(s=>!schema.properties.steps.items.enum.includes(s)))throw Error('Unsupported robot skill in mission');
 if(spec.intent==='FIND_AND_STOP'&&(!spec.target.trim()||!spec.steps.includes('FIND_TARGET')||spec.steps.at(-1)!=='STOP'))throw Error('Mission must identify a target and end with STOP.');
 if(spec.intent==='FIND_AND_STOP'&&spec.steps.join(',')!==(spec.route_side==='NONE'?'OBSERVE,CONFIRM_REFERENCES,FIND_TARGET,STOP':'OBSERVE,CONFIRM_REFERENCES,PLAN_BYPASS,NAVIGATE,FIND_TARGET,STOP'))throw Error('The proposed skill order is unsupported; ask for clarification.');
 return spec;
}
window.RobotVisualMission={schema,validate:validateVisualSpec};
})();
