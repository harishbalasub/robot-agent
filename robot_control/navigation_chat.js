/* Deliberately bounded command interpreter: never invents coordinates or skills. */
(function(root){
function parseRobotCommand(text){
 const raw=String(text).normalize('NFKC').trim();
 if(/^(stop speaking|stop speech|cancel speech|be quiet)[.!?]*$/i.test(raw))return{type:'stop_speech'};
 if(/^speech status[.!?]*$/i.test(raw))return{type:'speech_status'};
 const speech=raw.match(/^(?:say|speak)(?:\s*[:,]\s*|\s+)([\s\S]+)$/i);
 if(speech){let words=speech[1].trim();if((words.startsWith('"')&&words.endsWith('"'))||(words.startsWith("'")&&words.endsWith("'"))||(words.startsWith('“')&&words.endsWith('”')))words=words.slice(1,-1);return{type:'speak',text:words};}
 let s=String(text).normalize('NFKC').replace(/[\u200B-\u200D\uFEFF]/g,'').replace(/[−–]/g,'-').replace(/，/g,',').trim().toLowerCase();
 if((s.startsWith("'")&&s.endsWith("'"))||(s.startsWith('"')&&s.endsWith('"')))s=s.slice(1,-1).trim();
 s=s.replace(/[.!?]+$/,'');
 if(/^(stop|cancel|stop navigation|cancel navigation|stop mission)$/.test(s))return{type:'stop'};
 if(/^(status|mission status|robot status|where are you)$/.test(s))return{type:'status'};
 if(/^(connect|connect robot|connect map)$/.test(s))return{type:'connect'};
 if(/^(scan|scan room|scan the room|map|map room|map the room|start mapping|start room mapping)$/.test(s))return{type:'map'};
 if(/^(preview|preview path|plan path|plan a path|preview selected path|preview path to selected target)$/.test(s))return{type:'preview'};
 if(/^(navigate|go|go there|run mission|navigate selected route|navigate to selected target|go to selected target|follow selected path)$/.test(s))return{type:'navigate'};
 const match=s.match(/^(?:go to|navigate to|preview path to|plan path to|select target|target)\s+(?:x\s*=?\s*)?([+-]?(?:\d+(?:\.\d*)?|\.\d+))\s*[, ]\s*(?:y\s*=?\s*)?([+-]?(?:\d+(?:\.\d*)?|\.\d+))(?:\s*[, ]\s*(?:heading\s*=?\s*)?([+-]?(?:\d+(?:\.\d*)?|\.\d+))(?:\s*(?:degrees|deg|°))?)?$/);
 if(match)return{type:'target',goal:{x:Number(match[1]),y:Number(match[2]),heading:Number(match[3]||0)}};
 if(/^(?:go to|navigate to|preview path to|plan path to|select target|target)\s+(?:x\s*=?\s*)?[+\-\d.]/.test(s))return{type:'invalid_coordinates'};
 return{type:'unsupported'};
}
root.parseRobotCommand=parseRobotCommand;root.robotCommandBuild='coordinates-v2';
})(typeof module==='object'?module.exports:window);
