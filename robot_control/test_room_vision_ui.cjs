const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const source=fs.readFileSync(__dirname+'/search_ui.js','utf8');
const fn=source.slice(source.indexOf('async function answerVision('),source.indexOf('\nasync function poll()'));
let compiled,posted;const urls=[];
const context={visionBusy:null,handledVision:new Set(),lease:{mission_id:'mission'},job:{id:'mission'},Uint8Array,btoa:s=>Buffer.from(s,'binary').toString('base64'),encodeURIComponent,
 fetch:async url=>{urls.push(url);return {ok:true,arrayBuffer:async()=>new Uint8Array([1,2,3]).buffer}},
 compile:async(text,options)=>{compiled=options;return {objects:[]}},api:async(cmd,data)=>{posted=data},$:()=>({value:''}),bridge:{say(){}}};
vm.createContext(context);vm.runInContext(fn,context);
(async()=>{
 await context.answerVision({id:'request',inventory:true,observation_id:'current',map_observation_id:'current',previous_image_ids:['old1','old2'],prompt:'context',schema:{}});
 assert.deepEqual(urls,['/api/robot/search/frame.jpg?id=current','/api/robot/search/map.png?id=current','/api/robot/search/frame.jpg?id=old1','/api/robot/search/frame.jpg?id=old2']);
 assert.equal(compiled.images.length,4);assert.equal(compiled.images[1].mime_type,'image/png');assert.equal(posted.request_id,'request');
 console.log('Room vision sends current image, SLAM map, and previous images in documented order');
})().catch(e=>{console.error(e);process.exitCode=1});
