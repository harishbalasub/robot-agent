/* Standalone, inert snapshot: explicit content allowlist, no settings or controls. */
(function(root){
const escape=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
function buildSnapshot(data){
 const section=(title,text)=>'<section><h2>'+escape(title)+'</h2><pre>'+escape(text||'No data available.')+'</pre></section>';
 const map=typeof data.map==='string'&&data.map.startsWith('data:image/png;base64,')?'<img alt="Latest live SLAM map with detected object markers" src="'+escape(data.map)+'">':'<p>No live SLAM map was available at export.</p>';
 return '<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta http-equiv="Content-Security-Policy" content="default-src \'none\'; img-src data:; style-src \'unsafe-inline\'"><title>ROSOrin mission snapshot</title><style>body{font:15px system-ui,sans-serif;color:#172033;background:#f4f6fa;margin:0 auto;padding:24px;max-width:1100px}section{background:white;border:1px solid #d7deea;border-radius:10px;padding:18px;margin:16px 0}h1{font-size:24px}h2{font-size:19px}pre{white-space:pre-wrap;overflow-wrap:anywhere;font:13px ui-monospace,monospace;line-height:1.5}img{display:block;width:100%;height:auto}p{color:#526176}@media print{body{padding:0;background:white}section{break-inside:avoid}}</style></head><body><h1>ROSOrin mission snapshot</h1><p>Saved '+escape(data.savedAt)+'</p><section><h2>Latest live SLAM map and detected objects</h2>'+map+'<p>'+escape(data.mapStatus)+'</p></section>'+section('Skill Library',data.skills)+section('Mission Plan',data.mission)+section('Validation',data.validation)+section('Behavior Tree',data.tree)+section('Consolidated objects',data.objects)+section('Execution Trace',data.trace)+'<section><h2>Chat · mission goal and image evidence</h2>'+(data.chatHTML||'<p>No chat history.</p>')+'</section>'+'</body></html>';
}
// Serialize only inert presentation nodes; preserve evidence bounding boxes.
async function serializeContent(node){
 if(node.nodeType===3)return escape(node.textContent);
 if(node.nodeType!==1)return '';
 const tag=node.tagName.toLowerCase();
 if(['script','style','input','textarea','select'].includes(tag))return '';
 if(tag==='img'){
  try{
   let src=node.getAttribute('src')||'';
   if(!/^data:image\/(png|jpeg|webp);base64,/.test(src)){
    const url=new URL(src,location.href);if(url.origin!==location.origin)throw Error('external image');
    const response=await fetch(url.href,{signal:AbortSignal.timeout(10000)});if(!response.ok)throw Error('image unavailable');
    const blob=await response.blob();if(!/^image\/(png|jpeg|webp)$/.test(blob.type))throw Error('unsupported image');
    src=await new Promise((resolve,reject)=>{const reader=new FileReader();reader.onload=()=>resolve(reader.result);reader.onerror=reject;reader.readAsDataURL(blob);});
   }
   return '<img src="'+escape(src)+'" alt="'+escape(node.alt)+'" style="'+escape(node.getAttribute('style')||'')+'">';
  }catch(e){return '<p>[Image unavailable at export: '+escape(node.alt||'evidence')+']</p>';}
 }
 const children=(await Promise.all(Array.from(node.childNodes,serializeContent))).join('');
 if(!['div','p','span','strong','b','em','i','pre','code','br','ul','ol','li','details','summary','h3','h4','label','button'].includes(tag))return children;
 const safeTag=tag==='button'?'span':tag;
 return '<'+safeTag+(tag==='details'?' open':'')+' style="'+escape(node.getAttribute('style')||'')+'">'+children+'</'+safeTag+'>';
}
root.RobotUISnapshot={buildSnapshot,serializeContent};
if(typeof document==='undefined')return;
const $=id=>document.getElementById(id),button=$('navSaveHtml');if(!button)return;
button.onclick=async()=>{
 button.disabled=true;button.textContent='Saving HTML…';
 try{
  const nav=root.RobotChatBridge?.getNavigationState?.()||{};
  const text=id=>$(id)?.textContent||'';
  const missionEvents=root.RobotMissionUI?.executionTrace?.()||[];
  const data={savedAt:new Date().toLocaleString(),map:nav.map?$('navMap').toDataURL('image/png'):null,
   mapStatus:'Navigation: '+(nav.status||'unavailable')+' · map '+(nav.map?.id||'unavailable')+' · '+(nav.connection_age_seconds==null?'connection age unknown':'connection update '+nav.connection_age_seconds.toFixed(1)+' seconds ago'),
   skills:text('robotSkillLibrary'),mission:text('searchStatus')+'\n\n'+text('searchSpec'),validation:text('searchValidation'),tree:text('searchTree'),
   objects:Array.from($('inventoryResults')?.querySelectorAll('p')||[],p=>p.textContent).join('\n')||text('inventoryResults'),trace:(missionEvents.length?'Mission events:\n'+JSON.stringify(missionEvents,null,2)+'\n\n':'')+text('searchTrace')};
  const chat=$('robotChatLog')?.cloneNode(true);
  data.chatHTML=chat?(await Promise.all(Array.from(chat.childNodes,serializeContent))).join(''):'';
  const url=URL.createObjectURL(new Blob([buildSnapshot(data)],{type:'text/html;charset=utf-8'}));
  const link=document.createElement('a');link.href=url;link.download='rosorin-mission-'+new Date().toISOString().replace(/[:.]/g,'-')+'.html';document.body.append(link);link.click();link.remove();setTimeout(()=>URL.revokeObjectURL(url),30000);
  root.RobotChatBridge?.say('Agent','Saved a standalone HTML snapshot with the displayed map, skills, mission plan, consolidated objects, trace and full chat with embedded evidence images.');
 }catch(error){root.RobotChatBridge?.say('Agent','HTML snapshot could not be saved: '+error.message);}
 finally{button.disabled=false;button.textContent='Save UI as HTML';}
};
})(typeof module==='object'?module.exports:window);
