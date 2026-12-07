const assert=require('node:assert/strict');
const {RobotUISnapshot:{buildSnapshot,serializeContent}}=require('./ui_snapshot.js');
const t=text=>({nodeType:3,textContent:text});
const el=(tag,children=[],attrs={})=>({nodeType:1,tagName:tag.toUpperCase(),childNodes:children,getAttribute:n=>attrs[n]||null,alt:attrs.alt||''});
(async()=>{
 const chat=await serializeContent(el('div',[el('p',[t('You: Find <cube> & report')]),el('img',[],{src:'data:image/png;base64,AAAA',alt:'Viewpoint 2'}),el('div',[t('red cube')],{style:'position:absolute;left:20%'}),el('script',[t('bad()')]),el('input',[],{value:'secret'})]));
 assert(chat.includes('Find &lt;cube&gt; &amp; report'));assert(chat.includes('data:image/png;base64,AAAA'));assert(chat.includes('left:20%'));assert(!chat.includes('bad()'));assert(!chat.includes('secret'));
 const html=buildSnapshot({savedAt:'today',map:'data:image/png;base64,BBBB',skills:'NAVIGATE',mission:'<test>',objects:'door',trace:'ARRIVED',chatHTML:chat});
 for(const text of ['Skill Library','Mission Plan','Consolidated objects','Execution Trace','Chat · mission goal','data:image/png;base64,BBBB','Viewpoint 2'])assert(html.includes(text));
 assert(!html.includes('<script'));assert(html.includes('&lt;test&gt;'));
 const missing=await serializeContent(el('img',[],{src:'https://unavailable.invalid/image',alt:'missing capture'}));assert(missing.includes('Image unavailable at export'));
 console.log('Snapshot: escaped content, offline images, overlays, sections, missing images and inert controls passed');
})();
