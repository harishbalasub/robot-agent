/* Physical-robot camera monitor; never sends robot motion commands. */
(()=>{
  const el=id=>document.getElementById(id),panel=el('rosorinCameraDetails');
  if(!panel)return;
  let busy=false,frameVersions={};
  if(new URLSearchParams(location.search).get('robot')==='rosorin'){
    panel.open=true;document.body.classList.add('rosorin-monitor');document.title='ROSOrin Pro — Robot workspace';
    document.querySelector('header h1').textContent='ROSOrin Pro — Agentic UI';
    document.querySelector('header p').textContent='Live cameras · room mapping · path preview · navigation';
  }
  async function api(path,body){
    const r=await fetch('/api/robot/cameras/'+path,body===undefined?{cache:'no-store'}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const s=await r.json();if(!r.ok)throw new Error(s.error||'Camera gateway unavailable');return s;
  }
  async function refresh(){
    if(busy||(!panel.open&&!document.body.classList.contains('rosorin-monitor')))return;busy=true;
    try{
      const s=await api('state');el('rosorinCameraConnection').textContent=Object.values(s.cameras).every(c=>c.status==='LIVE')?'Both cameras live':'Camera status';
      for(const name of ['robot','workspace']){
        const c=s.cameras[name],status=el(name+'CameraStatus'),image=el(name+'CameraImage');
        status.textContent=c.status+(c.age_seconds===null?'':` · received ${c.age_seconds.toFixed(1)} s ago`)+(c.error?' · '+c.error:'');
        status.className='small '+(c.status==='LIVE'?'ok':'no');
        image.classList.toggle('stale-camera',c.status!=='LIVE');
        el(name+'CameraSource').textContent=c.input;
        if(c.status==='LIVE'){
          const version=c.metadata.stamp_ns??c.age_seconds;
          if(name==='workspace'||frameVersions[name]!==version){image.src='/api/robot/cameras/frame/'+name+'?t='+Date.now();frameVersions[name]=version;}
          image.alt=c.label+' live view';
        }else image.alt=c.label+' — '+c.status;
      }
    }catch(error){
      el('rosorinCameraConnection').textContent='Camera gateway unavailable';
      el('rosorinCameraMessage').textContent=error.message+'. This gateway may need restarting to load the camera extension.';
      for(const name of ['robot','workspace']){el(name+'CameraImage').classList.add('stale-camera');el(name+'CameraStatus').textContent='DISCONNECTED';}
    }finally{busy=false;}
  }
  async function change(path){
    el('connectRobotCameras').disabled=true;el('disconnectRobotCameras').disabled=true;el('rosorinCameraMessage').textContent=path==='start'?'Connecting camera sources…':'Disconnecting camera sources…';
    try{await api(path,{});frameVersions={};el('rosorinCameraMessage').textContent=path==='start'?'Read-only camera connection. Images are not automatically recorded.':'Camera capture disconnected.';await refresh();}
    catch(error){el('rosorinCameraMessage').textContent=error.message;}
    finally{el('connectRobotCameras').disabled=false;el('disconnectRobotCameras').disabled=false;}
  }
  el('connectRobotCameras').onclick=()=>change('start');el('disconnectRobotCameras').onclick=()=>change('stop');
  panel.addEventListener('toggle',refresh);setInterval(refresh,500);refresh();
})();
