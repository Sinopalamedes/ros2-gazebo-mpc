"""Bounded latest-image refresh, separate from task/state polling."""
SCRIPT=r'''
const frameURLs=new Map();
function releaseFrameURLs(){for(const url of frameURLs.values())URL.revokeObjectURL(url);frameURLs.clear();}
window.addEventListener('pagehide',releaseFrameURLs);
async function frames(){
 if(!alive)return;
 if(!document.hidden)for(const [key,id] of [['gazebo','gz'],['rviz','rv']]){
  const image=$(id);if(!image.getClientRects().length)continue;
  let next;
  try{
   const response=await fetch('/frame/'+key,{cache:'no-store'});if(!response.ok)continue;
   next=URL.createObjectURL(await response.blob());image.src=next;
   await image.decode();
   const previous=frameURLs.get(id);frameURLs.set(id,next);next=null;
   if(previous)URL.revokeObjectURL(previous);
  }catch(e){}finally{if(next)URL.revokeObjectURL(next);}
 }
 setTimeout(frames,document.hidden?500:100);
}
'''
