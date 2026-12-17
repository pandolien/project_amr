const {chromium}=require('playwright');const fs=require('fs');
(async()=>{const b=await chromium.launch();const p=await b.newPage();p.on('pageerror',e=>console.log('err',e.message));
await p.route('**/*',async rt=>{const u=rt.request().url();const m=u.match(/three@0\.147\.0\/(.*)$/);if(m)return rt.fulfill({path:'/tmp/t147/node_modules/three/'+m[1],contentType:'text/javascript'});return rt.continue();});
await p.goto('file:///tmp/gw/boar.html');await p.waitForFunction('window.GLB||window.ERR',null,{timeout:60000});
const e=await p.evaluate('window.ERR');if(e)console.log(e);const g=await p.evaluate('window.GLB');fs.writeFileSync('/tmp/gw/warboar.glb',Buffer.from(g,'base64'));console.log('ok',fs.statSync('/tmp/gw/warboar.glb').size);await b.close();})();
