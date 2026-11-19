// Browser logic against a fake transport only. No connection to hardware.
const fs = require('node:fs'), vm = require('node:vm'), assert = require('node:assert/strict');
const path = require('node:path');
const root = path.resolve(__dirname, '..');
const page = fs.readFileSync(path.join(root, 'mantis-firmware/web_page.h'), 'utf8');
const script = page.split('<script>')[1].split('</script>')[0];
function setup(handler = () => ({ok:true, code:'OK'})) {
  const elements = {}, calls = [], intervals = [], events = {};
  function element() { return {value:'',textContent:'',dataset:{},children:[],disabled:false,open:false,append(x){this.children.push(x);},replaceChildren(){this.children=[];},insertAdjacentHTML(){},setPointerCapture(){}}; }
  function get(id) { return elements[id] ||= element(); }
  const jogs = [1,2,3].flatMap(axis => [1,2].map(dir => Object.assign(element(),{dataset:{axis:String(axis),dir:String(dir)}})));
  const motions = [...jogs,...['m0','m1','m2','open','close','home','gripMove','run'].map(get)];
  const context = vm.createContext({
    document:{hidden:false,getElementById:get,querySelectorAll:q=>q==='.jog'?jogs:motions,createElement:element,addEventListener:(n,f)=>events[n]=f},
    window:{addEventListener:(n,f)=>events[n]=f}, location:{protocol:'file:'}, TextEncoder, AbortController,
    setTimeout:()=>1,clearTimeout(){},setInterval:f=>intervals.push(f),
    fetch:async (url, options)=>{ const c=options.body?JSON.parse(options.body):null; calls.push({url,c,options}); const data=await handler(url,c); return {ok:true,json:async()=>data}; }
  });
  vm.runInContext(script,context);
  const exec = s => vm.runInContext(s,context);
  exec(`info={product:'Mantis',firmware:'1.0.0',active_gripper_profile:'LEGACY_GRIPPER_V1',joint_limits:[[-Math.PI,Math.PI],[-1.57,1.57],[-.78,Math.PI],[0,1.5]],speed_max:4096,acc_max:254};state={ok:true,startup:2,valid:true,stopped:false,network:{control:true},task:{phase:0},joints:[0,0,0,1.50023321],replay_joints:[0,0,0,1.5],servos:[]};live=true;`);
  get('spd').value='600';get('acc').value='20';get('jog').value='10';get('times').value='1';get('task');
  return {exec,calls,elements,context,events,jogs,intervals};
}
(async () => {
  {
    let finish;
    const b=setup((u,c)=>c.T===606?new Promise(r=>finish=r):{ok:true});
    const inFlight=b.exec('send({T:606})');
    await b.exec('send({T:0});send({T:123,m:0,axis:1,cmd:0,spd:0})');
    assert.equal(b.exec('pending.T'),0);
    finish({ok:true});await inFlight;await new Promise(setImmediate);
    assert.deepEqual(b.calls.map(x=>x.c.T),[606,0]);
    console.log('PASS: stop survives an in-flight request and subsequent pointer release');
  }
  {
    let finish;
    const b=setup((u,c)=>c.cmd===1?new Promise(r=>finish=r):{ok:true});
    b.jogs[0].onpointerdown({button:0,pointerId:1,preventDefault(){}});
    b.jogs[0].onpointerup();
    assert.equal(b.exec('held'),null); assert.equal(b.exec('pending.cmd'),0);
    finish({ok:true}); await new Promise(setImmediate);
    assert.deepEqual(b.calls.map(x=>x.c.cmd),[1,0]);
    b.intervals[0](); assert.equal(b.calls.length,2);
    console.log('PASS: pointer release queues a stop and ends jog refresh');
  }
  {
    const b=setup();
    await assert.rejects(b.exec('move(0)'),/数值/);assert.equal(b.calls.length,0);
    b.exec('fill()');await b.exec('move(3)');
    assert.equal(b.calls[0].c.T,106);assert.equal(b.calls[0].c.cmd,1.5);
    b.elements.q0.value='90'; await b.exec('move(0)');
    assert.deepEqual(b.calls[1].c,{T:101,joint:1,rad:Math.PI/2,spd:600,acc:20});
    assert.ok(!('hand' in b.calls[1].c));
    b.elements.q0.value='181'; await assert.rejects(b.exec('move(0)'),/数值/);
    assert.equal(b.calls.length,2);
    console.log('PASS: empty/out-of-range targets rejected; exact replay endpoint; base target leaves gripper unchanged');
  }
  {
    const b=setup(()=>({ok:false,code:'E_CONTROL_SOURCE'}));
    await b.exec('send({T:101,joint:1,rad:0,spd:600,acc:20},true)');
    assert.match(b.elements.reply.textContent,/E_CONTROL_SOURCE/);assert.match(b.elements.msg.textContent,/E_CONTROL_SOURCE/);
    await b.exec('send({T:220,intro:"字".repeat(768)},true)');assert.equal(b.calls.length,1);
    assert.match(b.elements.msg.textContent,/768/);
    console.log('PASS: real firmware errors retained and frame limit counts UTF-8 bytes');
  }
  {
    const b=setup((u,c)=>c?.T===200?{ok:true,files:[{name:'boot.mission'},{name:'demo.mission'},{name:'readme.txt'}],eof:true}:{ok:true});
    await b.elements.list.onclick();assert.deepEqual(b.elements.tasks.children.map(x=>x.value),['boot','demo']);
    b.elements.task.value='demo'; b.elements.run.onclick();await new Promise(setImmediate);
    assert.deepEqual(b.calls.at(-1).c,{T:242,name:'demo',times:1});
    await b.elements.source.onclick();assert.deepEqual(b.calls.at(-1).c,{T:409,cmd:false});
    b.context.location.protocol='http:';b.context.document.hidden=true;
    await b.exec('poll()');assert.equal(b.calls.length,3);
    b.exec('state.task.phase=5;render()');assert.match(b.elements.taskState.textContent,/完成/);
    console.log('PASS: existing-task list/run, source switching, hidden-page polling pause and task phase labels');
  }
  assert.ok(!/T:\s*(220|222|223|224|228|231|603)\b/.test(script));
  assert.ok(page.includes('TNCA<span class="brandcn">天控智能</span> | Mantis'));
  assert.ok(page.includes('TNCA © 2026'));
  const source = fs.readFileSync(path.join(root,'html/app.js'),'utf8').split(/\r?\n/).map(s=>s.trim()).filter(Boolean).join('\n');
  assert.equal(script.trim(),source);
  console.log('PASS: no task-edit commands; branding and embedded script match editable source');
})().catch(e=>{console.error(e);process.exitCode=1;});
