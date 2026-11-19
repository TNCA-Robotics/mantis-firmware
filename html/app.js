'use strict';
const $ = id => document.getElementById(id), all = q => document.querySelectorAll(q), D = 180 / Math.PI;
let info, state, live = false, seeded = false, busy = false, held = null, pending = null;
const note = s => { $('msg').textContent = s; };
const angle = q => Number.isFinite(q) ? (q * D).toFixed(1) + '°' : '—';
const activeTask = () => [1, 2, 3].includes(state?.task?.phase);
const movable = () => live && state?.startup === 2 && !state.stopped && state.network?.control && !activeTask();
function number(id, min, max) {
  const s = $(id).value.trim(), n = Number(s);
  if (!s || !Number.isFinite(n) || n < min || n > max) throw Error('请检查数值范围：' + min + ' ～ ' + max);
  return n;
}
function rates() {
  const spd = number('spd', 0, info?.speed_max ?? 4096), acc = number('acc', 0, info?.acc_max ?? 254);
  if (!Number.isInteger(spd) || !Number.isInteger(acc)) throw Error('速度和加速度须为整数');
  return {spd, acc};
}
function seed(i, q) {
  const e = $('q' + i);
  e.value = String(Number((q * D).toFixed(6)));
  // Keep exact replay radians so degree rounding cannot exceed a joint endpoint.
  e.dataset.shown = e.value; e.dataset.rad = String(q);
}
function target(i) {
  const r = info?.joint_limits?.[i], e = $('q' + i);
  if (!r) throw Error('尚未取得关节范围');
  if (e.value === e.dataset.shown) return Number(e.dataset.rad);
  return number('q' + i, r[0] * D, r[1] * D) / D;
}
function fill() {
  if (!live || !state?.valid || !state.replay_joints?.every(Number.isFinite)) throw Error('没有有效的实际关节状态');
  state.replay_joints.forEach((q, i) => seed(i, q)); seeded = true;
}
function render() {
  const s = state, n = s?.network || {};
  $('health').textContent = !live ? '设备未连接' : s.startup === 3 ? '启动失败 · 舵机 ' + s.fault_servo + ' · ' + s.fault : s.startup !== 2 ? '启动中 · ' + s.phase : s.stopped ? '已停止' : '就绪';
  $('state').textContent = !live ? '请检查设备连接；本地文件仅预览布局。' : '控制：' + ({serial:'串口',web:'网页',task:'本地任务',boot:'开机任务'}[s.source] || s.source) + ' · 舵机 ' + (s.servos || []).filter(v => v.online).length + '/5 · 电源 ' + (s.power_ok ? s.voltage_v.toFixed(2) + ' V' : '未知');
  $('source').textContent = n.control ? '交回串口控制' : '使用网页控制';
  $('source').disabled = !live || (!n.control && (s?.startup !== 2 || activeTask()));
  $('resume').disabled = !live || !s?.stopped;
  for (const b of all('[data-motion]')) b.disabled = !movable();
  for (const id of ['enable','disable','list','send','info','status']) $(id).disabled = !live;
  $('fill').disabled = !live || !s?.valid;
  for (let i = 0; i < 3; i++) $('a' + i).textContent = live && s.valid ? angle(s.joints[i]) : '—';
  $('grip').textContent = (live && s.valid ? angle(s.joints[3]) : '—') + ' · ' + (live ? ['空闲','夹持中','保持中'][s.gripper?.state] || '—' : '—');
  $('torque').textContent = !live ? '未知' : s.torque_enabled?.every(v => v === true) ? '全部使能' : s.torque_enabled?.every(v => v === false) ? '全部释放' : '未知 / 不一致';
  $('taskState').textContent = live && s.task ? (s.task.name || '无任务') + ' · ' + ({0:'空闲',1:'加载',2:'执行中',3:'等待',5:'完成',6:'失败',7:'已停止'}[s.task.phase] || s.task.phase) + ' · 步骤 ' + s.task.step + ' · ' + s.task.code : '—';
  if ($('diagnostics').open) {
    $('device').textContent = !live ? '未连接' : (info?.active_gripper_profile || '') + ' · Wi-Fi ' + ['关闭','AP','STA','AP+STA'][n.mode] + ' · AP ' + n.ap_ip + ' · STA ' + n.sta_ip;
    $('servos').replaceChildren();
    for (const v of live ? s.servos || [] : []) {
      const tr = document.createElement('tr');
      for (const x of [v.id,v.online?'是':'否',v.online?v.position:'—',v.online?v.current_ma:'—',v.diagnostics_ok?v.voltage_raw/10:'—',v.diagnostics_ok?v.temperature_c:'—']) {
        const td = document.createElement('td'); td.textContent = x; tr.append(td);
      }
      $('servos').append(tr);
    }
  }
}
function dropHold() { const h = held; held = null; return h; }
function priority(c) { return c?.T === 0 || c?.T === 243 ? 2 : c?.T === 123 && c.cmd === 0 ? 1 : 0; }
async function request(path, c) {
  const body = c ? JSON.stringify(c) : null;
  if (body && new TextEncoder().encode(body).length > 768) throw Error('JSON 超过 768 字节');
  const ac = new AbortController(), timer = setTimeout(() => ac.abort(), 1800);
  try {
    const r = await fetch(path, {signal:ac.signal, cache:'no-store', ...(body ? {method:'POST',headers:{'Content-Type':'application/json'},body} : {})});
    const data = await r.json();
    if (!r.ok || data.code === 'LOCAL_PROXY_ERROR') throw Error(data.message || 'HTTP ' + r.status);
    return data;
  } catch (e) { live = false; dropHold(); throw Error((body ? '连接中断，命令结果未知：' : '') + (ac.signal.aborted ? '请求超时，请检查设备连接' : e.message)); }
  finally { clearTimeout(timer); }
}
function finished() {
  busy = false;
  if (pending) { const c = pending; pending = null; void send(c); }
}
async function send(c, debug = false, quiet = false) {
  if (priority(c) || c.T !== 123) dropHold();
  if (busy) {
    if (priority(c)) { if (priority(c) >= priority(pending)) pending = c; }
    else if (!quiet) note('设备忙，请稍后重试');
    return null;
  }
  busy = true;
  try {
    const r = await request('/command', c);
    if (debug) $('reply').textContent = JSON.stringify(r, null, 2);
    if (r.ok === false) { dropHold(); throw Error(r.code || '命令失败'); }
    if (!quiet) note(r.pending ? '命令已接受；存储结果请查询状态' : '命令已处理');
    return r;
  } catch (e) { note(e.message); return null; }
  finally { finished(); render(); }
}
function release() {
  const h = dropHold();
  if (h) void send({T:123,m:0,axis:h.axis,cmd:0,spd:0}, false, true);
}
function run(fn) { try { const p = fn(); if (p?.catch) p.catch(e => note(e.message)); } catch (e) { note(e.message); } }
async function move(i, q = target(i)) {
  if (!movable()) throw Error('请先接管网页控制并确认设备就绪');
  await send(i === 3 ? {T:106,cmd:q,...rates()} : {T:101,joint:i+1,rad:q,...rates()});
}
async function poll() {
  if (busy || held || document.hidden || location.protocol === 'file:') return;
  busy = true;
  try {
    if (!info) {
      info = await request('/info');
      if (info.product !== 'Mantis') { info = null; throw Error('设备信息不匹配'); }
      $('version').textContent = '固件 ' + info.firmware;
      info.joint_limits.forEach((r,i) => { $('range'+i).textContent = r.map(angle).join(' ～ '); });
    }
    state = await request('/status'); live = state.ok !== false;
    if (state.active_gripper_profile && state.active_gripper_profile !== info.active_gripper_profile) { info = null; seeded = false; live = false; }
    if (!seeded && live && state.valid) fill();
  } catch (e) { live = false; note(e.message); }
  finally { finished(); render(); }
}
['底座','肩关节','肘关节'].forEach((name,i) => {
  $('joints').insertAdjacentHTML('beforeend', `<tr><td>${name}<br><small id="a${i}">—</small><span class="range" id="range${i}"></span></td><td><input id="q${i}" type="number" step="any" aria-label="${name}目标角度"></td><td><button class="jog" data-motion data-axis="${i+1}" data-dir="2" aria-label="${name}负向点动">−</button> <button class="jog" data-motion data-axis="${i+1}" data-dir="1" aria-label="${name}正向点动">＋</button></td><td><button id="m${i}" data-motion>发送</button></td></tr>`);
  $('m'+i).onclick = () => run(() => move(i));
});
for (const b of all('.jog')) {
  b.onpointerdown = e => run(() => {
    if (e.button !== 0 || !movable() || busy || held) return;
    const spd = number('jog',1,100); if (!Number.isInteger(spd)) throw Error('点动速度须为整数');
    e.preventDefault(); b.setPointerCapture(e.pointerId);
    held = {T:123,m:0,axis:Number(b.dataset.axis),cmd:Number(b.dataset.dir),spd};
    void send(held,false,true);
  });
  b.onpointerup = b.onpointercancel = b.onlostpointercapture = release;
  b.oncontextmenu = e => e.preventDefault();
}
$('source').onclick = () => send({T:409,cmd:!state?.network?.control});
$('stop').onclick = () => send({T:0});
$('taskStop').onclick = () => send({T:243});
$('resume').onclick = () => send({T:999});
$('home').onclick = () => send({T:100});
$('fill').onclick = () => run(fill);
$('open').onclick = () => run(() => move(3,info.joint_limits[3][1]));
$('close').onclick = () => run(() => move(3,info.joint_limits[3][0]));
$('gripMove').onclick = () => run(() => move(3));
$('enable').onclick = () => send({T:210,cmd:1});
$('disable').onclick = () => send({T:210,cmd:0});
$('run').onclick = () => run(() => {
  const name = $('task').value.trim(), times = number('times',1,10000);
  if (!/^[A-Za-z0-9_-][A-Za-z0-9_.-]{0,23}$/.test(name) || name.includes('..') || !Number.isInteger(times)) throw Error('请检查任务名和执行次数');
  return send({T:242,name,times});
});
let listOffset = 0;
$('list').onclick = async () => {
  const r = await send({T:200,offset:listOffset}); if (!r) return;
  if (!listOffset) $('tasks').replaceChildren();
  for (const f of r.files || []) if (f.name.endsWith('.mission')) {
    const o = document.createElement('option'); o.value = f.name.replace(/^\//,'').slice(0,-8); $('tasks').append(o);
  }
  listOffset = r.eof ? 0 : r.next;
  $('list').textContent = r.eof ? '刷新列表' : '加载更多';
};
$('send').onclick = () => run(() => {
  const c = JSON.parse($('json').value);
  if (!c || Array.isArray(c) || !Number.isInteger(c.T)) throw Error('请输入包含整数 T 的 JSON 对象');
  return send(c,true);
});
$('info').onclick = () => send({T:606},true);
$('status').onclick = () => send({T:104},true);
$('diagnostics').ontoggle = render;
window.addEventListener('blur',release);
window.addEventListener('pagehide',release);
document.addEventListener('visibilitychange',() => { if (document.hidden) release(); else void poll(); });
setInterval(() => { if (held && !busy) void send(held,false,true); },100);
setInterval(poll,1000);
render(); void poll();
