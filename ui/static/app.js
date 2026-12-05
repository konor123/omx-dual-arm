'use strict';

const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'];
const JOINT_LABEL = { joint1: '1 베이스', joint2: '2', joint3: '3', joint4: '4', joint5: '5', gripper_joint_1: '그리퍼' };
const CONNECT_RAD = 0.5;      // the leader connects when every joint is this close (README 켜기 5)
const STALE = { joints: 0.5, guard: 1.5, monitor: 3.0, gate: 3.0, camera: 1.0 };
const DEG = 180 / Math.PI;
const MONITOR_FIRST_S = 35;

const S = {
  info: null, status: null, live: null, job: null, jobSince: 0, jobId: null,
  learn: null, ljob: null, ljobId: null, ljobSince: 0, ljobLines: [], tab: 'drive',
};

// ------------------------------------------------------------------ http

async function getJSON(url) {
  const r = await fetch(url, { cache: 'no-store' });
  const data = await r.json().catch(() => null);
  if (!r.ok) throw new Error((data && data.error) || `${r.status}`);
  return data;
}

async function postJSON(url, body = {}) {
  const r = await fetch(url, {
    method: 'POST', headers: { 'Content-Type': 'application/json', 'X-OMX-Panel': '1' }, body: JSON.stringify(body),
  });
  const data = await r.json().catch(() => null);
  if (!r.ok) throw new Error((data && data.error) || `${r.status}`);
  return data;
}

let toastTimer;
function toast(text, bad = false) {
  const t = $('#toast');
  t.textContent = text;
  t.className = 'toast' + (bad ? ' bad' : '');
  t.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { t.hidden = true; }, bad ? 7000 : 3500);
}

function confirmDialog(title, html, okLabel = '계속', danger = false) {
  const d = $('#confirm');
  $('#confirm-title').textContent = title;
  $('#confirm-body').innerHTML = html;
  const ok = $('#confirm-ok');
  ok.textContent = okLabel;
  ok.className = 'btn ' + (danger ? 'danger' : 'primary');
  d.returnValue = '';
  d.showModal();
  return new Promise((resolve) => d.addEventListener('close', () => resolve(d.returnValue === 'ok'), { once: true }));
}

// ------------------------------------------------------------------ tabs

function showTab(name) {
  S.tab = name;
  $$('.tabs button').forEach((b) => b.setAttribute('aria-selected', String(b.dataset.tab === name)));
  $('#tab-drive').hidden = name !== 'drive';
  $('#tab-learn').hidden = name !== 'learn';
  try { localStorage.setItem('omx-panel-tab', name); } catch (e) { /* storage unavailable */ }
  history.replaceState(null, '', `#${name}`);
  if (name === 'learn') refreshLearn();
  setCameraStreams(name === 'drive' && !document.hidden);
}

// ------------------------------------------------------------------ status chips

function chip(label, cls, title = '') {
  return `<span class="chip ${cls}" title="${esc(title)}">${esc(label)}</span>`;
}

function renderChips() {
  const st = S.status;
  if (!st) return;
  const env = st.start_env || {};
  const sets = (env.SETS || '').split(',').filter(Boolean);
  const multi = sets.length > 1;
  const out = [];
  if (!st.docker) out.push(chip('Docker 없음', 'bad'));
  out.push(chip(st.robot_container ? '로봇 컨테이너' : '로봇 컨테이너 꺼짐', st.robot_container ? 'on' : 'bad'));
  out.push(chip('Zenoh', st.zenoh ? 'on' : ''));
  out.push(chip(st.arms_up ? `팔 제어 ${st.control}` : '팔 꺼짐', st.arms_up ? 'on' : '', '세트마다 팔로워 1, 리더 1'));
  if (st.arms_up && env.MOCK === '1') out.push(chip('가상 하드웨어', 'warn'));
  out.push(chip(`카메라 ${st.cameras}`, st.cameras ? 'on' : ''));
  if (st.arms_up && multi) {
    out.push(chip(st.guard ? '충돌 방지' : '충돌 방지 꺼짐', st.guard ? 'on' : 'bad'));
  }
  if (st.arms_up && env.MOCK !== '1') out.push(chip(st.monitor ? '모터 기록' : '모터 기록 꺼짐', st.monitor ? 'on' : 'warn'));
  if (st.arms_up && env.LEADER === '0' && multi) out.push(chip(st.gate ? '정책 관문' : '정책 관문 꺼짐', st.gate ? 'on' : 'warn'));
  if (st.zenoh) out.push(chip(st.bridge ? '화면 중계' : '화면 중계 준비 중', st.bridge ? 'on' : 'warn'));
  out.push(chip(`보드 ${st.boards}`, st.boards ? 'on' : '', 'USB로 보이는 OpenRB-150 보드 수'));
  if (st.lerobot_server) out.push(chip('Cyclo 학습·추론 worker', 'on'));
  $('#chips').innerHTML = out.join('');
  const link = $('#cyclo-link');
  if (S.info) link.href = S.info.cyclo_url;
  link.classList.toggle('disabled', !st.cyclo_ui);
  link.title = st.cyclo_ui ? '' : 'Cyclo 웹 화면이 꺼져 있습니다. 켜기에서 "Cyclo 웹 화면 켜기"를 고르세요.';
}

// ------------------------------------------------------------------ cameras

function buildCameras() {
  const names = (S.info && S.info.cameras) || [];
  const box = $('#cams');
  if (!names.length) {
    box.innerHTML = '<div class="card cams-empty">configs/sets.yaml 에 카메라가 없습니다. 터미널에서 ./omx ports 로 top·side 카메라를 고릅니다.</div>';
    return;
  }
  box.innerHTML = names.map((n) => `
    <div class="cam" data-cam="${esc(n)}">
      <img alt="${esc(n)} 카메라" hidden>
      <div class="cam-empty">카메라 꺼짐<br><span class="hint">켜기 또는 카메라만 켜기</span></div>
      <div class="cam-name">${esc(n)}</div>
      <div class="cam-badge" hidden></div>
    </div>`).join('');
}

let streamsWanted = true;
function setCameraStreams(on) {
  streamsWanted = on;
  $$('.cam').forEach((el) => {
    const img = $('img', el);
    if (!on) { img.removeAttribute('src'); img.hidden = true; el.dataset.streaming = ''; }
  });
  updateCameras();
}

function updateCameras() {
  const live = S.live;
  const st = S.status;
  $$('.cam').forEach((el) => {
    const name = el.dataset.cam;
    const img = $('img', el);
    const empty = $('.cam-empty', el);
    const badge = $('.cam-badge', el);
    const cam = live && live.cameras && live.cameras[name];
    const fresh = cam && cam.age < STALE.camera;
    const failed = Number(el.dataset.retryAt || 0) > Date.now();
    const want = streamsWanted && st && st.bridge && cam && !failed;
    if (want && !el.dataset.streaming) {
      el.dataset.streaming = '1';
      img.onerror = () => { el.dataset.streaming = ''; el.dataset.retryAt = String(Date.now() + 3000); img.removeAttribute('src'); };
      img.src = `/camera/${encodeURIComponent(name)}?t=${Date.now()}`;
    }
    if (!want && el.dataset.streaming) {
      el.dataset.streaming = '';
      img.removeAttribute('src');
    }
    img.hidden = !want;
    empty.hidden = !!want;
    if (!want) {
      empty.innerHTML = failed ? '영상을 받지 못했습니다. 다시 연결합니다.'
        : st && (st.cameras || cam) && st.zenoh
        ? '영상을 기다리는 중'
        : '카메라 꺼짐<br><span class="hint">켜기 또는 카메라만 켜기</span>';
    }
    if (cam) {
      badge.hidden = false;
      badge.textContent = fresh ? '실시간' : `멈춤 ${cam.age.toFixed(1)} s`;
      badge.className = 'cam-badge' + (fresh ? '' : ' bad');
    } else {
      badge.hidden = true;
    }
  });
}

// ------------------------------------------------------------------ arms, guard, monitor, events

function fmtDeg(rad) { return rad == null ? '–' : (rad * DEG).toFixed(1); }

function ageTag(age, limit, okText) {
  if (age == null) return '<span class="tag bad">받지 못함</span>';
  if (age > limit) return `<span class="tag bad">끊김 ${age.toFixed(1)} s</span>`;
  return `<span class="tag on">${esc(okText)}</span>`;
}

function renderArms() {
  const sets = (S.info && S.info.sets) || [];
  const live = S.live;
  const st = S.status;
  const box = $('#arms');
  if (!sets.length) {
    box.innerHTML = '<div class="card">configs/sets.yaml 이 없습니다. 터미널에서 ./omx ports 를 먼저 실행합니다.</div>';
    return;
  }
  const guardModes = (live && live.topics && live.topics.guard && live.topics.guard.data && live.topics.guard.data.followers) || {};
  box.innerHTML = sets.map((name) => {
    const arms = (live && live.arms && live.arms[name]) || {};
    const f = arms.follower; const l = arms.leader;
    const val = (a, j) => { if (!a) return null; const i = a.names.indexOf(j); return i < 0 ? null : a.position[i]; };
    const names = JOINTS.filter((j) => (f && f.names.includes(j)) || (l && l.names.includes(j)));
    const rows = (names.length ? names : JOINTS).map((j) => {
      const fv = val(f, j); const lv = val(l, j);
      // The leader gripper reads on its own scale (sign flipped, gripper map); the connect check skips it too.
      const isGrip = j.startsWith('gripper');
      const d = !isGrip && fv != null && lv != null ? lv - fv : null;
      const far = d != null && Math.abs(d) > CONNECT_RAD;
      const show = (v) => (v == null ? '–' : isGrip ? v.toFixed(3) : fmtDeg(v));
      return `<tr><td>${esc(JOINT_LABEL[j] || j)}</td><td class="num">${show(fv)}</td><td class="num">${show(lv)}</td>
        <td class="num ${far ? 'far' : ''}">${d == null ? '–' : (d * DEG).toFixed(1)}</td></tr>`;
    }).join('');
    const g = guardModes[name];
    let tags = '';
    if (!st || !st.arms_up) tags = '<span class="tag">꺼짐</span>';
    else {
      tags = `팔로워 ${ageTag(f && f.age, STALE.joints, '받는 중')}`;
      if ((st.start_env || {}).LEADER !== '0') tags += ` 리더 ${ageTag(l && l.age, STALE.joints, '받는 중')}`;
      if (g) tags += g.mode === 'held' ? ' <span class="tag bad">■ 충돌 방지가 세움</span>' : ' <span class="tag on">따라감</span>';
      if (g && g.joint1_ok === false) tags += ' <span class="tag bad">1번 관절 ±90° 밖</span>';
    }
    return `<div class="card arm"><h3>${esc(name)} <span class="sub">도(°), 그리퍼는 rad · 차이 = 리더 − 팔로워</span></h3>
      <div class="meta">${tags}</div>
      <table><thead><tr><th>관절</th><th>팔로워</th><th>리더</th><th>차이</th></tr></thead><tbody>${rows}</tbody></table></div>`;
  }).join('');
}

function renderGuard() {
  const st = S.status;
  const t = S.live && S.live.topics && S.live.topics.guard;
  const box = $('#guard');
  if (!st || !st.guard) {
    box.innerHTML = '<p class="hint">두 세트를 충돌 방지와 함께 켜면 두 팔 사이 간격이 나옵니다.</p>';
    return;
  }
  if (!t) { box.innerHTML = '<span class="tag bad">충돌 방지 상태를 받지 못함</span>'; return; }
  const stale = t.age > STALE.guard;
  const gap = t.data && t.data.gap_m;
  const followers = (t.data && t.data.followers) || {};
  box.innerHTML = `<div class="state-line"><span class="big-num num">${gap == null ? '–' : (gap * 1000).toFixed(0)}</span> mm
      ${stale ? `<span class="tag bad">끊김 ${t.age.toFixed(1)} s</span>` : ''}</div>
    <dl class="kv">${Object.entries(followers).map(([n, f]) => `<dt>${esc(n)}</dt><dd>${
      f.mode === 'held' ? '<span class="tag bad">■ 세움</span>' : '<span class="tag on">따라감</span>'}
      ${f.has_state ? '' : ' <span class="tag bad">관절 상태 없음</span>'}</dd>`).join('')}</dl>`;
}

function renderMonitor() {
  const st = S.status;
  const t = S.live && S.live.topics && S.live.topics.monitor;
  const box = $('#monitor');
  const env = (st && st.start_env) || {};
  if (!st || !st.arms_up) { box.innerHTML = '<p class="hint">팔을 켜면 온도, 부하·전류, 하드웨어 오류, 공급 전압을 1초마다 봅니다.</p>'; return; }
  if (env.MOCK === '1') { box.innerHTML = '<p class="hint">가상 하드웨어에는 모터 상태가 없습니다.</p>'; return; }
  if (!st.monitor) { S.monitorSince = null; box.innerHTML = '<span class="tag warn">모터 상태 기록이 꺼져 있습니다</span>'; return; }
  if (!S.monitorSince) S.monitorSince = Date.now();
  if (!t) {
    // The recorder looks for the motors for up to 30 s before its first record (dxl_monitor --discovery-timeout).
    const waited = (Date.now() - S.monitorSince) / 1000;
    box.innerHTML = !st.bridge || !S.live ? '<span class="tag bad">■ 화면 중계가 없어 모터 상태를 볼 수 없습니다 · 터미널에서 ./omx monitor</span>'
      : waited > MONITOR_FIRST_S ? `<span class="tag bad">■ 모터 상태 기록을 ${waited.toFixed(0)} s 동안 받지 못함 · 구동을 멈추세요</span>`
        : `<span class="tag warn">첫 기록을 기다리는 중 (${waited.toFixed(0)} s)</span>`;
    return;
  }
  const d = t.data || {};
  const stale = t.age > STALE.monitor;
  const motors = Array.isArray(d.motors) ? d.motors : [];
  const temps = motors.map((m) => m.temp_c).filter((v) => v != null);
  const hot = temps.length ? Math.max(...temps) : null;
  const volts = motors.map((m) => m.voltage_v).filter((v) => v != null);
  const vmin = volts.length ? Math.min(...volts) : null;
  let head;
  if (stale) head = `<span class="tag bad">■ 기록 끊김 ${t.age.toFixed(0)} s · 구동을 멈추세요</span>`;
  else if (d.alarm) head = `<span class="tag bad">■ 경보: ${esc((d.reasons || []).join(', '))}</span>`;
  else head = '<span class="tag on">정상</span>';
  const hottest = motors.filter((m) => m.temp_c === hot).map((m) => `${m.set}/${m.arm} ${m.joint}`).join(', ');
  box.innerHTML = `<div class="state-line">${head}</div>
    <dl class="kv">
      <dt>최고 온도</dt><dd class="num">${hot == null ? '–' : `<b>${hot} °C</b> <span class="hint">${esc(hottest)}</span>`}</dd>
      <dt>최저 전압</dt><dd class="num">${vmin == null ? '–' : `${vmin} V`}</dd>
      <dt>모터</dt><dd class="num">${motors.length}개</dd>
    </dl>`;
}

const EVENT_SRC = { guard_event: '충돌 방지', monitor_alarm: '모터' };
function renderEvents() {
  const ev = (S.live && S.live.events) || [];
  const box = $('#events');
  const gate = S.live && S.live.topics && S.live.topics.gate;
  let gateLine = '';
  if (gate && gate.data && typeof gate.data === 'object') {
    const g = gate.data;
    gateLine = `<li class="${g.blocked ? 'alarm' : ''}"><time>지금</time><span class="src">관문</span><span>${
      g.active ? '모델 명령 통과 중' : '모델 명령 막음'}${g.stopping ? ' · 정지 중' : ''}${g.blocked ? ` · ${esc(g.blocked)}` : ''}</span></li>`;
  }
  if (!ev.length && !gateLine) { box.innerHTML = '<li class="empty">아직 없습니다.</li>'; return; }
  box.innerHTML = gateLine + ev.slice().reverse().map((e) => {
    const t = new Date(e.wall * 1000);
    const time = [t.getHours(), t.getMinutes(), t.getSeconds()].map((v) => String(v).padStart(2, '0')).join(':');
    let text = e.data;
    try { const o = JSON.parse(e.data); text = Object.entries(o).map(([k, v]) => `${k}=${typeof v === 'object' ? JSON.stringify(v) : v}`).join(' '); } catch (x) { /* plain text */ }
    return `<li class="${e.topic === 'monitor_alarm' ? 'alarm' : ''}"><time>${time}</time><span class="src">${esc(EVENT_SRC[e.topic] || e.topic)}</span><span>${esc(text)}</span></li>`;
  }).join('');
}

// ------------------------------------------------------------------ controls

function selectedSets() { return $$('#start-sets input:checked').map((i) => i.value); }

function buildControls() {
  const sets = (S.info && S.info.sets) || [];
  $('#start-sets').innerHTML = sets.length
    ? sets.map((s) => `<label class="check"><input type="checkbox" value="${esc(s)}" checked> ${esc(s)}</label>`).join('')
    : '<span class="hint">configs/sets.yaml 이 없습니다 (./omx ports)</span>';
  const poses = (S.info && S.info.poses) || [];
  $('#poses').innerHTML = poses.map((p) => `<button class="btn" data-pose="${esc(p)}">${esc(p)}</button>`).join('');
  $$('#poses button').forEach((b) => b.addEventListener('click', () => runPose(b.dataset.pose)));
}

function updateControls() {
  const st = S.status;
  const busy = S.job && S.job.running;
  const env = (st && st.start_env) || {};
  const up = st && st.arms_up;
  $('#btn-start').disabled = !st || !st.docker || up || busy || !selectedSets().length;
  $('#btn-cameras').disabled = !st || !st.docker || up || busy || (S.info && S.info.mock) || !(S.info && S.info.cameras.length);
  $('#btn-joints').disabled = !st || up || busy || (st && st.port_reader);
  $('#btn-interrupt').disabled = !busy;
  const poseOK = up && env.LEADER === '0' && env.GUARD !== '0' && (env.SETS || '').split(',').length > 1 && !busy;
  $$('#poses button').forEach((b) => { b.disabled = !poseOK; });
  const poses = (S.info && S.info.poses) || [];
  $('#pose-hint').textContent = !poses.length ? 'configs/poses.yaml 이 없습니다.'
    : poseOK ? '두 팔로워를 한 팔씩 그 자세로 옮깁니다.'
      : '두 세트를 "팔로워만"과 충돌 방지로 켠 뒤 씁니다.';
  const multi = selectedSets().length > 1;
  $('#opt-guard').disabled = !multi;
}

async function runCommand(body) {
  try {
    const job = await postJSON('/api/run', body);
    acceptJob(job);
  } catch (e) { toast(e.message, true); }
}

async function startArms() {
  const sets = selectedSets();
  const follower = $('input[name="mode"]:checked').value === 'follower';
  const guard = $('#opt-guard').checked;
  const multi = sets.length > 1;
  const mock = S.info && S.info.mock;
  let html = `<p>세트: <b>${esc(sets.join(', '))}</b> · ${follower ? '팔로워만' : '리더로 조종'}${mock ? ' · 가상 하드웨어' : ''}</p>`;
  if (!mock) {
    html += follower
      ? '<p>리더 없이 팔로워만 켭니다. 팔로워에 힘이 들어가고, 웹 화면에서 모델을 실행하면 스스로 움직입니다.</p>'
      : '<p>팔로워가 스스로 시작 자세로 움직입니다. 그 뒤 리더를 팔로워와 같은 모양으로 접으면 연결됩니다.</p>';
    html += '<p>팔로워 주변을 비우고 12 V 플러그를 손 닿는 곳에 두세요.</p>';
  }
  if (multi && !guard) {
    html += '<p class="warn">충돌 방지: 꺼짐. 두 팔이 서로 부딪혀도 아무것도 막지 않습니다. 자세 이동도 쓸 수 없습니다.</p>'
      + '<p class="warn">두 팔이 부딪힐 수 있는 자리에서는 손을 "모두 끄기"에 두세요.</p>';
  }
  if (!sets.length) return;
  if (!await confirmDialog('팔을 켭니다', html, '켜기')) return;
  runCommand({
    cmd: 'start', sets, no_leader: follower, guard: multi && guard,
    no_ui: !$('#opt-ui').checked, no_monitor: !$('#opt-monitor').checked,
  });
}

async function runPose(name) {
  if (!await confirmDialog(`자세 ${name}`, `<p>두 팔로워가 <b>${esc(name)}</b> 자세로 한 팔씩 움직입니다. 팔로워 주변을 비우세요.</p>`, '옮기기')) return;
  runCommand({ cmd: 'pose', pose: name });
}

async function stopAll() {
  const st = S.status;
  const busy = S.job && S.job.running;
  let html = '';
  if (busy) html += `<p>실행 중인 "${esc(S.job.label)}"에 먼저 Ctrl + C를 보내고, 끝나면 끕니다.</p>`;
  if (st && st.arms_up) html += '<p class="warn">프로그램을 끄면 팔로워에 힘이 풀립니다. 팔로워 그리퍼를 테이블에 내려놓거나 손으로 받치세요.</p>';
  html += '<p>정책 명령 관문, 웹 화면, 모터 상태 기록, 카메라, 팔 프로그램, Zenoh 순으로 끕니다.</p>';
  if (!await confirmDialog('모두 끕니다', html, '끄기', true)) return;
  toast('끄는 중입니다.');
  try { acceptJob(await postJSON('/api/stop')); } catch (e) { toast(e.message, true); }
}

// ------------------------------------------------------------------ job output

function acceptJob(job) {
  if (!job) return;
  if (job.id !== S.jobId) {
    S.jobId = job.id; S.jobSince = 0;
    $('#console').innerHTML = '';
  }
  S.job = job;
  appendLines(job.lines || []);
  S.jobSince = job.next;
  $('#job-label').textContent = `${job.label} · ./omx ${job.argv.join(' ')}`;
  renderJobState();
  updateControls();
  pollJob();
}

function lineClass(line) {
  if (line.startsWith('>>')) return 'hl';
  if (/경고|오류|못했|실패|Error|Traceback|끄지 않았|들려 있어/.test(line)) return 'err';
  return '';
}

function appendLines(lines) {
  if (!lines.length) return;
  const c = $('#console');
  const atBottom = c.scrollHeight - c.scrollTop - c.clientHeight < 30;
  const frag = document.createDocumentFragment();
  for (const line of lines) {
    const div = document.createElement('div');
    div.textContent = line;
    const cls = lineClass(line);
    if (cls) div.className = cls;
    frag.appendChild(div);
  }
  c.appendChild(frag);
  while (c.childNodes.length > 3000) c.removeChild(c.firstChild);
  if (atBottom) c.scrollTop = c.scrollHeight;
  const hl = lines.filter((l) => l.startsWith('>>')).pop();
  if (hl) S.bannerText = hl.replace(/^>>\s*/, '');
}

function renderJobState() {
  const job = S.job;
  const el = $('#job-state');
  if (!job) { el.textContent = ''; return; }
  el.textContent = job.running ? '실행 중' : `끝남 (종료 코드 ${job.rc})`;
  const banner = $('#banner');
  if (job.running && S.bannerText) { banner.textContent = S.bannerText; banner.hidden = false; } else { banner.hidden = true; }
  if (!job.running) S.bannerText = '';
}

let jobTimer;
function pollJob() {
  clearTimeout(jobTimer);
  if (!S.job || !S.job.running) return;
  jobTimer = setTimeout(async () => {
    try {
      const job = await getJSON(`/api/job?since=${S.jobSince}`);
      if (job && job.id === S.jobId) {
        S.job = job;
        appendLines(job.lines);
        S.jobSince = job.next;
        renderJobState();
        updateControls();
        if (!job.running) refreshStatus(true);
      }
    } catch (e) { /* the next poll tries again */ }
    pollJob();
  }, 500);
}

// ------------------------------------------------------------------ polling

async function refreshStatus() {
  try {
    const d = await getJSON('/api/status');
    S.status = d.status;
    if (d.job && d.job.id !== S.jobId) {
      const job = await getJSON('/api/job?since=0');
      acceptJob(job);
    } else if (d.job && S.job && d.job.running !== S.job.running && !S.job.running) {
      acceptJob(await getJSON(`/api/job?since=${S.jobSince}`));
    }
    renderChips();
    updateControls();
    updateCameras();
    if (d.bridge_note) toast(d.bridge_note, true);
  } catch (e) {
    $('#chips').innerHTML = chip('조작판 서버와 연결 끊김', 'bad');
  }
}

async function refreshLive() {
  if (S.status && S.status.bridge) {
    try { S.live = (await getJSON('/api/live')).live; } catch (e) { S.live = null; }
  } else {
    S.live = null;
  }
  if (S.tab === 'drive') {
    renderArms(); renderGuard(); renderMonitor(); renderEvents(); updateCameras();
  }
}

// ------------------------------------------------------------------ learning

function fmtTime(t) {
  if (!t) return '';
  const d = new Date(t * 1000);
  return d.toLocaleString('ko-KR', { month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', hour12: false });
}

function fmtDur(s) {
  if (!isFinite(s) || s < 0) return '';
  const h = Math.floor(s / 3600); const m = Math.round((s % 3600) / 60);
  return h ? `${h}시간 ${m}분` : `${m}분`;
}

function showKind(kind) {
  $$('#learn-kinds button').forEach((b) => b.setAttribute('aria-selected', String(b.dataset.kind === kind)));
  $$('.lform').forEach((f) => { f.hidden = f.dataset.kind !== kind; });
}

function fillSelect(sel, options, keep = true) {
  const old = sel.value;
  sel.innerHTML = options.map((o) => `<option value="${esc(o.value)}" ${o.disabled ? 'disabled' : ''}>${esc(o.label)}</option>`).join('')
    || '<option value="" disabled selected>없음</option>';
  if (keep && options.some((o) => o.value === old && !o.disabled)) sel.value = old;
}

function checkpointOptions(models) {
  const out = [];
  for (const m of models) {
    for (const c of m.checkpoints.slice().reverse()) out.push({ value: c.path, label: `${m.name} / ${c.name}`, model: m.name });
    if (m.exported) out.push({ value: m.exported, label: `${m.name} (내보낸 모델)`, model: m.name });
  }
  return out;
}

function renderLearn() {
  const L = S.learn;
  if (!L) return;
  const pol = $('#f-policy');
  if (!pol.options.length) {
    pol.innerHTML = Object.keys(L.presets).map((k) => `<option value="${k}">${k}</option>`).join('');
    pol.value = 'act';
    $('#f-task').innerHTML = Object.entries(L.tasks).map(([k, v]) => `<option value="${k}" title="${esc(v)}">${k}</option>`).join('');
    applyPreset();
  }
  const ds = L.datasets.map((d) => ({ value: d.path, label: `${d.name} · ${d.episodes ?? '?'}개${d.problem ? ' · 맞지 않음' : ''}`, disabled: !!d.problem }));
  $$('.ds-select').forEach((s) => fillSelect(s, ds));
  const cks = checkpointOptions(L.models);
  $$('.ck-select').forEach((s) => fillSelect(s, cks));
  suggestNames();

  $('#ds-table').className = 'data';
  $('#ds-table').innerHTML = '<thead><tr><th>이름</th><th>에피소드</th><th>프레임</th><th>fps</th><th>카메라</th><th>로봇</th></tr></thead><tbody>'
    + (L.datasets.length ? L.datasets.map((d) => `<tr><td><div>${esc(d.name)}</div>${d.problem ? `<div class="problem">${esc(d.problem)}</div>` : ''}</td>
      <td class="n">${d.episodes ?? ''}</td><td class="n">${d.frames ?? ''}</td><td class="n">${d.fps ?? ''}</td>
      <td>${esc(d.cameras.join(', '))}</td><td>${esc(d.robot || '')}</td></tr>`).join('')
      : '<tr class="empty-row"><td colspan="6">없습니다. Cyclo에서 녹화한 뒤 Data Tools &gt; Convert Dataset 으로 v3.0으로 바꾸거나, 시험용 데이터를 만듭니다.</td></tr>')
    + '</tbody>';

  $('#model-table').className = 'data';
  $('#model-table').innerHTML = '<thead><tr><th>이름</th><th>정책</th><th>스텝</th><th>Policy Path</th></tr></thead><tbody>'
    + (L.models.length ? L.models.map((m) => {
      const path = m.exported || (m.checkpoints.find((c) => c.name === 'last') || m.checkpoints[m.checkpoints.length - 1] || {}).path || '';
      return `<tr><td>${esc(m.name)}<div class="hint">체크포인트 ${m.checkpoints.length}개</div></td><td>${esc(m.policy || '')}</td>
        <td class="n">${m.steps ?? ''}</td><td><span class="path">${esc(path)}</span> <button class="btn small" data-copy="${esc(path)}">복사</button></td></tr>`;
    }).join('') : '<tr class="empty-row"><td colspan="4">아직 없습니다.</td></tr>')
    + '</tbody>';
  $$('#model-table [data-copy]').forEach((b) => b.addEventListener('click', () => copyText(b.dataset.copy)));

  $('#jobs-table').className = 'data';
  $('#jobs-table').innerHTML = '<thead><tr><th>시작</th><th>작업</th></tr></thead><tbody>'
    + (L.jobs.length ? L.jobs.map((j) => `<tr class="click ${j.id === S.ljobId ? 'sel' : ''}" data-job="${esc(j.id)}"><td class="num">${fmtTime(j.started)}</td><td>${esc(j.label)}</td></tr>`).join('')
      : '<tr class="empty-row"><td colspan="2">아직 없습니다.</td></tr>')
    + '</tbody>';
  $$('#jobs-table tr[data-job]').forEach((tr) => tr.addEventListener('click', () => selectLearnJob(tr.dataset.job)));

  const g = L.gpu;
  $('#gpu').innerHTML = g ? `<dl class="kv"><dt>장치</dt><dd>${esc(g.name)}</dd>
      <dt>사용률</dt><dd class="num">${g.util ?? '–'} %</dd>
      <dt>메모리</dt><dd class="num">${g.mem_used ?? '–'} / ${g.mem_total ?? '–'} MiB</dd>
      <dt>온도</dt><dd class="num">${g.temp ?? '–'} °C</dd></dl>`
    : '<p class="hint">nvidia-smi 로 GPU를 읽지 못했습니다.</p>';
  if (!L.image_present) $('#gpu').innerHTML += `<p class="problem">학습 이미지 ${esc(L.image)} 가 없습니다.</p>`;

  const running = L.container && L.container.status === 'running' ? L.container.job : null;
  if (!S.ljobId && (running || L.jobs.length)) selectLearnJob(running || L.jobs[0].id);
}

function copyText(text) {
  if (navigator.clipboard && window.isSecureContext) {
    navigator.clipboard.writeText(text).then(() => toast('복사했습니다.'), () => toast(text));
  } else {
    const ta = document.createElement('textarea');
    ta.value = text; document.body.appendChild(ta); ta.select();
    try { document.execCommand('copy'); toast('복사했습니다.'); } catch (e) { toast(text); }
    ta.remove();
  }
}

function applyPreset() {
  const L = S.learn; if (!L) return;
  const p = L.presets[$('#f-policy').value];
  $('#f-steps').value = p.steps;
  $('#f-batch').value = p.batch_size;
  $('#f-policy-note').textContent = p.pretrained
    ? `${p.pretrained}에서 미세조정합니다. Cyclo 추론 전에 내보내기가 필요합니다.`
    : '처음부터 학습합니다.';
  $('#f-name').dataset.auto = '1';
  suggestNames();
}

function suggestNames() {
  const name = $('#f-name');
  if (!name.value || name.dataset.auto === '1') {
    const ds = $('form[data-kind="train"] .ds-select').value || '';
    const base = ds.split('/').pop().replace(/_lerobot_v30$/, '').replace(/[^A-Za-z0-9_.-]/g, '_').slice(0, 40);
    const d = new Date();
    const stamp = `${String(d.getMonth() + 1).padStart(2, '0')}${String(d.getDate()).padStart(2, '0')}`;
    name.value = `${$('#f-policy').value}_${base || 'model'}_${stamp}`;
    name.dataset.auto = '1';
  }
  const ex = $('#f-export-name');
  if (!ex.value || ex.dataset.auto === '1') {
    const opt = checkpointOptions((S.learn && S.learn.models) || []).find((o) => o.value === $('#f-export-model').value);
    if (opt) { ex.value = `${opt.model}_cyclo`; ex.dataset.auto = '1'; }
  }
}

async function submitLearn(ev) {
  ev.preventDefault();
  const form = ev.currentTarget;
  const body = { kind: form.dataset.kind };
  for (const [k, v] of new FormData(form).entries()) body[k] = v;
  const L = S.learn || {};
  const st = S.status || {};
  const warn = [];
  if (L.lerobot_server) warn.push('Cyclo의 LeRobot worker가 켜져 있습니다. 추론 중이면 GPU 메모리를 함께 써 둘 다 느려지거나 메모리가 모자랄 수 있습니다.');
  if (st.arms_up && (st.start_env || {}).LEADER === '0') warn.push('팔로워만 켠 상태입니다. 모델을 실행 중이면 학습을 나중에 시작하세요.');
  if (warn.length && !await confirmDialog('GPU를 함께 씁니다', warn.map((w) => `<p>${esc(w)}</p>`).join(''), '시작')) return;
  try {
    const meta = await postJSON('/api/learn/run', body);
    toast(`${meta.label} 시작`);
    S.ljobId = null;
    await refreshLearn();
    selectLearnJob(meta.id);
  } catch (e) { toast(e.message, true); }
}

function selectLearnJob(id) {
  if (S.ljobId === id) return;
  S.ljobId = id; S.ljobSince = 0; S.ljobLines = [];
  $('#ljob-log').textContent = '';
  $$('#jobs-table tr[data-job]').forEach((tr) => tr.classList.toggle('sel', tr.dataset.job === id));
  pollLearnJob(true);
}

let ljobTimer;
async function pollLearnJob(now = false) {
  clearTimeout(ljobTimer);
  if (!S.ljobId) return;
  const tick = async () => {
    try {
      const d = await getJSON(`/api/learn/job?id=${encodeURIComponent(S.ljobId)}&since=${S.ljobSince}`);
      if (d.meta.id !== S.ljobId) return;
      S.ljob = d;
      const log = $('#ljob-log');
      const atBottom = log.scrollHeight - log.scrollTop - log.clientHeight < 30;
      if (d.lines.length) {
        S.ljobLines = S.ljobLines.concat(d.lines);
        if (S.ljobLines.length > 3000) S.ljobLines = S.ljobLines.slice(-3000);
        log.textContent = S.ljobLines.join('\n');
        if (atBottom || S.ljobSince === 0) log.scrollTop = log.scrollHeight;
      }
      S.ljobSince = d.next;
      renderLearnJob();
    } catch (e) { /* tries again */ }
    if (S.tab === 'learn' || (S.ljob && S.ljob.running)) ljobTimer = setTimeout(tick, S.ljob && S.ljob.running ? 2000 : 6000);
  };
  if (now) tick(); else ljobTimer = setTimeout(tick, 2000);
}

function renderLearnJob() {
  const d = S.ljob;
  if (!d) return;
  const m = d.meta;
  $('#ljob-title').textContent = m.label;
  $('#ljob-cmd').textContent = '$ ' + m.command;
  const pill = $('#ljob-pill');
  const exit = d.progress.exit;
  if (d.running) { pill.textContent = '실행 중'; pill.className = 'pill run'; }
  else if (exit === 0) { pill.textContent = '끝남'; pill.className = 'pill done'; }
  else if (exit != null) { pill.textContent = exit === 130 || exit === 2 ? `중단됨 (${exit})` : `실패 (${exit})`; pill.className = 'pill fail'; }
  else { pill.textContent = '멈춤'; pill.className = 'pill fail'; }
  $('#btn-lstop').disabled = !d.running;
  const total = m.total_steps;
  const prog = $('#ljob-progress');
  if (m.kind === 'train' && total) {
    prog.hidden = false;
    const step = Math.min(d.progress.step, total);
    const frac = step / total;
    $('#ljob-fill').style.width = `${(frac * 100).toFixed(1)}%`;
    let text = `${step.toLocaleString()} / ${total.toLocaleString()} 스텝 (${(frac * 100).toFixed(1)}%)`;
    const elapsed = (m.ended || Date.now() / 1000) - m.started;
    if (d.running && step > 0) text += ` · 지난 시간 ${fmtDur(elapsed)} · 남은 시간 약 ${fmtDur(elapsed * (1 - frac) / frac)}`;
    const last = d.progress.loss[d.progress.loss.length - 1];
    if (last) text += ` · loss ${last[1].toFixed(4)}`;
    $('#ljob-ptext').textContent = text;
  } else {
    prog.hidden = true;
  }
  const chartBox = $('#loss-chart');
  chartBox.hidden = !(m.kind === 'train' && d.progress.loss.length > 1);
  if (!chartBox.hidden) drawLoss(d.progress.loss);
  $('#ljob-note').textContent = m.output ? `결과: ${m.output}` : '';
}

// ------------------------------------------------------------------ loss chart (one series: no legend, the title names it)

let lossPoints = [];
function drawLoss(points, hover = null) {
  lossPoints = points;
  const canvas = $('#loss-canvas');
  const box = canvas.parentElement;
  const dpr = window.devicePixelRatio || 1;
  const W = box.clientWidth; const H = box.clientHeight;
  if (!W || !H) return;
  canvas.width = W * dpr; canvas.height = H * dpr;
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  const css = getComputedStyle(document.documentElement);
  const cGrid = css.getPropertyValue('--grid').trim();
  const cText = css.getPropertyValue('--text-2').trim();
  const cLine = css.getPropertyValue('--series').trim();
  const cSurf = css.getPropertyValue('--surface').trim();
  const pad = { l: 52, r: 12, t: 8, b: 24 };
  const xs = points.map((p) => p[0]); const ys = points.map((p) => p[1]);
  const x0 = 0; const x1 = Math.max(...xs);
  // Loss is not negative: the axis starts at 0 and ends on a round tick above the largest value.
  const raw = Math.max(...ys, 1e-6) / 4;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const stepY = [1, 2, 2.5, 5, 10].map((k) => k * mag).find((v) => v >= raw);
  const y0 = 0; const y1 = stepY * 4;
  const digits = Math.max(0, -Math.floor(Math.log10(stepY)) + (stepY / mag === 2.5 ? 1 : 0));
  const X = (v) => pad.l + (v - x0) / (x1 - x0 || 1) * (W - pad.l - pad.r);
  const Y = (v) => pad.t + (1 - (v - y0) / (y1 - y0)) * (H - pad.t - pad.b);
  ctx.font = '11px system-ui, sans-serif';
  ctx.lineWidth = 1;
  ctx.strokeStyle = cGrid; ctx.fillStyle = cText;
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (let i = 0; i <= 4; i++) {
    const v = y0 + (y1 - y0) * i / 4; const y = Math.round(Y(v)) + 0.5;
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(W - pad.r, y); ctx.stroke();
    ctx.fillText(v.toFixed(digits), pad.l - 6, y);
  }
  ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  for (let i = 0; i <= 4; i++) {
    const v = x0 + (x1 - x0) * i / 4;
    ctx.textAlign = i === 0 ? 'left' : i === 4 ? 'right' : 'center';
    ctx.fillText(v >= 1000 ? `${(v / 1000).toFixed(v % 1000 ? 1 : 0)}K` : String(Math.round(v)), X(v), H - pad.b + 6);
  }
  ctx.strokeStyle = cLine; ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  ctx.beginPath();
  points.forEach((p, i) => { const x = X(p[0]); const y = Y(p[1]); if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y); });
  ctx.stroke();
  const tip = $('#loss-tip');
  if (hover != null) {
    const p = points[hover];
    const x = X(p[0]); const y = Y(p[1]);
    ctx.strokeStyle = cText; ctx.lineWidth = 1; ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(Math.round(x) + 0.5, pad.t); ctx.lineTo(Math.round(x) + 0.5, H - pad.b); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = cLine; ctx.strokeStyle = cSurf; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(x, y, 4.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    tip.hidden = false;
    tip.textContent = `스텝 ${p[0].toLocaleString()} · loss ${p[1].toFixed(4)}`;
    const left = Math.min(Math.max(x + 10, 0), W - tip.offsetWidth - 4);
    tip.style.left = `${left}px`; tip.style.top = `${Math.max(0, y - 32)}px`;
  } else {
    tip.hidden = true;
  }
}

function lossHover(ev) {
  if (!lossPoints.length) return;
  const canvas = $('#loss-canvas');
  const r = canvas.getBoundingClientRect();
  const W = r.width; const padL = 52; const padR = 12;
  const x1 = Math.max(...lossPoints.map((p) => p[0]));
  const v = (ev.clientX - r.left - padL) / (W - padL - padR) * x1;
  let best = 0;
  lossPoints.forEach((p, i) => { if (Math.abs(p[0] - v) < Math.abs(lossPoints[best][0] - v)) best = i; });
  drawLoss(lossPoints, best);
}

async function refreshLearn() {
  try { S.learn = await getJSON('/api/learn'); renderLearn(); } catch (e) { toast(`학습 정보를 읽지 못했습니다: ${e.message}`, true); }
}

async function stopLearn() {
  if (!await confirmDialog('학습 작업 중단', '<p>실행 중인 작업에 Ctrl + C를 보냅니다. 학습이면 마지막으로 저장한 체크포인트까지 남습니다.</p>', '중단', true)) return;
  try { await postJSON('/api/learn/stop'); toast('중단을 보냈습니다.'); } catch (e) { toast(e.message, true); }
}

// ------------------------------------------------------------------ start

async function init() {
  $$('.tabs button').forEach((b) => b.addEventListener('click', () => showTab(b.dataset.tab)));
  $('#btn-start').addEventListener('click', startArms);
  $('#btn-stop').addEventListener('click', stopAll);
  $('#btn-cameras').addEventListener('click', () => runCommand({ cmd: 'cameras' }));
  $('#btn-joints').addEventListener('click', () => runCommand({ cmd: 'joints' }));
  $('#btn-interrupt').addEventListener('click', () => postJSON('/api/interrupt').catch((e) => toast(e.message, true)));
  $('#start-sets').addEventListener('change', updateControls);
  $$('#learn-kinds button').forEach((b) => b.addEventListener('click', () => showKind(b.dataset.kind)));
  $$('.lform').forEach((f) => f.addEventListener('submit', submitLearn));
  $('#f-policy').addEventListener('change', applyPreset);
  $('form[data-kind="train"] .ds-select').addEventListener('change', () => { if ($('#f-name').dataset.auto === '1') { $('#f-name').value = ''; suggestNames(); } });
  $('#f-name').addEventListener('input', (e) => { e.target.dataset.auto = ''; });
  $('#f-export-model').addEventListener('change', () => { if ($('#f-export-name').dataset.auto === '1') { $('#f-export-name').value = ''; suggestNames(); } });
  $('#f-export-name').addEventListener('input', (e) => { e.target.dataset.auto = ''; });
  $('#btn-lstop').addEventListener('click', stopLearn);
  const canvas = $('#loss-canvas');
  canvas.addEventListener('mousemove', lossHover);
  canvas.addEventListener('mouseleave', () => drawLoss(lossPoints));
  window.addEventListener('resize', () => { if (lossPoints.length) drawLoss(lossPoints); });
  // A hidden tab keeps no camera stream open: the browser allows only a few connections per page address.
  document.addEventListener('visibilitychange', () => setCameraStreams(!document.hidden && S.tab === 'drive'));
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { if (lossPoints.length) drawLoss(lossPoints); });

  try { S.info = await getJSON('/api/info'); } catch (e) { toast('조작판 서버에 닿지 않습니다.', true); return; }
  buildCameras();
  buildControls();
  let tab = 'drive';
  try { tab = localStorage.getItem('omx-panel-tab') || 'drive'; } catch (e) { /* storage unavailable */ }
  if (['#drive', '#learn'].includes(location.hash)) tab = location.hash.slice(1);
  showTab(tab === 'learn' ? 'learn' : 'drive');
  await refreshStatus();
  setInterval(refreshStatus, 1500);
  setInterval(refreshLive, 300);
  setInterval(() => { if (S.tab === 'learn') refreshLearn(); }, 5000);
  setInterval(async () => {   // configs may change while the page is open (./omx ports)
    try {
      const info = await getJSON('/api/info');
      if (JSON.stringify(info) !== JSON.stringify(S.info)) { S.info = info; buildCameras(); buildControls(); updateControls(); }
    } catch (e) { /* next time */ }
  }, 10000);
}

init();
