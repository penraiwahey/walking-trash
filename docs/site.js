'use strict';
const $ = (s, r = document) => r.querySelector(s), $$ = (s, r = document) => [...r.querySelectorAll(s)];
const calm = matchMedia('(prefers-reduced-motion: reduce)'), small = matchMedia('(max-width: 700px)');

/* keep Thai compound words on one line (word joiner between their parts) */
const COMPOUND = ['จัด|เก็บ', 'คัด|แยก', 'CPT-|01', 'SPT-|01', 'ส|เปรย์', 'สูง|สุด', 'ต่ำ|สุด', 'ส่วน|ใหญ่', 'ปฏิบัติ|งาน', 'เจ้า|หน้าที่', 'หุ่น|ยนต์', 'ติด|ตั้ง', 'กระ|ป๋อ|ง', 'เพิ่ม|ขึ้น', 'พนัก|งาน', 'ถัด|ไป', 'ด้าน|ท้าย', 'ทาง|เดิน', 'ขน|ย้าย', 'ปิด|ผนึก', 'เก็บ|รักษา', 'ใช้|งาน'].map(c => [c.replaceAll('|', ''), c.replaceAll('|', '\u2060')]);
const texts = document.createTreeWalker($('main'), NodeFilter.SHOW_TEXT);
while (texts.nextNode()) { const n = texts.currentNode, t = COMPOUND.reduce((v, [a, b]) => v.replaceAll(a, b), n.data); if (t !== n.data) n.data = t; }

/* progress bar and current menu item */
const links = $$('.bar nav a'), marks = links.map(a => $(a.getAttribute('href')));
let current = null;
function onScroll() {
  const h = document.documentElement;
  h.style.setProperty('--p', h.scrollTop / Math.max(1, h.scrollHeight - innerHeight));
  let k = -1;
  marks.forEach((m, i) => { if (m.getBoundingClientRect().top < innerHeight * .45) k = i; });
  if (k === current) return;
  current = k;
  links.forEach((a, i) => i === k ? a.setAttribute('aria-current', 'true') : a.removeAttribute('aria-current'));
  if (k >= 0) { const n = links[k].parentElement; n.scrollLeft = links[k].offsetLeft - n.offsetLeft - n.clientWidth / 2 + links[k].offsetWidth / 2; }
}
addEventListener('scroll', onScroll, { passive: true });
onScroll();

/* menu on small screens */
const bar = $('.bar'), menuBtn = $('#menu');
function menu(open) {
  bar.classList.toggle('open', open);
  menuBtn.setAttribute('aria-expanded', open); menuBtn.textContent = open ? 'ปิด' : 'เมนู';
}
menuBtn.onclick = () => menu(!bar.classList.contains('open'));
links.forEach(a => a.addEventListener('click', () => menu(false)));
addEventListener('keydown', e => { if (e.key === 'Escape' && bar.classList.contains('open')) { menu(false); menuBtn.focus(); } });
document.addEventListener('click', e => { if (!bar.contains(e.target)) menu(false); });

/* films play only while visible */
let heroStopped = calm.matches;
const hero = $('.bgv'), heroBtn = $('#bgp');
const films = new IntersectionObserver(es => es.forEach(({ target: v, isIntersecting }) => {
  if (!isIntersecting) v.pause();
  else if (!calm.matches && !(v === hero && heroStopped)) v.play().catch(() => {});
}), { threshold: .35 });
$$('video[data-auto]').forEach(v => films.observe(v));
function heroLabel() { heroBtn.textContent = heroStopped ? 'เล่นภาพเคลื่อนไหว' : 'หยุดภาพเคลื่อนไหว'; heroBtn.setAttribute('aria-pressed', heroStopped); }
heroBtn.onclick = () => { heroStopped = !heroStopped; heroStopped ? hero.pause() : hero.play().catch(() => {}); heroLabel(); };
heroLabel();

/* numbered dots on pictures */
$$('.pic').forEach(p => p.dataset.spots.split('|').forEach((s, i) => {
  const [x, y] = s.split(','), d = document.createElement('i');
  d.textContent = i + 1; d.style.left = x + '%'; d.style.top = y + '%'; d.setAttribute('aria-hidden', 'true'); p.append(d);
}));

/* three hours of work: [minutes, isBreak, label] */
function track(el, walk, rest, label) {
  for (let t = 0, r = false; t < 180; r = !r) {
    const n = Math.min(r ? rest : walk, 180 - t), i = document.createElement('i');
    i.style.flex = `${n} 0 0`; if (r) i.className = 'c';
    i.textContent = r ? label : 'ทำงาน'; el.append(i); t += n;
  }
}
track($('#t1'), 25, 75, 'ชาร์จ'); track($('#t2'), 25, 5, '');

/* 3D viewer on demand */
$('#v3d').onclick = () => {
  if (small.matches) { location.href = 'crab3d/index.html'; return; }   // full screen on phones
  const b = $('#viewer'), f = document.createElement('iframe');
  f.src = 'crab3d/index.html'; f.title = 'แบบจำลองสามมิติของหุ่นยนต์ CPT-01'; f.allow = 'fullscreen';
  b.classList.add('on'); b.replaceChildren(f);
};

/* ---------------------------------------------------------------- map simulation */
(() => {
  const cv = $('#sim'), g = cv.getContext('2d'), W = 1000, H = 600, TAU = Math.PI * 2;
  const HOME = [110, 490], bot = new Image(); bot.src = 'img/crab-top.webp'; bot.onload = () => draw();
  const PATH = [[110, 100], [240, 90], [360, 90], [385, 170], [560, 170], [600, 90], [880, 90], [880, 300], [700, 300], [700, 400], [560, 420], [440, 430], [420, 520], [250, 520], HOME];
  const RED = [[250, 520], [420, 520], [440, 430], [560, 420], [668, 392], [700, 300], [660, 215], [560, 175], [482, 178], [385, 170], [360, 90], [110, 100], HOME];
  const TREES = [[250, 210, 40], [330, 425, 36], [770, 185, 42], [820, 430, 38], [640, 505, 34], [930, 540, 40], [180, 330, 30]];
  const COL = { r: '#ffc21a', g: '#2467bd', h: '#c9281a', l: '#6a45c9', w: '#ff6a13' };
  const SAY = { r: 'พบขวดพลาสติก จัดเก็บลงถุงสีเหลือง', g: 'พบซองขนม จัดเก็บลงถุงสีน้ำเงิน', h: 'พบขยะอันตราย บันทึกตำแหน่ง', l: 'พบทรัพย์สินที่อาจสูญหาย แจ้งเจ้าหน้าที่', w: 'ขยะมีขนาดใหญ่เกินกำหนด บันทึกตำแหน่ง' };
  const ITEMS = [['g', 128, 300], ['r', 190, 118], ['h', 470, 196], ['w', 520, 128], ['g', 690, 66], ['r', 900, 200], ['l', 790, 322], ['h', 660, 375], ['g', 560, 446], ['r', 452, 490], ['l', 330, 545], ['r', 200, 498]];
  let s, on = false, last = 0, seen = false, touched = false;
  const say = t => { const e = $('#sst'); if (e.textContent !== t) e.textContent = t; };
  function reset() {
    s = { x: HOME[0], y: HOME[1], a: -Math.PI / 2, path: PATH, i: 0, wait: 0, then: null, red: false, t: 0, drop: 0, items: ITEMS.map(([k, x, y]) => ({ k, x, y, st: 0 })), n: { r: 0, g: 0, h: 0, l: 0, w: 0 }, trail: [], person: 980 };
    count();
  }
  function count() { for (const k in s.n) $('#c-' + k).textContent = s.n[k]; }
  function pause(t, f) { s.wait = t; s.then = f || null; }
  function step(dt) {
    s.t += dt;
    s.person = 925 + 70 * Math.cos(s.t * .42);
    if (s.wait > 0) { s.wait -= dt; if (s.wait <= 0 && s.then) { const f = s.then; s.then = null; f(); } return; }
    const near = Math.hypot(s.person - s.x, 255 - s.y) < 52 && Math.abs(s.person - s.x) > 6;
    if (near) { say('ตรวจพบบุคคลอยู่ใกล้ หยุดชั่วคราว'); return; }
    let goal = s.path[s.i], pick = null;
    for (const o of s.items) {
      const d = Math.hypot(o.x - s.x, o.y - s.y);
      if (!s.red && o.st === 0 && d < 66) {
        if (o.k === 'r' || o.k === 'g') { pick = o; break; }
        o.st = 1; s.n[o.k]++; count(); say(SAY[o.k]); pause(1.3); return;
      }
      if (s.red && o.k === 'h' && o.st === 1 && d < 48) { say('จัดเก็บขยะอันตรายลงถุงสีแดง'); pause(1, () => { o.st = 2; }); return; }
    }
    if (pick) {
      if (Math.hypot(pick.x - s.x, pick.y - s.y) < 34) { say(SAY[pick.k]); pause(.9, () => { pick.st = 2; s.n[pick.k]++; count(); }); return; }
      goal = [pick.x, pick.y];
    } else say(s.red ? 'รอบเฉพาะ เดินไปยังตำแหน่งขยะอันตราย' : 'สำรวจพื้นที่ตามแผนที่');
    const dx = goal[0] - s.x, dy = goal[1] - s.y, d = Math.hypot(dx, dy), v = 118 * dt;
    let da = Math.atan2(dy, dx) - s.a; da = Math.atan2(Math.sin(da), Math.cos(da));
    s.a += Math.max(-5 * dt, Math.min(5 * dt, da));
    if (Math.abs(da) > 1.1) return;
    if (d <= v) {
      s.x = goal[0]; s.y = goal[1];
      if (!pick && ++s.i >= s.path.length) arrive();
    } else { s.x += dx / d * v; s.y += dy / d * v; }
    const q = s.trail[s.trail.length - 1];
    if (!q || Math.hypot(q[0] - s.x, q[1] - s.y) > 9) s.trail.push([s.x, s.y]);
  }
  function arrive() {
    if (!s.red) { say('กลับถึงสถานี ส่งถุงแยกตามประเภท และเปลี่ยนเป็นถุงสีแดง'); s.drop = 1; pause(2.6, () => { s.red = true; s.path = RED; s.i = 0; s.trail = []; }); s.i = 0; }
    else { say('ส่งถุงสีแดงเข้าตู้ขยะอันตราย แจ้งเจ้าหน้าที่ สิ้นสุดการปฏิบัติงาน'); s.drop = 2; s.i = 0; pause(5, reset); }
  }
  const disc = (x, y, r, c) => { g.fillStyle = c; g.beginPath(); g.arc(x, y, r, 0, TAU); g.fill(); };
  const box = (x, y, w, h, r, c) => { g.fillStyle = c; g.beginPath(); g.roundRect(x, y, w, h, r); g.fill(); };
  let tall = false;   // on phones the map is turned a quarter so that it fills the screen
  const upright = (x, y, f) => { g.save(); g.translate(x, y); if (tall) g.rotate(Math.PI / 2); f(); g.restore(); };
  const pin = (x, y, c) => upright(x, y, () => marker(0, 0, c));
  function marker(x, y, c) { g.fillStyle = c; g.strokeStyle = '#fff'; g.lineWidth = 2.5; g.beginPath(); g.moveTo(x, y); g.bezierCurveTo(x - 6, y - 14, x - 15, y - 18, x - 15, y - 29); g.arc(x, y - 29, 15, Math.PI, 0); g.bezierCurveTo(x + 15, y - 18, x + 6, y - 14, x, y); g.fill(); g.stroke(); disc(x, y - 29, 5, '#fff'); }
  function draw() {
    const k = cv.width / (tall ? H : W);
    if (tall) g.setTransform(0, -k, k, 0, 0, W * k); else g.setTransform(k, 0, 0, k, 0, 0);
    g.fillStyle = '#cfe6b8'; g.fillRect(0, 0, W, H);
    g.lineJoin = g.lineCap = 'round'; g.strokeStyle = '#efe3cb'; g.lineWidth = 62; g.beginPath(); g.moveTo(...HOME); PATH.forEach(p => g.lineTo(...p)); g.stroke();
    g.fillStyle = '#8fcbdc'; g.beginPath(); g.ellipse(535, 300, 105, 66, -.06, 0, TAU); g.fill(); g.strokeStyle = '#6fb3c6'; g.lineWidth = 3; g.stroke();
    for (const [x, y, r] of TREES) { disc(x + 4, y + 6, r, 'rgba(30,60,30,.18)'); disc(x, y, r, '#5b9c55'); disc(x - r * .25, y - r * .25, r * .55, '#74b56a'); }
    box(440, 92, 74, 22, 5, '#9a6b42'); g.fillStyle = '#7d5433'; g.fillRect(440, 101, 74, 3);
    /* station */
    box(18, 520, 190, 66, 10, '#1a1410'); box(18, 520, 190, 10, 5, '#ff6a13');
    [['#c9281a', 118], ['#2467bd', 147], ['#ffc21a', 176]].forEach(([c, x]) => box(x, 540, 24, 34, 4, c));
    g.fillStyle = '#fff'; g.font = '500 19px Kanit,sans-serif'; g.textAlign = 'center'; upright(58, 558, () => g.fillText('สถานี', 0, 6));
    if (s.drop) { disc(159, 560, 8, '#9cc3f5'); disc(188, 560, 8, '#fff0b8'); } if (s.drop > 1) disc(130, 560, 8, '#ff9d8f');
    /* trail */
    if (s.trail.length > 1) { g.strokeStyle = s.red ? 'rgba(201,40,26,.75)' : 'rgba(255,106,19,.75)'; g.lineWidth = 5; g.setLineDash([2, 12]); g.beginPath(); s.trail.forEach((p, i) => i ? g.lineTo(...p) : g.moveTo(...p)); g.stroke(); g.setLineDash([]); }
    /* objects and pins */
    for (const o of s.items) {
      if (o.st === 2) continue;
      if (o.k === 'l') { box(o.x - 11, o.y - 8, 22, 16, 4, '#7b4a2a'); g.fillStyle = '#e0b98a'; g.fillRect(o.x + 3, o.y - 3, 8, 6); }
      else if (o.k === 'w') box(o.x - 20, o.y - 13, 40, 26, 3, '#b98d5b');
      else if (o.k === 'r') { box(o.x - 12, o.y - 5, 18, 10, 4, '#58aeb5'); box(o.x + 5, o.y - 3, 7, 6, 2, '#eef'); }
      else if (o.k === 'g') box(o.x - 9, o.y - 7, 18, 14, 2, '#d9527c');
      else { box(o.x - 11, o.y - 6, 20, 12, 3, '#3b3b3b'); box(o.x + 8, o.y - 3, 4, 6, 1, '#d0d0d0'); }
      if (o.st === 1) pin(o.x, o.y - 6, COL[o.k]);
    }
    /* person */
    disc(s.person + 2, 258, 15, 'rgba(0,0,0,.15)'); box(s.person - 9, 240, 18, 30, 9, '#35607e'); disc(s.person, 255, 9, '#3a2a20');
    /* robot */
    g.save(); g.translate(s.x, s.y); g.strokeStyle = s.red ? 'rgba(201,40,26,.5)' : 'rgba(255,106,19,.55)'; g.lineWidth = 2.5; g.beginPath(); g.arc(0, 0, 66 , 0, TAU); g.stroke(); g.fillStyle = s.red ? 'rgba(201,40,26,.1)' : 'rgba(255,106,19,.12)'; g.fill();
    g.rotate(s.a + Math.PI / 2 + Math.sin(s.t * 11) * (on && s.wait <= 0 ? .035 : 0)); if (bot.complete && bot.naturalWidth) g.drawImage(bot, -35, -34, 70, 67.4); else disc(0, 0, 24, '#ff6a13'); g.restore();
  }
  function loop(t) { if (!on || !seen) { last = 0; return; } const dt = last ? Math.min(.05, (t - last) / 1000) : 0; last = t; step(dt); draw(); requestAnimationFrame(loop); }
  function set(v) { on = v; $('#sp').textContent = on ? 'หยุดชั่วคราว' : 'ดำเนินการต่อ'; if (on && seen) { last = 0; requestAnimationFrame(loop); } }
  function fit() { const was = tall; tall = small.matches; if (tall !== was) cv.width = 0; const w = Math.round(cv.clientWidth * Math.min(2, devicePixelRatio || 1)); if (w && Math.abs(w - cv.width) > 2) { cv.width = w; cv.height = Math.round(tall ? w * W / H : w * H / W); } draw(); }
  $('#sp').onclick = () => { touched = true; set(!on); };
  $('#sr').onclick = () => { touched = true; reset(); draw(); if (!on) set(true); };
  reset(); new ResizeObserver(fit).observe(cv); document.fonts.ready.then(draw);
  new IntersectionObserver(([e]) => { const was = seen; seen = e.isIntersecting; if (seen && !touched && !on && !calm.matches) set(true); else if (seen && !was && on) { last = 0; requestAnimationFrame(loop); } }, { threshold: .25 }).observe(cv);
  window.simStep = (sec, n = 1 / 30) => { for (let t = 0; t < sec; t += n) step(n); draw(); return s; };
})();

/* ---------------------------------------------------------------- lost and found sample */
(() => {
  const wrap = d => `<svg viewBox="0 0 104 84" aria-hidden="true"><rect width="104" height="84" fill="#b9b1a4"/><path d="M0 28h104M0 58h104M34 0v28M72 28v30M22 58v26M84 58v26" stroke="#a39a8c" stroke-width="2"/>${d}</svg>`;
  const ART = {
    wallet: wrap('<g transform="rotate(-9 52 42)"><rect x="24" y="24" width="56" height="38" rx="6" fill="#7b4a2a"/><path d="M24 34h56" stroke="#5c351c" stroke-width="3"/><rect x="62" y="40" width="22" height="12" rx="5" fill="#a86b41"/><circle cx="69" cy="46" r="2.6" fill="#f2d9a8"/></g>'),
    key: wrap('<g fill="none" stroke="#3a3f45" stroke-width="6" stroke-linecap="round"><circle cx="36" cy="44" r="12"/><path d="M47 48l32 12M70 57l-4 9M79 60l-3 8"/></g><circle cx="26" cy="30" r="9" fill="#ff6a13"/>'),
    phone: wrap('<g transform="rotate(24 52 42)"><rect x="34" y="12" width="34" height="60" rx="7" fill="#1a1410"/><rect x="38" y="19" width="26" height="44" rx="2" fill="#6f8fa8"/></g>'),
    umbrella: wrap('<path d="M16 60L78 22q14 4 10 18z" fill="#c9281a"/><path d="M16 60l-6 5M82 32l9-6q7-2 5 5" stroke="#1a1410" stroke-width="4" fill="none" stroke-linecap="round"/>')
  };
  const form = $('#lform'), out = $('#lout'), sim = $('#lsim'), kind = $('#lk'), place = $('#lp'), file = $('#lu'), name = $('#ln');
  let url = null, post = null;
  file.onchange = () => { if (url) URL.revokeObjectURL(url); const f = file.files[0]; url = f && f.type.startsWith('image/') ? URL.createObjectURL(f) : null; name.textContent = url ? f.name : 'เลือกภาพ (ไม่บังคับ)'; };
  function note(pic, title, text, hit) {
    const d = document.createElement('div'); d.className = 'nt' + (hit ? ' hit' : '');
    if (pic.startsWith('<svg')) d.innerHTML = pic; else { const i = new Image(); i.src = pic; i.alt = 'ภาพที่ส่งมา'; d.append(i); }
    const p = document.createElement('div'), b = document.createElement('b'), t = document.createElement('div');
    b.textContent = title; t.textContent = text; p.append(b, t); d.append(p); return [d, p, t];
  }
  form.onsubmit = e => {
    e.preventDefault();
    post = { k: kind.value, label: kind.selectedOptions[0].text, place: place.value };
    out.replaceChildren(note(url || ART[post.k], 'รายการแจ้งใหม่: ' + post.label, 'บริเวณที่สูญหาย: ' + post.place)[0]);
    sim.disabled = false;
  };
  sim.onclick = () => {
    if (!post) return;
    sim.disabled = true;
    const [d, p, t] = note(ART[post.k], 'ตรวจพบสิ่งของที่มีลักษณะใกล้เคียง', `${post.label} บริเวณ${post.place} บันทึกตำแหน่งลงในแผนที่แล้ว`, true), b = document.createElement('button');
    b.type = 'button'; b.className = 'btn dark'; b.textContent = 'จัดเก็บแล้ว';
    b.onclick = () => { b.remove(); t.textContent = 'เก็บรักษาไว้ในตู้ทรัพย์สินสูญหาย และแจ้งเจ้าของให้มายืนยันรายละเอียด'; sim.disabled = false; };
    p.append(b); out.append(d);
  };
})();
