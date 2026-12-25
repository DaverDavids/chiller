#pragma once
#include <Arduino.h>

// WiFi setup page. Shown at / on the access point, and at /wifi otherwise.
const char PAGE_WIFI[] PROGMEM = R"====(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Chiller WiFi</title>
<style>
:root{color-scheme:light dark}
body{font:17px/1.45 system-ui,sans-serif;max-width:24rem;margin:0 auto;padding:1.5rem}
label{display:block;margin:1rem 0 .3rem}
input,button{font:inherit;width:100%;box-sizing:border-box;padding:.7rem;border-radius:8px;border:1px solid #8888}
button{margin-top:1.5rem;background:#17607a;color:#fff;border:0}
</style></head><body>
<h1>Chiller WiFi</h1>
<form action="/save" method="POST">
<label for="s">Network name</label><input id="s" name="ssid" maxlength="32" required autocapitalize="none">
<label for="p">Password</label><input id="p" name="pass" type="password" minlength="8" maxlength="63">
<button>Save and connect</button>
</form>
<p><a href="/control">Open chiller controls</a></p>
</body></html>
)====";

const char PAGE_WIFI_SAVED[] PROGMEM = R"====(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Chiller WiFi</title><style>:root{color-scheme:light dark}body{font:17px/1.45 system-ui,sans-serif;max-width:24rem;margin:0 auto;padding:1.5rem}</style></head>
<body><h1>Saved</h1>
<p>The chiller is connecting now. Join that same network, then open <a href="http://chiller.local/">chiller.local</a>.</p>
<p>If it cannot connect, the "chiller" network comes back so you can try again.</p>
</body></html>
)====";

// Main page. Polls /api/status and changes things with POSTs to /api/*.
const char PAGE_MAIN[] PROGMEM = R"====(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Chiller</title>
<style>
:root{color-scheme:light dark;
 --bg:#eef2f3;--card:#fff;--ink:#14252c;--dim:#566870;--line:#d5dee1;--unlit:#c3ced2;
 --on:#12805c;--wait:#b86a00;--bad:#b3261e;--badbg:#fbe9e7;--waitbg:#fdf1dd;--act:#17607a;--acton:#fff}
@media(prefers-color-scheme:dark){:root{
 --bg:#0e1719;--card:#182427;--ink:#e6eef0;--dim:#9bb0b6;--line:#2b3b40;--unlit:#3b4d53;
 --on:#3ecf9a;--wait:#ffb547;--bad:#ff8a80;--badbg:#3a1d1b;--waitbg:#35291a;--act:#7cc6de;--acton:#0e1719}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.45 system-ui,sans-serif}
main{max-width:34rem;margin:0 auto;padding:16px 16px 40px}
h1,h2,p{margin:0}
h2{font-size:1.05rem;font-weight:650}
section,details{background:var(--card);border-radius:14px;padding:16px;margin-top:12px}
.dim{color:var(--dim);font-size:.9rem}
.lamp{width:14px;height:14px;border-radius:50%;background:var(--unlit);flex:none}
.on .lamp{background:var(--on);box-shadow:0 0 0 4px color-mix(in srgb,var(--on) 25%,transparent)}
.wait .lamp{background:var(--wait);animation:flash .4s steps(1) infinite}
.held .lamp{background:var(--wait)}
.bad .lamp{background:var(--bad)}
@keyframes flash{50%{background:var(--unlit)}}
@media(prefers-reduced-motion:reduce){.wait .lamp{animation:none}}

#state{font-size:2rem;font-weight:700;line-height:1.15;letter-spacing:-.01em}
#detail{margin-top:4px;min-height:1.45em}
/* Laid out like the knob: Off top, Pump right, Chiller bottom, Both left */
#modes{display:grid;grid-template:"both off pump" auto "both knob pump" auto "both chill pump" auto/1fr auto 1fr;
 align-items:center;justify-items:center;gap:12px 14px;margin:18px auto 14px;padding:0;max-width:21rem;list-style:none}
#modes li{display:flex;flex-direction:column;align-items:center;gap:8px;color:var(--dim)}
#modes li:nth-child(1){grid-area:off;flex-direction:column-reverse}
#modes li:nth-child(2){grid-area:pump;justify-self:start;flex-direction:row}
#modes li:nth-child(3){grid-area:chill}
#modes li:nth-child(4){grid-area:both;justify-self:end;flex-direction:row-reverse}
#modes .lamp{width:20px;height:20px}
#modes .on,#modes .wait,#modes .held{color:var(--ink);font-weight:650}
#knob{grid-area:knob;width:104px;height:104px;border-radius:50%;background:var(--bg);border:2px solid var(--line);position:relative;transition:transform .25s}
#knob::after{content:"";position:absolute;left:50%;top:8px;width:8px;height:36px;margin-left:-4px;border-radius:4px;background:var(--ink)}
#knob.lost::after{display:none}
@media(prefers-reduced-motion:reduce){#knob{transition:none}}

.note{border-radius:14px;padding:14px 16px;margin-top:12px;background:var(--waitbg)}
.note.err{background:var(--badbg)}
.note b{display:block}
.note button{margin-top:10px}

.rows{margin-top:8px}
.row{display:flex;align-items:center;gap:12px;padding:10px 0;border-top:1px solid var(--line);min-height:52px}
.row:first-child{border-top:0}
.row>span:nth-child(2){flex:1;min-width:0}
.row small{display:block;color:var(--dim);font-size:.85rem}
.num{font-variant-numeric:tabular-nums}

button{font:inherit;font-weight:600;min-height:44px;padding:0 16px;border-radius:10px;border:1px solid var(--act);background:transparent;color:var(--act);cursor:pointer}
button.main{background:var(--act);color:var(--acton)}
button:disabled{border-color:var(--line);color:var(--dim);background:transparent;cursor:default}
button:focus-visible,input:focus-visible,summary:focus-visible{outline:3px solid var(--act);outline-offset:2px}
.row button{min-width:84px}

.gauge{position:relative;height:16px;border-radius:8px;background:var(--bg);margin:34px 0 30px}
#fill{height:100%;border-radius:8px;background:var(--act);width:0}
.mark{position:absolute;top:-5px;bottom:-5px;width:2px;background:var(--ink)}
.mark span{position:absolute;left:50%;transform:translateX(-50%);white-space:nowrap;font-size:.8rem;color:var(--dim)}
#mLow span{top:100%;margin-top:2px}
#mHigh span{bottom:100%;margin-bottom:2px}
.field{display:flex;align-items:center;gap:10px;margin-top:10px}
.field label{flex:1}
input{font:inherit;width:6rem;height:44px;padding:0 10px;border-radius:10px;border:1px solid var(--dim);background:var(--bg);color:var(--ink)}
.unit{width:1.6rem;color:var(--dim)}
.save{display:flex;align-items:center;gap:12px;margin-top:14px}
.msg{font-size:.9rem}.msg.ok{color:var(--on)}.msg.err{color:var(--bad)}
summary{font-weight:650;cursor:pointer;min-height:28px}
details h2{margin-top:22px}
#drainTime{font-size:2rem;font-weight:700;margin-top:8px}
button.main:disabled{background:transparent}
dl{display:grid;grid-template-columns:auto 1fr;gap:6px 16px;margin:12px 0 0}
dt{color:var(--dim)}dd{margin:0;text-align:right}
a{color:var(--act)}
.offline section,.offline details{opacity:.45}
</style></head>
<body><main>

<section>
  <h1 id="state">Connecting</h1>
  <p id="detail" class="num" role="status"></p>
  <ul id="modes"><li><i class="lamp"></i>Off</li><li><i class="lamp"></i>Pump</li><li><i class="lamp"></i>Chiller</li><li><i class="lamp"></i>Both</li><li id="knob" aria-hidden="true"></li></ul>
  <p class="dim">Follows the switch on the machine.</p>
</section>

<div id="notes"></div>

<section>
  <h2>Outputs</h2>
  <p class="dim" id="testHint"></p>
  <div class="rows" id="outputs"></div>
</section>

<section>
  <h2>Capacitor voltage</h2>
  <p class="dim">The compressor starts after the capacitor drains to the lower level and then charges to the upper one.</p>
  <div class="gauge"><div id="fill"></div>
    <div class="mark" id="mLow"><span></span></div><div class="mark" id="mHigh"><span></span></div></div>
  <p>Now <b id="capNow" class="num"></b> <span id="capDoing" class="dim"></span></p>
  <form id="capForm">
    <div class="field"><label for="high">Start compressor at</label><input id="high" type="number" inputmode="decimal" step="0.01" min="0" max="3.3" required><span class="unit">V</span></div>
    <div class="field"><label for="low">Counts as drained at</label><input id="low" type="number" inputmode="decimal" step="0.01" min="0" max="3.3" required><span class="unit">V</span></div>
    <div class="save"><button class="main">Save voltages</button><span class="msg" role="status"></span></div>
  </form>
</section>

<details>
  <summary>Setup and diagnostics</summary>
  <h2>Time the capacitor</h2>
  <p class="dim">How long it takes to drain is the wait between compressor runs. The compressor stays off during this.</p>
  <p id="drainTime" class="num"></p>
  <p id="drainText" class="num"></p>
  <div class="save"><button type="button" class="main" id="drainBtn"></button><span class="msg err" id="drainWhy" role="status"></span></div>
  <h2>Pump current cutoff</h2>
  <p class="dim">Stops the pump if the 12 V current reading goes above this. The reading is not calibrated, so set it a little above the highest normal reading. 0 turns the cutoff off until the next restart.</p>
  <dl class="num"><dt>Reading now</dt><dd id="rail"></dd><dt>Highest seen</dt><dd id="peak"></dd><dt>Times the pump was cut</dt><dd id="trips"></dd></dl>
  <form id="pumpForm">
    <div class="field"><label for="volts">Cut pump above</label><input id="volts" type="number" inputmode="decimal" step="0.01" min="0" max="3.3" required><span class="unit">V</span></div>
    <div class="save"><button class="main">Save cutoff</button><button type="button" id="peakReset">Reset readings</button><span class="msg" role="status"></span></div>
  </form>
  <h2>Light breathing</h2>
  <form id="breathForm">
    <div class="field"><label for="idle">One breath when off</label><input id="idle" type="number" inputmode="decimal" step="0.1" min="0.5" max="30" required><span class="unit">s</span></div>
    <div class="field"><label for="running">One breath when running</label><input id="running" type="number" inputmode="decimal" step="0.1" min="0.5" max="30" required><span class="unit">s</span></div>
    <div class="save"><button class="main">Save paces</button><span class="msg" role="status"></span></div>
  </form>
  <h2>Beep pitch</h2>
  <form id="buzzForm">
    <div class="field"><label for="hz">Pitch</label><input id="hz" type="number" inputmode="numeric" step="1" min="100" max="8000" required><span class="unit">Hz</span></div>
    <div class="save"><button class="main">Save pitch</button><span class="msg" role="status"></span></div>
  </form>
  <h2>Controller</h2>
  <dl class="num"><dt>Timer contact</dt><dd id="timer"></dd><dt>Last fault</dt><dd id="lastFault"></dd><dt>Running for</dt><dd id="uptime"></dd><dt>Last restart</dt><dd id="reset"></dd><dt>WiFi signal</dt><dd id="signal"></dd><dt>WiFi drops</dt><dd id="drops"></dd><dt>Last failed update</dt><dd id="ota"></dd></dl>
  <p style="margin-top:14px"><a href="/wifi">Change WiFi network</a></p>
</details>

</main>
<script>
var MODES = ['Off', 'Pump', 'Chiller', 'Pump and chiller'];
// test name, label, what the status field is called
var OUTPUTS = [
  ['pump', 'Pump', 'pump'], ['compressor', 'Compressor', 'compressor'], ['fan', 'Fan', 'fan'],
  ['charge', 'Capacitor charging', 'charge'], ['lights', 'Lights', 'lights'], ['buzzer', 'Buzzer', 'buzzer'],
  ['5v', '5 V output', null]
];
var $ = function (id) { return document.getElementById(id); };
var S = null, misses = 0, timer = 0, edited = {};

function text(el, t) { if (el.textContent !== t) el.textContent = t; }
function cls(el, c) { if (el.className !== c) el.className = c; }
function secs(ms) { return Math.ceil(ms / 1000) + ' s'; }
function span(ms) {
  var s = Math.floor(ms / 1000), m = Math.floor(s / 60), h = Math.floor(m / 60);
  return h ? h + ' h ' + m % 60 + ' min' : m ? m + ' min ' + s % 60 + ' s' : s + ' s';
}
function volts(v) { return v.toFixed(2) + ' V'; }

// ---- build the output rows once, then only update them ----
OUTPUTS.forEach(function (o) {
  var row = document.createElement('div');
  row.className = 'row';
  row.innerHTML = '<i class="lamp"></i><span><span></span><small class="num"></small></span><button type="button">Test</button>';
  row.children[1].firstChild.textContent = o[1];
  row.lastChild.onclick = function () {
    post('/api/test', { name: S && S.test === o[0] ? '' : o[0] }).then(function (e) { if (e) alertRow(row, e); });
  };
  $('outputs').appendChild(row);
  o.row = row;
});
function alertRow(row, message) { row.warnUntil = Date.now() + 4000; row.warn = message; render(); }

// fetch, but gives up after a while
function ask(url, ms, options) {
  var ctl = new AbortController();
  setTimeout(function () { ctl.abort(); }, ms);
  options.signal = ctl.signal;
  return fetch(url, options);
}
function post(url, data) {
  return ask(url, 8000, { method: 'POST', body: new URLSearchParams(data || {}) })
    .then(function (r) { return r.text().then(function (t) { return r.ok ? '' : t; }); })
    .catch(function () { return 'No answer from the chiller'; })
    .then(function (e) { poll(); return e; });
}

// ---- headline: what is happening, in one sentence ----
function headline(s) {
  if (s.updating) return ['Updating', s.compressor ? 'Stopping the compressor first' : 'Everything is off until the update is done.'];
  if (s.selected !== s.mode) {
    return [MODES[s.selected] + ' selected', (s.selected ? 'Turning on in ' : 'Turning off in ') + secs(s.modeMs)];
  }
  if (s.test) return ['Testing', outputName(s.test) + ', stops in ' + secs(s.testMs)];
  if (s.mode === 0) {
    if (s.stopping) return ['Turning off', 'Compressor stops in ' + secs(s.stopMs)];
    return ['Off', s.switchFault ? '' : 'Turn the switch to start.'];
  }
  if (!s.timer && !s.graceMs) return [MODES[s.mode], 'Waiting for the timer. Wind it to start.'];
  var parts = [];
  if (s.mode & 1) parts.push(s.pump ? 'Pump on' : s.pumpTripped ? 'Pump stopped' : 'Pump off');
  if (s.mode & 2) parts.push(compressorText(s));
  return [MODES[s.mode], parts.join('. ')];
}
function outputName(id) {
  for (var i = 0; i < OUTPUTS.length; i++) if (OUTPUTS[i][0] === id) return OUTPUTS[i][1];
  return id;
}
function compressorText(s) {
  if (s.fault) return 'Compressor stopped by a fault';
  if (s.stopping) return 'Compressor stops in ' + secs(s.stopMs);
  if (s.compressor) return 'Compressor on for ' + span(s.runMs);
  if (s.phase === 1) return 'Compressor starting, capacitor charging';
  if (s.draining) return 'Compressor waiting for the capacitor to drain';
  return 'Compressor off';
}

function notes(s) {
  var n = [];
  if (s.fault) n.push({ err: 1, title: 'Compressor fault', body: s.faultText + '. Turn the switch to Off, or clear it here.',
    button: s.faultClearing ? 'Clearing' : 'Clear fault', off: s.faultClearing, click: function () { post('/api/clearfault'); } });
  if (s.switchFault) n.push({ err: 1, title: 'Switch wiring problem', body: 'Two positions read as on at the same time, so everything is held off.' });
  if (s.pumpTripped) n.push({ err: 1, title: 'Pump stopped: current too high',
    body: 'Read ' + volts(s.pumpTripV) + ', the cutoff is ' + volts(s.pumpLimitV) + '. Trying again in ' + secs(s.pumpRetryMs) + '.' });
  if (s.slowDrain) n.push({ title: 'Capacitor is slow to drain',
    body: 'It is at ' + volts(s.capV) + ' and must drop to ' + volts(s.capLowV) + ' before the compressor can start.' });
  if (s.graceMs && s.mode) n.push({ title: 'Timer has run out', body: 'Everything stops in ' + span(s.graceMs) + '. Wind the timer to keep going.' });
  if (s.pumpLimitV === 0) n.push({ title: 'Pump current cutoff is off', body: 'It comes back on at the next restart.' });
  return n;
}
var notesKey = '';
function drawNotes(list) {
  // Rebuild only when the set of notes changes, so buttons stay clickable.
  var key = list.map(function (n) { return n.title; }).join('|');
  if (key !== notesKey) {
    notesKey = key;
    $('notes').textContent = '';
    list.forEach(function (n) {
      var d = document.createElement('div');
      d.className = 'note' + (n.err ? ' err' : '');
      d.setAttribute('role', 'alert');
      d.innerHTML = '<b></b><span class="num"></span>' + (n.button ? '<br><button type="button"></button>' : '');
      if (n.button) d.lastChild.onclick = n.click;
      $('notes').appendChild(d);
    });
  }
  list.forEach(function (n, i) {
    var d = $('notes').children[i];
    text(d.children[0], n.title);
    text(d.children[1], n.body);
    if (n.button) { text(d.lastChild, n.button); d.lastChild.disabled = !!n.off; }
  });
}

function rowText(id, s) {
  if (s.test === id) {
    if (id === 'compressor' && !s.compressor) return compressorText(s) + ', stops in ' + secs(s.testMs);
    return (id === '5v' ? 'Pin switched low, ' : 'Testing, ') + 'stops in ' + secs(s.testMs);
  }
  if (id === 'compressor') return compressorText(s).replace('Compressor ', '').replace(/^./, function (c) { return c.toUpperCase(); });
  if (id === 'pump' && s.pumpTripped) return 'Stopped, current too high';
  if (id === 'charge') return (s.charge ? 'On, ' : 'Off, ') + volts(s.capV);
  if (id === '5v') return 'Pin held high';
  if (id === 'lights') {
    if (s.selected !== s.mode) return 'Full brightness';
    if (s.fault || s.pumpTripped) return 'Blinking for a fault';
    return s.mode && !(s.pump || s.compressor) ? 'Pulsing' : 'Breathing';
  }
  return s[id] ? 'On' : 'Off';
}

// Point at the switch position, turning the short way round.
var angle = 0;
function turnKnob(s) {
  angle += ((s.selected * 90 - angle) % 360 + 540) % 360 - 180;
  $('knob').style.transform = 'rotate(' + angle + 'deg)';
  cls($('knob'), s.switchFault ? 'lost' : '');
}

function render() {
  var s = S;
  if (!s) return;
  var h = headline(s);
  text($('state'), h[0]);
  text($('detail'), h[1]);

  var running = s.pump || s.compressor || s.phase === 1 || s.draining;
  turnKnob(s);
  [].forEach.call(document.querySelectorAll('#modes li:not(#knob)'), function (li, i) {
    var c = '';
    if (s.selected !== s.mode) c = i === s.selected ? 'wait' : '';
    else if (i === s.mode && !s.switchFault) c = i === 0 || running ? 'on' : 'held';
    cls(li, c);
  });
  drawNotes(notes(s));

  // Tests all share the "switch must be off" lockout, so say that once.
  var off = !s.selected && !s.mode && !s.switchFault;
  text($('testHint'), !off ? 'Turn the switch to Off to test outputs one at a time.'
    : s.timer ? 'Test one at a time. Each test stops by itself.'
    : 'Test one at a time. Wind the timer to test the pump or compressor.');
  OUTPUTS.forEach(function (o) {
    var row = o.row, testing = s.test === o[0], b = row.lastChild;
    var lit = o[2] === 'lights' ? true : o[2] ? s[o[2]] : testing;
    var bad = (o[0] === 'pump' && s.pumpTripped) || (o[0] === 'compressor' && s.fault);
    cls(row, 'row' + (bad ? ' bad' : lit ? ' on' : ''));
    text(row.querySelector('small'), row.warnUntil > Date.now() ? row.warn : rowText(o[0], s));
    text(b, testing ? 'Stop' : 'Test');
    b.setAttribute('aria-label', (testing ? 'Stop ' : 'Test ') + o[1]);
    b.disabled = !testing && !!s.blocked[o[0]];
    b.title = b.disabled ? s.blocked[o[0]] : '';
    b.style.visibility = off ? '' : 'hidden';
  });

  $('fill').style.width = Math.min(100, s.capV / 3.3 * 100) + '%';
  $('mLow').style.left = s.capLowV / 3.3 * 100 + '%';
  $('mHigh').style.left = s.capHighV / 3.3 * 100 + '%';
  text($('mLow').firstChild, 'drained ' + volts(s.capLowV));
  text($('mHigh').firstChild, 'start ' + volts(s.capHighV));
  text($('capNow'), volts(s.capV));
  text($('capDoing'), s.charge ? 'charging' : s.drainMs ? 'draining for ' + span(s.drainMs)
    : s.capV > s.capLowV ? 'not drained yet' : 'drained');
  var timing = s.test === 'charge';
  text($('drainTime'), timing ? volts(s.capV) : s.drainMs ? (s.drainMs / 1000).toFixed(1) + ' s'
    : s.lastDrainMs ? (s.lastDrainMs / 1000).toFixed(1) + ' s' : volts(s.capV));
  text($('drainText'), timing ? 'Charging. Stop when the voltage levels off, or it stops in ' + secs(s.testMs) + '.'
    : s.drainMs ? 'Draining, now ' + volts(s.capV) + '. Done at ' + volts(s.capLowV) + '.'
    : s.charge ? 'Charging with the compressor.'
    : s.lastDrainMs ? 'Last drain, from ' + volts(s.drainFromV) + ' to ' + volts(s.capLowV) + '.' : 'Not timed yet.');
  text($('drainBtn'), timing ? 'Stop and time the drain' : 'Charge capacitor');
  $('drainBtn').disabled = !timing && !!s.blocked.charge;
  text($('drainWhy'), timing ? '' : s.blocked.charge);
  fill('low', s.capLowV.toFixed(2)); fill('high', s.capHighV.toFixed(2));
  fill('volts', s.pumpLimitV.toFixed(2)); fill('hz', s.buzzerHz); fill('idle', s.idleBreathMs / 1000); fill('running', s.runBreathMs / 1000);

  text($('rail'), volts(s.railV)); text($('peak'), volts(s.railPeakV)); text($('trips'), '' + s.pumpTrips);
  text($('timer'), s.timer ? 'Closed, running' : 'Open, stopped');
  text($('lastFault'), s.faultText ? s.faultText + ', ' + span(s.faultAgoMs) + ' ago' : 'None since restart');
  text($('uptime'), span(s.uptimeMs)); text($('reset'), s.reset);
  text($('signal'), s.rssi ? (s.rssi >= -67 ? 'Good, ' : s.rssi >= -75 ? 'Weak, ' : 'Very weak, ') + s.rssi + ' dBm' : 'Not on a network');
  text($('ota'), s.otaResult || 'None since restart');
  text($('drops'), s.wifiDrops ? s.wifiDrops + ' since restart' : 'None since restart');
}

// A field keeps what was typed until it is saved.
function fill(id, v) { if (!edited[id] && $(id).value != v) $(id).value = v; }
['low', 'high', 'volts', 'hz', 'idle', 'running'].forEach(function (id) { $(id).oninput = function () { edited[id] = true; }; });

function form(id, url, fields) {
  $(id).onsubmit = function (ev) {
    ev.preventDefault();
    var data = {}, msg = $(id).querySelector('.msg');
    fields.forEach(function (f) { data[f] = $(f).value; });
    cls(msg, 'msg'); text(msg, 'Saving');
    post(url, data).then(function (e) {
      if (!e) fields.forEach(function (f) { edited[f] = false; });
      cls(msg, 'msg ' + (e ? 'err' : 'ok')); text(msg, e || 'Saved');
      if (!e) setTimeout(function () { text(msg, ''); }, 3000);
    });
  };
}
form('capForm', '/api/capacitor', ['low', 'high']);
form('pumpForm', '/api/pumplimit', ['volts']);
form('breathForm', '/api/breath', ['idle', 'running']);
form('buzzForm', '/api/buzzer', ['hz']);
$('drainBtn').onclick = function () {
  post('/api/test', { name: S && S.test === 'charge' ? '' : 'charge' }).then(function (e) { if (e) text($('drainWhy'), e); });
};
$('peakReset').onclick = function () { post('/api/peakreset'); };

// ---- polling: one request at a time, none while the page is hidden ----
// Quick while something is counting or changing, slower when it is steady.
function pollDelay(s) {
  if (misses > 2) return 2000;
  return !s || s.selected !== s.mode || s.test || s.stopping || s.draining || s.drainMs || s.phase === 1 ||
    s.graceMs || s.pumpTripped || s.faultClearing ? 400 : 1000;
}
var busy = false, again = false;
function poll() {
  clearTimeout(timer);
  if (busy) { again = true; return; }
  if (document.hidden) return;
  busy = true;
  ask('/api/status', 4000, {}).then(function (r) { return r.json(); }).then(function (s) {
    S = s; misses = 0; render();
  }).catch(function () { misses++; }).then(function () {
    busy = false;
    document.body.className = misses > 2 ? 'offline' : '';
    if (misses > 2) { text($('state'), 'No connection'); text($('detail'), 'The chiller is not answering. Trying again.'); }
    timer = setTimeout(poll, again ? 0 : pollDelay(S));
    again = false;
  });
}
document.addEventListener('visibilitychange', poll);
poll();
</script>
</body></html>
)====";
