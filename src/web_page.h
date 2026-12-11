#pragma once
#include <Arduino.h>

const char WEB_PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>BalanceBot</title>
<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
button{padding:12px;margin:3px;border:0;border-radius:6px;background:#2b6cb0;color:#fff;font-size:15px}
#stop{background:#c53030;width:100%;font-size:22px}
pre{background:#000;padding:8px;height:300px;overflow:auto;white-space:pre-wrap;font-size:12px}
input{width:60%;padding:10px}a{color:#90cdf4;margin-right:12px}h4{margin:10px 0 2px}</style></head><body>
<button id="stop" onclick="c('stop')">STOP</button>
<div id="s">...</div>
<h4>1. Sensor</h4><button onclick="c('gyro')">Gyro (hold still)</button>
<button onclick="c('up')">Upright</button><button onclick="c('fwd')">Tilted forward</button>
<h4>2. Motors (lift the robot)</h4>
<button onclick="c('ml')">Pulse left</button><button onclick="c('invl')">Invert left</button>
<button onclick="c('mr')">Pulse right</button><button onclick="c('invr')">Invert right</button><br>
<button onclick="c('dbl')">Ramp left</button><button onclick="c('dbr')">Ramp right</button>
<button onclick="c('moved')">Wheel moved!</button>
<h4>3. Balance</h4><button onclick="c('zero')">Set balance point</button>
<button onclick="c('lift')">Lift test</button><button onclick="c('run')">RUN</button>
<button onclick="c('auto')">AUTO-TUNE</button>
<button onclick="c('apply')">Apply suggestion</button><button onclick="c('best')">Restore best</button>
<button onclick="c('show')">Show settings</button>
<p><input id="i" placeholder="kp 20 / kd 0.8 / sp -1.5 / max 190"><button onclick="c(i.value)">Send</button></p>
<p><a href="/report" target="_blank">Full report</a><a href="/history">history.csv</a><a href="/lastrun">lastrun.csv</a></p>
<pre id="l"></pre>
<script>
const c=x=>fetch('/cmd?c='+encodeURIComponent(x));
async function poll(){try{
 s.textContent=await(await fetch('/status')).text();
 const t=await(await fetch('/log')).text();
 if(l.textContent!==t){l.textContent=t;l.scrollTop=l.scrollHeight}}catch(e){s.textContent='disconnected'}
 setTimeout(poll,500)}
poll();
</script></body></html>)HTML";
