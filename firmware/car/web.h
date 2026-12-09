// Phone page over the board's own Wi-Fi (design doc 5.3). Connect the phone to AP_SSID and open
// http://192.168.4.1/. The page asks /s for the status every 0.3 s and sends commands to /c?q=...
// (the same text as the serial monitor). The two XIAOs join this network at fixed addresses
// (A 192.168.4.55, B .56; trash_detect, saved with 'w TrashCatcher catch1234'), so the page can
// show their views; the streams are only opened while "顯示畫面" is on, as each viewer costs the
// XIAO a few fps. Driving from the page sends 'j' every 0.15 s while a
// direction is held; the car stops 0.5 s after the last one (car.ino), so a dropped connection
// cannot leave it running. Served from loop(), on core 1 next to the control task; the control
// task has the top priority, so the page cannot delay it.
// Layout (12-08): the step on top, the emergency stop fixed at the bottom of the screen, the
// start / idle / home / reset buttons greyed out in the steps where they do nothing (g0.h), and
// a top view of home, the bin and the last landing point next to the catch count.
#pragma once
#include <WiFi.h>
#include <WebServer.h>
#include <esp_netif.h>
#include <dhcpserver/dhcpserver.h>
#include <ArduinoOTA.h>
#if __has_include("secrets.h")
#include "secrets.h"  // LAB_SSID, LAB_PASS (ignored by Git; see secrets.example.h)
#endif

#define AP_SSID "TrashCatcher"
#define AP_PASS "catch1234"      // WPA2 needs at least 8 characters
// With secrets.h the board also joins LAB_SSID at LAB_IP (12-03), so a phone on the lab network
// keeps its internet and opens http://192.168.10.54/. If it has not joined within LAB_WAIT_MS of
// power-up (no lab network, e.g. at the demo), it gives up and keeps only its own access point.
// The views then come from 192.168.10.55/.56, so the XIAOs must be on the lab network too.
#define LAB_IP 192, 168, 10, 54
#define LAB_GW 192, 168, 10, 1
#define LAB_WAIT_MS 10000

static WebServer server(80);

// Over-the-air update (12-07): tools/ota.sh sends a new build to port 3232 (host trashcatcher,
// password AP_PASS), on either network. Only taken in IDLE or STOP, and the motors are stopped
// first: while flash is written, code in flash (the control task) stalls and the PWM would keep
// its last duty.
static void otaSetup() {
  ArduinoOTA.setHostname("trashcatcher");
  ArduinoOTA.setPassword(AP_PASS);
  ArduinoOTA.onStart([] { joyActive = false; stopDrive(); Log.println("OTA: receiving a new build"); });
  ArduinoOTA.onEnd([] { Log.println("OTA: done, restarting"); });
  ArduinoOTA.onError([](ota_error_t e) { Log.printf("OTA: error %u\n", e); });
  ArduinoOTA.begin();
}

static const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no,viewport-fit=cover">
<title>接垃圾桶</title>
<style>
:root{--bg:#f4f6f8;--card:#fff;--line:#d2d9e0;--ink:#17222d;--muted:#536170;--blue:#2255a2;--red:#c62828;--green:#2e7d32}
*{box-sizing:border-box}
body{margin:0;font:16px -apple-system,"PingFang TC","Noto Sans TC",sans-serif;background:var(--bg);color:var(--ink);-webkit-tap-highlight-color:transparent}
main{max-width:560px;margin:0 auto;padding:0 14px 100px;display:grid;gap:12px}
header{position:sticky;top:0;z-index:5;background:var(--bg);padding:10px 0 4px;display:grid;gap:4px}
.state{font-size:26px;font-weight:700;padding:10px 14px;border-radius:12px;color:#fff;background:var(--muted);text-align:center}
.sub{display:flex;justify-content:space-between;gap:8px;font-size:13px}
#why{color:var(--red);font-weight:600}#live{color:var(--muted);margin-left:auto}
#msg{min-height:1.3em;font-size:15px;font-weight:600}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px}
.card h2,summary{font-size:14px;font-weight:600;color:var(--muted);margin:0 0 8px}
summary{margin:0;cursor:pointer;list-style:none}
summary::-webkit-details-marker{display:none}
summary::before{content:"▸ "}details[open]>summary::before{content:"▾ "}
details[open]>summary{margin-bottom:8px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.k{color:var(--muted);font-size:12px}.v{font-size:19px;font-weight:600;font-variant-numeric:tabular-nums}
.big{font-size:30px;font-weight:700;font-variant-numeric:tabular-nums}
button,select,input{font:inherit}
button{font-size:17px;padding:14px 8px;border-radius:12px;border:1px solid #9aa9b7;background:#fff;color:var(--ink);touch-action:manipulation}
button:active{background:#dbe6f5}
button:disabled{opacity:.35}
.go{background:var(--blue);color:#fff;border-color:var(--blue);font-weight:700}
.wide{width:100%;margin-top:8px}
.stopbar{position:fixed;left:0;right:0;bottom:0;z-index:6;padding:12px 14px calc(12px + env(safe-area-inset-bottom));background:linear-gradient(rgba(244,246,248,0),var(--bg) 35%)}
.stop{display:block;width:100%;max-width:532px;margin:0 auto;background:var(--red);color:#fff;border-color:var(--red);font-size:22px;font-weight:700;padding:16px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.pad button{font-size:24px;padding:18px 0;user-select:none;-webkit-user-select:none}
.ok{color:var(--green)}.bad{color:var(--red)}
.map{width:100%;max-width:200px;justify-self:end}
.map text{font-size:11px;fill:var(--muted)}
pre{font-size:12px;height:220px;overflow:auto;background:var(--bg);padding:6px;margin:8px 0 0;white-space:pre-wrap}
.row{display:flex;gap:8px;margin-top:8px}.row input{flex:1;min-width:0;padding:10px}
@media(min-width:900px){main{max-width:1000px;grid-template-columns:1fr 1fr;align-items:start}header,.span{grid-column:1/-1}}
</style></head><body><main>
<header>
<div id="st" class="state">連線中</div>
<div class="sub"><span id="why"></span><span id="live"></span></div>
<div id="msg"></div>
</header>
<div class="card span"><div class="grid">
<button class="go" id="bC" onclick="cmd('C')">開始接罐子</button><button id="bI" onclick="cmd('I')">待機</button>
<button id="bH" onclick="cmd('H')">回原位</button><button id="bR" onclick="cmd('R')">解除停止</button>
</div></div>
<div class="card"><h2>車子</h2><div class="grid">
<div><div class="k">電池</div><div class="v" id="bat">-</div></div>
<div><div class="k">鏡頭 A／B（每秒幾筆）</div><div class="v" id="cam">-</div></div>
<div style="grid-column:1/-1"><div class="k">自動曝光（平均亮度 Y，目標 120）</div><div class="v" id="ae">-</div></div>
<div><div class="k">位置 x, y（cm）</div><div class="v" id="pos">-</div></div>
<div><div class="k">車頭</div><div class="v" id="hd">-</div></div>
</div></div>
<div class="card"><h2>接罐子</h2><div class="grid">
<div><div class="k">接住 <span id="pct"></span></div><div class="big" id="rate">-</div></div>
<svg class="map" viewBox="-105 -110 210 215" aria-label="上視圖">
<circle r="100" fill="none" stroke="#d2d9e0" stroke-dasharray="4 4"/>
<circle r="60" fill="#edf1f5" stroke="#9aa9b7"/>
<path d="M-7 0H7M0 -7V7" stroke="#536170" stroke-width="1.5"/>
<text x="0" y="-100" text-anchor="middle">↑ 丟的人</text>
<circle id="car" r="13.5" fill="none" stroke="#2255a2" stroke-width="3"/>
<circle id="land" r="6" fill="#dc6610" style="display:none"/>
</svg></div>
<div class="k" style="margin-top:8px">最近一次丟擲</div><div id="thr">還沒有</div>
<div class="k" style="margin-top:6px">上視圖：上面是丟的人，十字是原位，藍圈是桶子，橘點是落點，灰色範圍內（60 cm）才會去接</div>
<div class="grid" style="margin-top:8px"><button onclick="cmd('Y')">接到了</button><button onclick="cmd('N')">沒接到</button></div>
<button class="wide" onclick="if(confirm('丟擲紀錄和接住次數都歸零？'))cmd('X')">歸零</button>
</div>
<div class="card"><h2>遙控 <span id="padhint" class="bad"></span></h2>
<div class="pad">
<button data-d="1,1">↖</button><button data-d="1,0">↑</button><button data-d="1,-1">↗</button>
<button data-d="0,1">←</button><button onclick="cmd('s')">■</button><button data-d="0,-1">→</button>
<button data-d="-1,1">↙</button><button data-d="-1,0">↓</button><button data-d="-1,-1">↘</button>
</div>
<div class="k" style="margin-top:8px">按住移動、放開就停，速度 <span id="spv">0.3</span> m/s</div>
<input id="sp" type="range" min="0.1" max="0.8" step="0.1" value="0.3" style="width:100%">
</div>
<div class="card"><h2>鏡頭畫面</h2>
<div class="k">看的時候 XIAO 會掉幾 fps，測接罐子前關掉</div>
<button id="vb" class="wide" onclick="views()">顯示畫面</button>
<div id="vw" class="grid" style="margin-top:8px;display:none">
<div><div class="k">A</div><img id="va" style="width:100%;background:#ddd" alt="A"></div>
<div><div class="k">B</div><img id="vbb" style="width:100%;background:#ddd" alt="B"></div>
</div></div>
<details class="card" id="camset" ontoggle="logOn(this.open)">
<summary>鏡頭設定和序列埠輸出</summary>
<div class="k">指令和 XIAO 的序列埠一樣，設定存在 XIAO 上</div>
<div class="grid" style="margin-top:8px">
<select id="cm" style="padding:10px"><option value="AB">兩台</option><option value="A">A</option><option value="B">B</option></select>
<button onclick="cam('q')">目前設定</button>
<button onclick="cam('M 0')">顏色模式</button><button onclick="cam('M 1')">移動模式</button>
<button onclick="cam('E 1')">自動曝光</button><button onclick="cam('e 150 12')">固定曝光 150 12</button>
<button onclick="cam('p')">畫面中心的顏色</button><button onclick="cam('s')">每秒統計開／關</button>
</div>
<div class="row"><input id="ct" placeholder="例如 e 200 16、y 40、d 25"><button onclick="cam($('ct').value)">送出</button></div>
<div class="k" style="margin-top:8px">主控的序列埠輸出</div>
<pre id="lg"></pre>
</details>
<details class="card">
<summary>測試（待機時；檢查輪子要讓輪子懸空）</summary>
<div class="grid">
<button onclick="cmd('c')">檢查輪子</button><button onclick="cmd('z')">這裡設為原位</button>
<button onclick="cmd('m 30 0')">前進 30 cm</button><button onclick="cmd('m 0 30')">左移 30 cm</button>
<button style="grid-column:1/3" onclick="cmd('L')">罐子的位置（兩台都看到時拿著不動）</button>
</div>
<div class="k" style="margin-top:8px">輪速（rpm）FL FR RL RR</div><div class="v" id="rpm">-</div>
</details>
</main>
<div class="stopbar"><button class="stop" onclick="cmd('S')">緊急停止</button></div>
<script>
const NAMES={INIT:['開機','#9aa9b7'],IDLE:['待機','#2e7d32'],CATCHING:['接球中','#2255a2'],
JUDGE:['判斷','#5c6bc0'],HOMING:['回原位','#00838f'],STOP:['停止','#c62828']};
// Which of C, I, H, R does something in each step (g0.h); the others are greyed out.
const ACT={INIT:'',IDLE:'CIH',CATCHING:'I',JUDGE:'',HOMING:'I',STOP:'CR'};
const $=id=>document.getElementById(id);
function cmd(q){fetch('/c?q='+encodeURIComponent(q)).then(r=>r.text()).then(t=>{if(t)$('msg').textContent=t}).catch(()=>{$('msg').textContent='送不出去'});}
function cam(t){if(t.trim())cmd($('cm').value+' '+t.trim());}
// Serial output from /l while the camera card is open (log.h).
let logFrom=0,logTimer=null;
function logPoll(){fetch('/l?from='+logFrom).then(r=>{const n=r.headers.get('X-Next');if(n)logFrom=+n;return r.text();})
.then(t=>{if(!t)return;const e=$('lg');e.textContent=(e.textContent+t).slice(-6000);e.scrollTop=e.scrollHeight;}).catch(()=>{});}
function logOn(on){if(logTimer){clearInterval(logTimer);logTimer=null;}if(on){logPoll();logTimer=setInterval(logPoll,700);}}
let shown=false;
function views(){shown=!shown;$('vw').style.display=shown?'grid':'none';$('vb').textContent=shown?'關閉畫面':'顯示畫面';
const net=location.hostname.startsWith('192.168.10.')?'192.168.10.':'192.168.4.';
$('va').src=shown?'http://'+net+'55:81/stream':'';$('vbb').src=shown?'http://'+net+'56:81/stream':'';}
// Top view: up is toward the thrower (+x), left is +y; cm from home.
function put(id,x,y){const e=$(id);e.setAttribute('cx',Math.max(-100,Math.min(100,-y)));e.setAttribute('cy',Math.max(-100,Math.min(100,-x)));}
let fails=0,lastOk=0;
function poll(){fetch('/s').then(r=>r.json()).then(s=>{fails=0;lastOk=Date.now();
const n=NAMES[s.step]||[s.step,'#536170'];$('st').textContent=n[0];$('st').style.background=n[1];
$('why').textContent=s.step=='STOP'&&s.why?'停止原因：'+s.why:'';
const act=(s.step in ACT)?ACT[s.step]:'CIHR';for(const c of 'CIHR')$('b'+c).disabled=!act.includes(c);
$('bat').innerHTML=s.on?s.v.toFixed(2)+' V'+(s.low?' <span class=bad>低</span>':''):'<span class=bad>開關沒開</span>';
const c=x=>x.ok?'<span class=ok>'+x.fps+'</span>':'<span class=bad>無</span>';
$('cam').innerHTML=c(s.a)+'／'+c(s.b);
const AE=['<span class=bad>關</span>','調整中','<span class=ok>已調好</span>','<span class=bad>太暗，已到上限</span>','<span class=bad>太亮，已到下限</span>'];
const ae=(k,x)=>k+' '+(x.ok&&x.ae<5?AE[x.ae]+'（Y '+x.y+'）':'-');
$('ae').innerHTML=ae('A',s.a)+'　'+ae('B',s.b);
$('pos').textContent=s.x.toFixed(1)+', '+s.y.toFixed(1);$('hd').textContent=s.th.toFixed(1)+'°';
$('thr').textContent=s.t.no?('#'+s.t.no+'：'+s.t.n+' 筆（A '+s.t.na+'、B '+s.t.nb+'）'+(s.t.fit?'，落點 '+s.t.x.toFixed(0)+', '+s.t.y.toFixed(0)+' cm'+(s.t.ig?'（太遠，不去）':s.t.cl?'（拉回 60 cm）':''):'，沒算出落點')):'還沒有';
const tot=s.cg+s.ms;$('rate').textContent=s.cg+' / '+tot;$('pct').textContent=tot?Math.round(100*s.cg/tot)+'%':'';
put('car',s.x,s.y);const f=s.t.no&&s.t.fit;$('land').style.display=f?'':'none';if(f)put('land',s.t.x,s.t.y);
$('padhint').textContent=s.step=='IDLE'?'':'（現在不是待機，按了不會動）';
if(s.step!='IDLE')quiet();
$('rpm').textContent=s.rpm.map(v=>v.toFixed(0)).join('  ');
}).catch(()=>{if(++fails>2){$('st').textContent='連不上';$('st').style.background='#536170';}});}
setInterval(poll,300);poll();
setInterval(()=>{const a=(Date.now()-lastOk)/1000;$('live').textContent=!lastOk?'':a<1.5?'即時更新':'資料是 '+Math.round(a)+' 秒前的';},500);
$('sp').oninput=e=>$('spv').textContent=e.target.value;
// One timer at most: a second pointerdown on the same key once left an orphan timer sending
// 'j' forever, which kept the car going in IDLE (12-02). The timer also stops itself when no key
// is held, and poll() stops it when the car leaves IDLE.
let timer=null,held=false;
function drive(d){if(timer)clearInterval(timer);held=true;const s=+$('sp').value,[a,b]=d.split(',').map(Number),k=(a&&b)?Math.SQRT1_2:1;
const go=()=>{if(!held){clearInterval(timer);timer=null;return;}cmd('j '+(a*s*k).toFixed(2)+' '+(b*s*k).toFixed(2));};go();timer=setInterval(go,150);}
function halt(){held=false;if(timer){clearInterval(timer);timer=null;cmd('s');}}
// Outside IDLE the car ignores 'j'; just stop sending (an 's' there would mean 'go to IDLE').
function quiet(){held=false;if(timer){clearInterval(timer);timer=null;}}
document.querySelectorAll('[data-d]').forEach(b=>{
b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);drive(b.dataset.d);});
['pointerup','pointercancel','lostpointercapture','pointerleave'].forEach(ev=>b.addEventListener(ev,halt));});
document.addEventListener('visibilitychange',()=>{if(document.hidden){halt();if(shown)views();}});
</script></body></html>)HTML";

static void sendStatus() {
  ThrowInfo t;
  portENTER_CRITICAL(&throwMux);
  memcpy(&t, (const void *)&lastThrow, sizeof t);
  portEXIT_CRITICAL(&throwMux);
  char b[640];
  snprintf(b, sizeof b,
           "{\"step\":\"%s\",\"why\":\"%s\",\"v\":%.2f,\"on\":%s,\"low\":%s,"
           "\"a\":{\"ok\":%s,\"fps\":%u,\"y\":%u,\"ae\":%u},\"b\":{\"ok\":%s,\"fps\":%u,\"y\":%u,\"ae\":%u},"
           "\"x\":%.1f,\"y\":%.1f,\"th\":%.1f,"
           "\"t\":{\"no\":%u,\"n\":%d,\"na\":%d,\"nb\":%d,\"fit\":%s,\"x\":%.1f,\"y\":%.1f,\"cl\":%s,\"ig\":%s},"
           "\"cg\":%u,\"ms\":%u,\"rpm\":[%.1f,%.1f,%.1f,%.1f]}",
           stepName(), stopReason().c_str(), vBat, batteryOn ? "true" : "false",
           batteryOn && vBat < WARN_V ? "true" : "false",
           cams[0].alive ? "true" : "false", cams[0].blobsPerS, cams[0].camY, cams[0].camAe,
           cams[1].alive ? "true" : "false", cams[1].blobsPerS, cams[1].camY, cams[1].camAe,
           odoX * 100, odoY * 100, odoTh * 180 / PI,
           t.no, t.nObs, t.perCam[0], t.perCam[1], t.fitted ? "true" : "false", t.xLand * 100,
           t.yLand * 100, t.clamped ? "true" : "false", t.ignored ? "true" : "false", caught, missed,
           rpm(wNow[FL]), rpm(wNow[FR]), rpm(wNow[RL]), rpm(wNow[RR]));
  server.send(200, "application/json", b);
}

static uint32_t labStart = 0;  // 0: not trying (joined, gave up or no secrets.h)

static void webSetup() {
#ifdef LAB_SSID
  WiFi.mode(WIFI_AP_STA);
#else
  WiFi.mode(WIFI_AP);
#endif
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);   // channel 1, visible, phone + 2 XIAOs + 1 spare
  WiFi.setSleep(false);
  // No gateway in the DHCP offer: the phone then reaches 192.168.4.x over this network and keeps
  // using its mobile data for everything else (12-03). The XIAOs use fixed addresses.
  esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
  dhcps_offer_t offer = 0;
  esp_netif_dhcps_stop(ap);
  esp_netif_dhcps_option(ap, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &offer,
                         sizeof offer);
  esp_netif_dhcps_start(ap);
#ifdef LAB_SSID
  WiFi.config(IPAddress(LAB_IP), IPAddress(LAB_GW), IPAddress(255, 255, 255, 0), IPAddress(LAB_GW));
  WiFi.begin(LAB_SSID, LAB_PASS);
  labStart = millis() | 1;
#endif
  server.on("/", [] { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/s", sendStatus);
  server.on("/c", [] {
    String q = server.arg("q");
    String r = command(q);
    if (q.length() && q[0] != 'j') Log.printf("phone: %s -> %s\n", q.c_str(), r.c_str());
    server.send(200, "text/plain; charset=utf-8", r);
  });
  // Serial output since position `from` (log.h); X-Next is the `from` for the next call.
  server.on("/l", [] {
    String out;
    uint32_t next = Log.readFrom(strtoul(server.arg("from").c_str(), nullptr, 10), out);
    server.sendHeader("X-Next", String(next));
    server.send(200, "text/plain; charset=utf-8", out);
  });
  server.onNotFound([] { server.send(404, "text/plain", "not found"); });
  server.begin();
  otaSetup();
}

static void webLoop() {
  server.handleClient();
  if (X[X1_IDLE] || X[X7_STOP]) ArduinoOTA.handle();
#ifdef LAB_SSID
  if (labStart) {
    if (WiFi.status() == WL_CONNECTED) {
      labStart = 0;
      Log.printf("Wi-Fi: also on %s, open http://%s/\n", LAB_SSID, WiFi.localIP().toString().c_str());
    } else if (millis() - labStart > LAB_WAIT_MS) {
      labStart = 0;
      WiFi.disconnect(true);  // STA off: no scanning that would disturb the access point
      Log.printf("Wi-Fi: %s not joined, own access point only\n", LAB_SSID);
    }
  }
#endif
}
