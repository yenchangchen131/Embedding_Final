// Phone page over the board's own Wi-Fi (design doc 5.3). Connect the phone to AP_SSID and open
// http://192.168.4.1/. The page asks /s for the status every 0.3 s and sends commands to /c?q=...
// (the same text as the serial monitor). The two XIAOs join this network at fixed addresses
// (A 192.168.4.55, B .56; trash_detect, saved with 'w TrashCatcher catch1234'), so the page can
// show their views; the streams are only opened while "顯示畫面" is on, as each viewer costs the
// XIAO a few fps. Driving from the page sends 'j' every 0.15 s while a
// direction is held; the car stops 0.5 s after the last one (car.ino), so a dropped connection
// cannot leave it running. Served from loop(), on core 1 next to the control task; the control
// task has the top priority, so the page cannot delay it.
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
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>接垃圾桶</title>
<style>
body{margin:0;font:16px -apple-system,"PingFang TC","Noto Sans TC",sans-serif;background:#f4f6f8;color:#17222d}
main{max-width:520px;margin:0 auto;padding:12px 16px 40px;display:grid;gap:12px}
.card{background:#fff;border:1px solid #d2d9e0;border-radius:10px;padding:12px 14px}
h1{font-size:20px;margin:4px 0}
.state{font-size:28px;font-weight:700;padding:10px 14px;border-radius:10px;color:#fff;text-align:center}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.k{color:#536170;font-size:13px}.v{font-size:20px;font-weight:600;font-variant-numeric:tabular-nums}
button{font:inherit;font-size:17px;padding:14px 8px;border-radius:10px;border:1px solid #9aa9b7;background:#fff;touch-action:manipulation}
button:active{background:#dbe6f5}
.go{background:#2255a2;color:#fff;border-color:#2255a2}
.stop{background:#c62828;color:#fff;border-color:#c62828;font-size:22px;font-weight:700}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.pad button{font-size:24px;padding:18px 0;user-select:none;-webkit-user-select:none}
#msg{min-height:1.4em;color:#17222d;font-size:16px;font-weight:600}
.ok{color:#2e7d32}.bad{color:#c62828}
</style></head><body><main>
<h1>自動接垃圾桶</h1>
<div id="st" class="state" style="background:#536170">連線中</div>
<div id="why" class="bad"></div>
<div id="msg"></div>
<button class="stop" onclick="cmd('S')">緊急停止</button>
<div class="grid">
<button class="go" onclick="cmd('C')">開始接球</button><button onclick="cmd('I')">待機</button>
<button onclick="cmd('H')">回原位</button><button onclick="cmd('R')">解除停止</button>
</div>
<div class="card grid">
<div><div class="k">電池</div><div class="v" id="bat">-</div></div>
<div><div class="k">鏡頭 A／B</div><div class="v" id="cam">-</div></div>
<div><div class="k">位置（公分）</div><div class="v" id="pos">-</div></div>
<div><div class="k">車頭</div><div class="v" id="hd">-</div></div>
</div>
<div class="card">
<div class="k">鏡頭畫面（看的時候 XIAO 會掉幾 fps，測接球前關掉）</div>
<button id="vb" style="width:100%;margin-top:8px" onclick="views()">顯示畫面</button>
<div id="vw" class="grid" style="margin-top:8px;display:none">
<div><div class="k">A</div><img id="va" style="width:100%;background:#ddd" alt="A"></div>
<div><div class="k">B</div><img id="vbb" style="width:100%;background:#ddd" alt="B"></div>
</div></div>
<div class="card">
<div class="k">最近一次丟球</div><div class="v" id="thr">-</div>
<div class="k" style="margin-top:8px">接住</div><div class="v" id="rate">-</div>
<div class="grid" style="margin-top:8px"><button onclick="cmd('Y')">接到了</button><button onclick="cmd('N')">沒接到</button></div>
<button style="width:100%;margin-top:8px" onclick="if(confirm('丟球紀錄和接住次數都歸零？'))cmd('X')">重置</button>
</div>
<div class="card">
<div class="k">遙控（待機時，按住移動，放開就停）</div>
<div class="pad" style="margin-top:8px">
<button data-d="1,1">↖</button><button data-d="1,0">↑</button><button data-d="1,-1">↗</button>
<button data-d="0,1">←</button><button onclick="cmd('s')">■</button><button data-d="0,-1">→</button>
<button data-d="-1,1">↙</button><button data-d="-1,0">↓</button><button data-d="-1,-1">↘</button>
</div>
<div class="k" style="margin-top:8px">速度 <span id="spv">0.3</span> m/s</div>
<input id="sp" type="range" min="0.1" max="0.8" step="0.1" value="0.3" style="width:100%">
</div>
<details class="card" id="camset" ontoggle="logOn(this.open)">
<summary class="k">鏡頭設定（指令和 XIAO 的序列埠一樣，存在 XIAO 上）</summary>
<div class="grid" style="margin-top:8px">
<select id="cm" style="font:inherit;padding:10px"><option value="AB">兩台</option><option value="A">A</option><option value="B">B</option></select>
<button onclick="cam('q')">目前設定</button>
<button onclick="cam('M 0')">顏色模式</button><button onclick="cam('M 1')">移動模式</button>
<button onclick="cam('a')">自動曝光</button><button onclick="cam('e 150 12')">固定曝光 150 12</button>
<button onclick="cam('p')">畫面中心的顏色</button><button onclick="cam('s')">每秒統計開／關</button>
</div>
<div style="display:flex;gap:8px;margin-top:8px"><input id="ct" placeholder="例如 e 200 16、y 40、d 25" style="flex:1;font:inherit;padding:10px;min-width:0">
<button onclick="cam($('ct').value)">送出</button></div>
<div class="k" style="margin-top:8px">主控的序列埠輸出</div>
<pre id="lg" style="font-size:12px;height:220px;overflow:auto;background:#f4f6f8;padding:6px;margin:4px 0 0;white-space:pre-wrap"></pre>
</details>
<div class="card">
<div class="k">測試（待機時，輪子懸空才做檢查輪子）</div>
<div class="grid" style="margin-top:8px">
<button onclick="cmd('c')">檢查輪子</button><button onclick="cmd('z')">這裡設為原位</button>
<button onclick="cmd('m 30 0')">前進 30 cm</button><button onclick="cmd('m 0 30')">左移 30 cm</button>
<button style="grid-column:1/3" onclick="cmd('L')">球的位置（兩台都看到時拿著不動）</button>
</div>
<div class="k" style="margin-top:8px">輪速（rpm）FL FR RL RR</div><div id="rpm">-</div>
</div>
</main><script>
const NAMES={INIT:['開機','#9aa9b7'],IDLE:['待機','#2e7d32'],CATCHING:['接球中','#2255a2'],
JUDGE:['判斷','#5c6bc0'],HOMING:['回原位','#00838f'],STOP:['停止','#c62828']};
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
let fails=0;
function poll(){fetch('/s').then(r=>r.json()).then(s=>{fails=0;
const n=NAMES[s.step]||[s.step,'#536170'];$('st').textContent=n[0];$('st').style.background=n[1];
$('why').textContent=s.step=='STOP'?'原因：'+s.why:'';
$('bat').innerHTML=s.on?s.v.toFixed(2)+' V'+(s.low?' <span class=bad>低</span>':''):'<span class=bad>開關沒開</span>';
const c=x=>x.ok?'<span class=ok>'+x.fps+'</span>':'<span class=bad>無</span>';
$('cam').innerHTML=c(s.a)+'／'+c(s.b);
$('pos').textContent=s.x.toFixed(1)+', '+s.y.toFixed(1);$('hd').textContent=s.th.toFixed(1)+'°';
$('thr').textContent=s.t.no?('#'+s.t.no+'：'+s.t.n+' 筆（A '+s.t.na+' B '+s.t.nb+'）'+(s.t.fit?'，落點 '+s.t.x.toFixed(0)+', '+s.t.y.toFixed(0)+' cm'+(s.t.ig?'（太遠，不用）':s.t.cl?'（超出範圍）':''):'，沒算出落點')):'還沒有';
const tot=s.cg+s.ms;$('rate').textContent=s.cg+' / '+tot+(tot?'（'+Math.round(100*s.cg/tot)+'%）':'');
$('rpm').textContent=s.rpm.map(v=>v.toFixed(0)).join('  ');
}).catch(()=>{if(++fails>2){$('st').textContent='連不上';$('st').style.background='#536170';}});}
setInterval(poll,300);poll();
$('sp').oninput=e=>$('spv').textContent=e.target.value;
// One timer at most: a second pointerdown on the same key once left an orphan timer sending
// 'j' forever, which kept the car going in IDLE (12-02). The timer also stops itself when no key
// is held.
let timer=null,held=false;
function drive(d){if(timer)clearInterval(timer);held=true;const s=+$('sp').value,[a,b]=d.split(',').map(Number),k=(a&&b)?Math.SQRT1_2:1;
const go=()=>{if(!held){clearInterval(timer);timer=null;return;}cmd('j '+(a*s*k).toFixed(2)+' '+(b*s*k).toFixed(2));};go();timer=setInterval(go,150);}
function halt(){held=false;if(timer){clearInterval(timer);timer=null;cmd('s');}}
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
           "\"a\":{\"ok\":%s,\"fps\":%u},\"b\":{\"ok\":%s,\"fps\":%u},"
           "\"x\":%.1f,\"y\":%.1f,\"th\":%.1f,"
           "\"t\":{\"no\":%u,\"n\":%d,\"na\":%d,\"nb\":%d,\"fit\":%s,\"x\":%.1f,\"y\":%.1f,\"cl\":%s,\"ig\":%s},"
           "\"cg\":%u,\"ms\":%u,\"rpm\":[%.1f,%.1f,%.1f,%.1f]}",
           STEP_NAME[step()], stopReason.c_str(), vBat, batteryOn ? "true" : "false",
           batteryOn && vBat < WARN_V ? "true" : "false",
           cams[0].alive ? "true" : "false", cams[0].blobsPerS, cams[1].alive ? "true" : "false",
           cams[1].blobsPerS, odoX * 100, odoY * 100, odoTh * 180 / PI,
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
  if (X[X1_IDLE] || X[X5_STOP]) ArduinoOTA.handle();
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
