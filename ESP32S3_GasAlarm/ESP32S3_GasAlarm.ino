// ESP32-S3 气体监测与报警固件（重写版）
// 保留原有引脚与网页接口，重做 WiFi 重连、蜂鸣器驱动、采样与存储逻辑。
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <stdint.h>
#include <string.h>

static const char *const WIFI_SSID = "zhao";
static const char *const WIFI_PASSWORD = "13648856192";

static const char WEB_UI[] PROGMEM = R"__UI__(<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>气体监测 · ESP32-S3</title>
<style>
:root{color-scheme:dark;--bg:#0b111a;--panel:#131d2a;--line:#29394b;--text:#e9f0f8;--muted:#a6b7c9;--accent:#4fd3bd;--warn:#ffbd69;--red:#ff7985}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font:15px/1.55 system-ui,-apple-system,"Microsoft YaHei",sans-serif}
main{max-width:1100px;margin:auto;padding:24px 18px 48px}
header{display:flex;align-items:center;justify-content:space-between;gap:12px;margin-bottom:20px;flex-wrap:wrap}
h1,h2,h3,p{margin:0}h1{font-size:clamp(24px,5vw,36px);letter-spacing:.02em}h2{font-size:20px;margin-bottom:14px}h3{font-size:16px}
.muted,small{color:var(--muted)}.eyebrow{color:var(--accent);font-size:12px;letter-spacing:.16em;font-weight:700}
.badge{border:1px solid var(--line);padding:5px 12px;border-radius:99px;color:var(--muted);font-size:13px}
.badge.good{color:var(--accent);border-color:#26695f}.badge.bad{color:var(--red);border-color:#78404a}
.grid{display:grid;grid-template-columns:repeat(12,minmax(0,1fr));gap:14px}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:19px;min-width:0}
.live{grid-column:span 8}.side{grid-column:span 4}.full{grid-column:1/-1}.half{grid-column:span 6}
.liveTop{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
.status{display:inline-flex;align-items:center;gap:8px;font-weight:700;color:var(--accent)}
.status:before{content:"";width:10px;height:10px;background:currentColor;border-radius:50%}
.status.alarm{color:var(--red)}.status.unknown{color:var(--muted)}
.big{font-size:clamp(42px,9vw,72px);font-weight:750;line-height:1.15;letter-spacing:-.05em;margin-top:13px}
.big span{font-size:.42em;color:var(--muted);letter-spacing:0;margin-left:3px}
.track{height:10px;background:#263548;border-radius:10px;overflow:hidden;margin:12px 0}
.fill{width:0;height:100%;background:var(--accent);transition:width .3s}.fill.alarm{background:var(--red)}
.facts{display:flex;gap:18px;flex-wrap:wrap;margin-top:12px;color:var(--muted)}.facts b{color:var(--text)}
.statgrid{display:grid;grid-template-columns:repeat(6,minmax(0,1fr));gap:10px}
.metric{background:#0d1622;border:1px solid var(--line);border-radius:11px;padding:12px;overflow-wrap:anywhere}
.metric b{display:block;font-size:clamp(17px,2.2vw,23px);line-height:1.35}.metric small{display:block}
.actions{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}
button,input{font:inherit}button{border:1px solid var(--line);border-radius:9px;background:#203043;color:var(--text);padding:9px 13px;cursor:pointer}
button.primary{background:var(--accent);border-color:var(--accent);color:#08241f;font-weight:700}
button.danger{color:var(--red)}button:disabled{opacity:.55;cursor:wait}
input[type=number]{width:100%;border:1px solid var(--line);border-radius:8px;padding:9px 10px;background:#0b1420;color:var(--text)}
input[type=checkbox],input[type=range]{accent-color:var(--accent)}input[type=range]{width:100%}
label{display:block;color:var(--muted);font-size:13px}label input{margin-top:5px}
.check{display:flex;align-items:center;gap:8px;color:var(--text);font-size:15px}.check input{margin:0}
.formgrid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:11px;margin-bottom:12px}
.chart{width:100%;height:230px;display:block;margin-top:8px}
.legend{display:flex;gap:14px;flex-wrap:wrap;color:var(--muted);font-size:13px}
.legend i{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:5px}
.tablewrap{overflow-x:auto}table{border-collapse:collapse;width:100%;white-space:nowrap;text-align:left}
th,td{padding:10px 8px;border-bottom:1px solid var(--line);font-size:14px}th{color:var(--muted);font-weight:500}
.notice{margin:10px 0;color:var(--warn);font-size:13px}
.message{display:none;position:fixed;right:16px;bottom:16px;z-index:10;max-width:min(440px,calc(100vw - 32px));padding:12px 16px;border:1px solid var(--line);border-radius:10px;background:#203043;color:var(--accent);box-shadow:0 4px 18px #0006}
.message.show{display:block}.message.error{color:var(--red)}
.address{color:var(--accent);overflow-wrap:anywhere;font-size:13px}
.foot{margin-top:14px;color:var(--muted);font-size:12px}
@media(max-width:900px){.statgrid{grid-template-columns:repeat(3,minmax(0,1fr))}}
@media(max-width:820px){.live,.side,.half{grid-column:1/-1}.panel{padding:15px}main{padding:16px 12px 32px}}
@media(max-width:520px){.statgrid{grid-template-columns:repeat(2,minmax(0,1fr))}}
</style>
</head>
<body>
<main>
<header>
  <div><div class="eyebrow">ESP32-S3 / GAS MONITOR 2.3</div><h1>气体监测与报警</h1><a class="address" id="address" href="/">当前访问地址</a></div>
  <div><div id="connection" class="badge">正在连接设备</div><small id="updated"></small></div>
</header>
<div class="grid">
  <section class="panel live">
    <div class="liveTop"><h2 style="margin:0">实时监测</h2><div id="alarm" class="status unknown">等待数据</div></div>
    <div class="big" id="pct">—<span>%</span></div>
    <div class="muted">相对读数 · 按当前校准范围换算</div>
    <div class="track"><div id="fill" class="fill"></div></div>
    <div class="facts"><div>ADC <b id="raw">—</b></div><div><span id="voltageLabel">ADC 电压</span> <b id="millivolts">—</b></div><div>人体感应 <b id="pir">—</b></div></div>
    <div class="notice" id="sensorHint"></div>
    <div class="notice" id="reason"></div>
  </section>
  <section class="panel side">
    <h2>蜂鸣器控制</h2>
    <p class="muted" id="soundState">等待设备状态</p>
    <p class="foot" id="buzzerMode">等待驱动状态</p>
    <div class="actions">
      <button id="mute" type="button" data-control disabled>静音 60 秒</button>
      <button id="test" type="button" data-control disabled>鸣响测试 3 秒</button>
    </div>
    <p class="foot">静音到时自动恢复，设备重启后恢复自动报警。</p>
  </section>
  <section class="panel full">
    <h2>累计统计</h2>
    <div class="statgrid">
      <div class="metric"><small>采样次数</small><b id="samples">—</b></div>
      <div class="metric"><small>平均相对读数</small><b id="mean">—</b></div>
      <div class="metric"><small>最大相对读数</small><b id="max">—</b></div>
      <div class="metric"><small>最小相对读数</small><b id="min">—</b></div>
      <div class="metric"><small>报警次数</small><b id="alarms">—</b></div>
      <div class="metric"><small>累计报警时间</small><b id="alarmTime">—</b></div>
    </div>
    <p class="foot" id="storage">真实采样约每秒一次，统计保存在设备中。</p>
  </section>
  <section class="panel full">
    <h2>采样趋势</h2>
    <div class="legend"><span><i style="background:#4fd3bd"></i>每分钟平均</span><span><i style="background:#ffbd69"></i>每分钟峰值</span></div>
    <canvas id="chart" class="chart" aria-label="最近采样分钟的平均值与峰值趋势"></canvas>
    <p class="foot" id="historyNote">显示最近 60 个有采样的分钟段。关机期间不会生成数据。</p>
  </section>
  <section class="panel half">
    <h2>报警与校准设置</h2>
    <form id="configForm">
      <div class="formgrid">
        <label>烟雾阈值（ADC）<input id="smoke" name="smoke" type="number" min="1" max="4095" required></label>
        <label>高值阈值（ADC）<input id="high" name="high" type="number" min="1" max="4095" required></label>
        <label>回差（ADC）<input id="hysteresis" name="hysteresis" type="number" min="1" max="4095" required></label>
        <label>零点（ADC）<input id="zero" name="zero" type="number" min="0" max="4095" required></label>
        <label>满量程（ADC）<input id="full" name="full" type="number" min="1" max="4095" required></label>
      </div>
      <button class="primary" type="submit" data-control disabled>保存设置</button>
    </form>
    <p class="foot">达到烟雾阈值且有人时报警。达到高值阈值时直接报警。回差用于解除报警，减少边界抖动。</p>
  </section>
  <section class="panel half">
    <div class="liveTop"><h2>最近报警记录</h2><button id="reset" class="danger" type="button" data-control disabled>清空统计</button></div>
    <div class="tablewrap"><table><thead><tr><th>时间</th><th>原因</th><th>ADC</th></tr></thead><tbody id="events"></tbody></table></div>
    <p class="foot">保留最近 32 次报警。打开网页后会校准设备时间；无法确定时间的记录显示开机次数和运行时间。</p>
  </section>
</div>
<div id="message" class="message" role="status" aria-live="polite"></div>
<p class="foot">读数百分比为相对量，实际气体浓度需要针对传感器校准。实验装置请勿替代经过认证的气体或火灾报警器。</p>
</main>
<script>
const $ = id => document.getElementById(id);
const configKeys = ["smoke","high","hysteresis","zero","full"];
let state = null, buckets = [], online = false, configDirty = false;
let pollCount = 0, historyBusy = false, toastTimer = 0, lastTimeSync = 0;
let requestTail = Promise.resolve();
let lastStateAt = 0, pollTimer = 0, pollBusy = false;
const reasonText = r => r === 2 ? "读数过高" : r === 1 ? "有烟雾且有人" : "正常";
const percent = n => Number(n).toFixed(1) + "%";
const number = n => Number(n).toLocaleString("zh-CN");
function duration(s) {
  s = Math.max(0, Math.floor(s));
  if (s >= 86400) return Math.floor(s/86400) + "天 " + Math.floor(s%86400/3600) + "小时";
  if (s >= 3600) return Math.floor(s/3600) + "小时 " + Math.floor(s%3600/60) + "分";
  if (s >= 60) return Math.floor(s/60) + "分 " + s%60 + "秒";
  return s + "秒";
}
function timeLabel(item) {
  if (item.epoch) return new Date(item.epoch * 1000).toLocaleString("zh-CN", {hour12:false});
  return "第" + item.boot + "次开机 +" + duration(item.second);
}
function shortTime(item) {
  if (item.epoch) return new Date(item.epoch * 1000).toLocaleTimeString("zh-CN", {hour:"2-digit",minute:"2-digit",hour12:false});
  return "+" + Math.floor(item.second/60) + "分";
}
function notify(text, error=false) {
  clearTimeout(toastTimer);
  $("message").textContent = text;
  $("message").className = error ? "message show error" : "message show";
  toastTimer = setTimeout(() => { $("message").className = "message"; }, error ? 9000 : 4000);
}
function setOnline(value) {
  online = value;
  document.querySelectorAll("[data-control]").forEach(b => {
    const needsBuzzer = b.id === "mute" || b.id === "test";
    b.disabled = !online || b.dataset.pending === "1" || (needsBuzzer && state && !state.buzzerReady);
  });
}
function request(path, data) {
  const result = requestTail.then(() => sendRequest(path, data));
  requestTail = result.catch(() => {});
  return result;
}
async function sendRequest(path, data) {
  const controller = typeof AbortController !== "undefined" ? new AbortController() : null;
  const timer = controller ? setTimeout(() => controller.abort(), 8000) : 0;
  const options = {cache:"no-store", signal:controller ? controller.signal : undefined};
  if (data !== undefined) {
    options.method = "POST";
    options.body = new URLSearchParams(data);
  }
  try {
    const res = await fetch(path, options);
    let body;
    try { body = await res.json(); }
    catch (e) {
      if (e.name === "AbortError") throw e;
      throw new Error("设备返回的数据格式异常");
    }
    if (!res.ok) {
      const errors = {invalid_values:"输入值无效",invalid_range:"请检查阈值、回差与校准范围",storage_failed:"设备存储失败",buzzer_unavailable:"蜂鸣器驱动不可用"};
      throw new Error(errors[body.error] || "设备请求失败");
    }
    return body;
  } catch (e) {
    if (e.name === "AbortError" || e instanceof TypeError) {
      throw new Error(data === undefined ? "连接设备失败" : "连接中断，操作结果未确认，请核对设备状态");
    }
    throw e;
  } finally {
    if (timer) clearTimeout(timer);
  }
}
function fillForms(s) {
  configKeys.forEach(k => { $(k).value = s[k]; });
}
function render(s) {
  if (!Number.isFinite(s.raw) || !Number.isFinite(s.samples)) throw new Error("设备数据格式异常");
  state = s;
  lastStateAt = Date.now();
  setOnline(true);
  $("connection").textContent = "设备在线";
  $("connection").className = "badge good";
  $("updated").textContent = "更新于 " + new Date(lastStateAt).toLocaleTimeString("zh-CN",{hour12:false});
  $("alarm").textContent = !s.ready ? "等待采样" : s.alarm ? "报警中" :
    s.lowReading ? "读数待检查" : "正常";
  $("alarm").className = !s.ready || s.lowReading ? "status unknown" : s.alarm ? "status alarm" : "status";
  if (s.alarm) $("alarm").className = "status alarm";
  $("pct").textContent = s.ready ? Number(s.pct).toFixed(1) : "—";
  const unit = document.createElement("span"); unit.textContent = "%"; $("pct").appendChild(unit);
  $("fill").style.width = (s.ready ? Math.max(0,Math.min(100,s.pct)) : 0) + "%";
  $("fill").className = s.alarm ? "fill alarm" : "fill";
  $("raw").textContent = s.ready ? s.raw : "—";
  $("voltageLabel").textContent = "GPIO" + s.gasPin + " 电压";
  $("millivolts").textContent = s.ready ? s.millivolts + " mV" : "—";
  $("pir").textContent = s.ready ? (s.pir ? "有人" : "无人") : "—";
  $("sensorHint").textContent = s.lowReading ?
    "ADC 连续接近 0。请检查 MQ-2 供电、共地和 GPIO" + s.gasPin + " 分压接线。" : "";
  $("reason").textContent = s.alarm ? "报警原因：" + reasonText(s.reason) : "";
  $("buzzerMode").textContent = !s.buzzerReady ? "驱动初始化失败，请查看串口。" :
    s.buzzerPassive ? "无源 PWM · " + s.buzzerHz + " Hz" : "有源开关驱动";
  $("soundState").textContent = !s.buzzerReady ? "蜂鸣器驱动不可用" : s.testSeconds ? "测试中，剩余 " + s.testSeconds + " 秒" :
    s.muteSeconds ? "已静音，剩余 " + s.muteSeconds + " 秒" : "自动模式 · " + (s.alarm ? "报警鸣响中" : "当前安静");
  $("mute").textContent = s.muteSeconds ? "恢复自动鸣响" : "静音 60 秒";
  $("samples").textContent = number(s.samples);
  $("mean").textContent = s.samples ? percent(s.meanPct) : "—";
  $("max").textContent = s.samples ? percent(s.maxPct) : "—";
  $("min").textContent = s.samples ? percent(s.minPct) : "—";
  $("alarms").textContent = number(s.alarms);
  $("alarmTime").textContent = duration(s.alarmSeconds);
  $("storage").textContent = s.storageOK ? "真实采样约每秒一次，统计定期保存于设备。" : "设备存储异常，统计可能无法保存。";
  $("storage").className = s.storageOK ? "foot" : "notice";
  if (!configDirty) fillForms(s);
}
async function refreshState() {
  const s = await request("/api/state"); render(s);
}
function renderEvents(events) {
  const body = $("events"); body.replaceChildren();
  if (!events.length) {
    const row = body.insertRow(); const cell = row.insertCell(); cell.colSpan = 3;
    cell.textContent = "暂无报警记录"; cell.className = "muted"; return;
  }
  events.forEach(e => {
    const row = body.insertRow();
    [timeLabel(e), reasonText(e.reason), e.raw].forEach(v => { row.insertCell().textContent = v; });
  });
}
async function refreshHistory() {
  if (historyBusy) return;
  historyBusy = true;
  try {
    const h = await request("/api/history");
    buckets = h.buckets; renderEvents(h.events); drawChart();
    $("historyNote").textContent = "显示最近 60 个有采样的分钟段。关机期间不会生成数据。";
  } catch (e) {
    $("historyNote").textContent = "趋势或记录刷新失败，稍后重试。";
    throw e;
  } finally { historyBusy = false; }
}
function drawChart() {
  const canvas = $("chart"), ctx = canvas.getContext("2d");
  const w = Math.max(220, canvas.clientWidth), h = canvas.clientHeight || 230;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(w*dpr); canvas.height = Math.round(h*dpr);
  ctx.setTransform(dpr,0,0,dpr,0,0);
  const left=38, right=w-12, top=12, bottom=h-29;
  ctx.font="12px system-ui"; ctx.textBaseline="middle";
  [0,25,50,75,100].forEach(v => {
    const y=bottom-(bottom-top)*v/100;
    ctx.strokeStyle="#29394b";ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();
    ctx.fillStyle="#a6b7c9";ctx.textAlign="right";ctx.fillText(v+"",left-7,y);
  });
  if (!buckets.length) {
    ctx.textAlign="center";ctx.fillText("暂无采样", (left+right)/2, (top+bottom)/2);return;
  }
  const x = i => buckets.length === 1 ? (left+right)/2 : left+(right-left)*i/(buckets.length-1);
  const y = v => bottom-(bottom-top)*Math.max(0,Math.min(100,v))/100;
  [["peak","#ffbd69"],["mean","#4fd3bd"]].forEach(pair => {
    ctx.strokeStyle=pair[1];ctx.fillStyle=pair[1];ctx.lineWidth=2;ctx.beginPath();
    buckets.forEach((b,i) => { if (!i) ctx.moveTo(x(i),y(b[pair[0]])); else ctx.lineTo(x(i),y(b[pair[0]])); });
    ctx.stroke();
    if (buckets.length===1) { ctx.beginPath();ctx.arc(x(0),y(buckets[0][pair[0]]),3,0,Math.PI*2);ctx.fill(); }
  });
  ctx.fillStyle="#a6b7c9";ctx.textAlign="left";ctx.fillText(shortTime(buckets[0]),left,bottom+16);
  if (buckets.length>1) {ctx.textAlign="right";ctx.fillText(shortTime(buckets[buckets.length-1]),right,bottom+16);}
}
async function action(button, path, data, success, history=false, onSuccess=null) {
  if (!online || button.dataset.pending === "1") return;
  button.dataset.pending = "1"; setOnline(online);
  notify("正在发送…");
  try {
    await request(path, data);
    if (onSuccess) onSuccess();
    notify(success);
    refreshState().catch(() => {});
    if (history) refreshHistory().catch(() => {});
  } catch (e) { notify(e.message || "无法连接设备", true); }
  finally { delete button.dataset.pending; setOnline(online); }
}
$("configForm").addEventListener("input", () => { configDirty = true; });
$("configForm").addEventListener("submit", e => {
  e.preventDefault();
  const button = e.currentTarget.querySelector("button");
  const data = {};
  configKeys.forEach(k => { data[k] = $(k).value; });
  if (!(+data.smoke < +data.high && +data.hysteresis < +data.smoke && +data.zero < +data.full)) {
    notify("请检查阈值、回差与校准范围", true); return;
  }
  action(button,"/api/config",data,"设置已保存",true,() => {
    configDirty = configKeys.some(k => $(k).value !== data[k]);
  });
});
$("mute").addEventListener("click", () => {
  if (state) action($("mute"),"/api/mute",{enabled:state.muteSeconds?0:1},state.muteSeconds?"已恢复自动鸣响":"已静音 60 秒");
});
$("test").addEventListener("click", () => action($("test"),"/api/test",{},"蜂鸣器测试已启动"));
$("reset").addEventListener("click", () => {
  if (confirm("清空设备内的累计统计、趋势和报警记录？此操作无法撤销。"))
    action($("reset"),"/api/reset",{},"统计已清空",true);
});
async function syncTime() {
  try { await request("/api/time",{epoch:Math.floor(Date.now()/1000)}); } catch (_) {}
}
function markOffline() {
  setOnline(false);
  $("connection").textContent = "连接中断，正在重试";
  $("connection").className = "badge bad";
  $("alarm").textContent = "数据已过期";
  $("alarm").className = "status unknown";
  $("pct").textContent = "—";
  $("raw").textContent = "—";
  $("millivolts").textContent = "—";
  $("pir").textContent = "—";
  $("fill").style.width = "0%";
  $("soundState").textContent = "设备离线，状态待刷新";
  $("sensorHint").textContent = "";
}
async function poll() {
  if (pollBusy) return;
  pollBusy = true;
  clearTimeout(pollTimer);
  try {
    await refreshState();
    if (Date.now() - lastTimeSync > 600000) { lastTimeSync = Date.now(); syncTime(); }
    if (pollCount++ % 20 === 0) refreshHistory().catch(() => {});
  } catch (_) {
    markOffline();
  } finally {
    pollBusy = false;
    pollTimer = setTimeout(poll,1500);
  }
}
document.addEventListener("visibilitychange", () => {
  if (!document.hidden) {
    if (lastStateAt && Date.now() - lastStateAt > 12000) markOffline();
    poll();
  }
});
setInterval(() => {
  if (lastStateAt && Date.now() - lastStateAt > 12000) markOffline();
},3000);
window.addEventListener("resize", drawChart);
$("address").textContent = location.origin;
drawChart(); poll();
</script>
</body>
</html>)__UI__";

namespace {

constexpr uint8_t GAS_PIN = 4;
constexpr uint8_t PIR_PIN = 5;
constexpr uint8_t BUZZER_PIN = 6;
constexpr uint8_t POWER_PIN = 13;
constexpr uint32_t BUZZER_FREQ_HZ = 2000;
constexpr uint32_t SAMPLE_MS = 1000;
constexpr uint32_t SAVE_MS = 300000;
constexpr uint32_t TEST_MS = 3000;
constexpr uint32_t MUTE_MS = 60000;
constexpr uint32_t WIFI_RETRY_MS = 10000;
constexpr uint32_t DIAG_MS = 5000;
constexpr size_t EVENT_CAP = 32;
constexpr size_t BUCKET_CAP = 60;
constexpr uint32_t CONFIG_MAGIC = 0x47434631;
constexpr uint32_t STATS_MAGIC = 0x47535431;

struct Config {
  uint32_t magic;
  uint16_t smoke;
  uint16_t high;
  uint16_t hysteresis;
  uint16_t zero;
  uint16_t full;
};

struct Alarm {
  bool smoke = false;
  bool high = false;
  bool active = false;
  uint8_t reason = 0;
};

struct Event {
  uint32_t boot;
  uint32_t second;
  uint32_t epoch;
  uint16_t raw;
  uint8_t reason;
};

struct Bucket {
  uint32_t boot;
  uint32_t minute;
  uint32_t epoch;
  uint32_t sum;
  uint16_t count;
  uint16_t peak;
};

struct Statistics {
  uint32_t magic;
  uint32_t boot;
  uint64_t samples;
  uint64_t sum;
  uint64_t alarmSeconds;
  uint64_t alarms;
  uint16_t minimum;
  uint16_t maximum;
  uint8_t eventHead;
  uint8_t eventCount;
  uint8_t bucketHead;
  uint8_t bucketCount;
  Event events[EVENT_CAP];
  Bucket buckets[BUCKET_CAP];
};

WebServer server(80);
Preferences prefs;
Config config = {CONFIG_MAGIC, 1124, 2409, 161, 241, 3533};
Statistics stats = {};
Alarm alarmState;

uint16_t gasRaw = 0;
uint32_t gasMv = 0;
bool pirDetected = false;
bool sampleReady = false;
uint8_t lowSamples = 0;
bool storageReady = false;
bool storageOK = false;
bool buzzerReady = false;
bool buzzerOn = false;
uint64_t muteUntil = 0;
uint64_t testUntil = 0;
uint64_t lastSampleMs = 0;
uint64_t lastSaveMs = 0;
uint64_t lastDiagMs = 0;
esp_reset_reason_t bootReset = ESP_RST_UNKNOWN;
uint32_t syncEpoch = 0;
uint32_t syncSecond = 0;
volatile uint32_t wifiDrops = 0;
volatile uint8_t wifiLastReason = 0;
uint32_t wifiDownSince = 0;
bool wifiWasUp = false;
bool serverStarted = false;

uint64_t nowMs() { return (uint64_t)esp_timer_get_time() / 1000ULL; }

const char *resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

bool validConfig(const Config &c) {
  return c.magic == CONFIG_MAGIC && c.zero > 0 && c.zero < c.full &&
         c.hysteresis < c.smoke && c.smoke < c.high && c.full >= 1024 && c.full <= 4095;
}

double relativePct(uint16_t raw) {
  uint16_t full = config.full;
  uint16_t zero = config.zero;
  if (full <= zero) return 0.0;
  if (raw <= zero) return 0.0;
  if (raw >= full) return 100.0;
  return ((double)(raw - zero) * 100.0) / (double)(full - zero);
}

void clearStats() {
  memset(&stats, 0, sizeof(stats));
  stats.magic = STATS_MAGIC;
  stats.minimum = 4095;
}

bool statsValid() {
  return stats.magic == STATS_MAGIC && stats.eventHead < EVENT_CAP &&
         stats.eventCount <= EVENT_CAP && stats.bucketHead < BUCKET_CAP &&
         stats.bucketCount <= BUCKET_CAP;
}

bool saveStats() {
  if (!storageReady) return false;
  storageOK = prefs.putBytes("stats", &stats, sizeof(stats)) == sizeof(stats);
  return storageOK;
}

bool saveConfig() {
  if (!storageReady) return false;
  storageOK = prefs.putBytes("config", &config, sizeof(config)) == sizeof(config);
  return storageOK;
}

void loadStorage() {
  storageReady = prefs.begin("gasalarm", false);
  storageOK = storageReady;
  if (!storageReady) {
    clearStats();
    stats.boot = 1;
    return;
  }
  Config savedConfig;
  if (prefs.getBytesLength("config") == sizeof(savedConfig) &&
      prefs.getBytes("config", &savedConfig, sizeof(savedConfig)) == sizeof(savedConfig) &&
      validConfig(savedConfig)) {
    config = savedConfig;
  }
  if (prefs.getBytesLength("stats") == sizeof(stats)) {
    if (prefs.getBytes("stats", &stats, sizeof(stats)) != sizeof(stats) || !statsValid()) {
      clearStats();
    }
  } else {
    clearStats();
  }
  uint32_t prevBoot = prefs.getUInt("boots", 0);
  stats.boot = prevBoot + 1;
  storageOK = prefs.putUInt("boots", stats.boot) == sizeof(uint32_t);
}

uint32_t epochAt(uint32_t boot, uint32_t second, uint32_t stored) {
  if (stored != 0) return stored;
  if (boot == stats.boot && syncEpoch != 0) return syncEpoch + (second - syncSecond);
  return 0;
}

void addEvent(uint32_t second) {
  Event &e = stats.events[stats.eventHead];
  e.boot = stats.boot;
  e.second = second;
  e.epoch = epochAt(stats.boot, second, 0);
  e.raw = gasRaw;
  e.reason = alarmState.reason;
  stats.eventHead = (stats.eventHead + 1) % EVENT_CAP;
  if (stats.eventCount < EVENT_CAP) ++stats.eventCount;
}

void addBucket(uint32_t second) {
  uint32_t minute = second / 60;
  if (stats.bucketCount == 0) {
    Bucket &b = stats.buckets[stats.bucketHead];
    memset(&b, 0, sizeof(b));
    b.boot = stats.boot;
    b.minute = minute;
    b.epoch = epochAt(stats.boot, second, 0);
    stats.bucketCount = 1;
  }
  Bucket &b = stats.buckets[(stats.bucketHead + stats.bucketCount - 1) % BUCKET_CAP];
  if (b.minute != minute) {
    stats.bucketHead = (stats.bucketHead + 1) % BUCKET_CAP;
    uint8_t index = (stats.bucketHead + stats.bucketCount - 1) % BUCKET_CAP;
    Bucket &fresh = stats.buckets[index];
    memset(&fresh, 0, sizeof(fresh));
    fresh.boot = stats.boot;
    fresh.minute = minute;
    fresh.epoch = epochAt(stats.boot, second, 0);
    if (stats.bucketCount < BUCKET_CAP) ++stats.bucketCount;
  }
  Bucket &cur = stats.buckets[(stats.bucketHead + stats.bucketCount - 1) % BUCKET_CAP];
  cur.sum += gasRaw;
  ++cur.count;
  if (gasRaw > cur.peak) cur.peak = gasRaw;
}

void evaluateAlarm() {
  if (!alarmState.smoke && gasRaw >= config.smoke) {
    alarmState.smoke = true;
  } else if (alarmState.smoke && gasRaw < (uint16_t)(config.smoke - config.hysteresis)) {
    alarmState.smoke = false;
  }
  if (!alarmState.high && gasRaw >= config.high) {
    alarmState.high = true;
  } else if (alarmState.high && gasRaw < (uint16_t)(config.high - config.hysteresis)) {
    alarmState.high = false;
  }
  alarmState.reason = alarmState.high ? 2 : ((alarmState.smoke && pirDetected) ? 1 : 0);
  alarmState.active = alarmState.reason != 0;
}

void sample(uint64_t now) {
  uint32_t second = (uint32_t)(now / 1000ULL);
  uint32_t rawSum = 0;
  for (int i = 0; i < 8; ++i) rawSum += (uint32_t)analogRead(GAS_PIN);
  gasRaw = (uint16_t)((rawSum + 4) / 8);
  uint32_t mvSum = 0;
  for (int i = 0; i < 4; ++i) mvSum += (uint32_t)analogReadMilliVolts(GAS_PIN);
  gasMv = (mvSum + 2) / 4;
  sampleReady = true;
  if (gasRaw <= 5) {
    if (lowSamples < 10) ++lowSamples;
  } else {
    lowSamples = 0;
  }
  pirDetected = digitalRead(PIR_PIN) == HIGH;

  bool wasActive = alarmState.active;
  evaluateAlarm();

  ++stats.samples;
  stats.sum += gasRaw;
  if (gasRaw < stats.minimum) stats.minimum = gasRaw;
  if (gasRaw > stats.maximum) stats.maximum = gasRaw;
  if (alarmState.active) ++stats.alarmSeconds;
  addBucket(second);
  if (alarmState.active && !wasActive) {
    ++stats.alarms;
    addEvent(second);
    saveStats();
    lastSaveMs = now;
  }

  if (now - lastDiagMs >= DIAG_MS) {
    lastDiagMs = now;
    Serial.printf("t=%lus raw=%u mv=%u pir=%u alarm=%u reason=%u\n",
                  (unsigned long)(now / 1000ULL), (unsigned)gasRaw, (unsigned)gasMv,
                  pirDetected ? 1 : 0, alarmState.active ? 1 : 0,
                  (unsigned)alarmState.reason);
  }
}

void initBuzzer() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  buzzerReady = ledcAttach(BUZZER_PIN, BUZZER_FREQ_HZ, 8);
  if (buzzerReady) {
    ledcWrite(BUZZER_PIN, 0);
  } else {
    Serial.println("Buzzer PWM init failed");
  }
}

void updateBuzzer(uint64_t now) {
  if (!buzzerReady) return;
  bool testing = now < testUntil;
  bool alarming = alarmState.active && now >= muteUntil;
  bool on = false;
  if (testing) {
    on = true;
  } else if (alarming) {
    on = ((now / 250ULL) % 2ULL) == 0;
  }
  if (on != buzzerOn) {
    ledcWrite(BUZZER_PIN, on ? 128 : 0);
    buzzerOn = on;
  }
}

void onWifiDisconnected(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    wifiDrops = (uint32_t)wifiDrops + 1;
    wifiLastReason = (uint8_t)info.wifi_sta_disconnected.reason;
  }
}

void maintainWifi(uint64_t now) {
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected) {
    if (!wifiWasUp) {
      wifiWasUp = true;
      Serial.print("WiFi connected: ");
      Serial.println(WiFi.localIP());
    }
    wifiDownSince = 0;
    if (!serverStarted) {
      server.begin();
      serverStarted = true;
      Serial.print("Web: http://");
      Serial.print(WiFi.localIP());
      Serial.println("/");
    }
    server.handleClient();
    return;
  }
  if (wifiWasUp) {
    wifiWasUp = false;
    wifiDownSince = (uint32_t)now;
    Serial.printf("WiFi lost (reason=%u)\n", (unsigned)wifiLastReason);
  }
  if (wifiDownSince == 0) wifiDownSince = (uint32_t)now;
  if ((uint32_t)now - wifiDownSince >= WIFI_RETRY_MS) {
    wifiDownSince = (uint32_t)now;
    Serial.println("WiFi reconnect attempt");
    WiFi.disconnect(false, false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void field(String &out, const char *name, uint64_t value) {
  out += '"';
  out += name;
  out += "\":";
  char buf[24];
  snprintf(buf, sizeof(buf), "%llu", (unsigned long long)value);
  out += buf;
  out += ',';
}

void field(String &out, const char *name, bool value) {
  out += '"';
  out += name;
  out += "\":";
  out += value ? "true" : "false";
  out += ',';
}

void decimal(String &out, const char *name, double value) {
  out += '"';
  out += name;
  out += "\":";
  char buf[24];
  snprintf(buf, sizeof(buf), "%.1f", value);
  out += buf;
  out += ',';
}

void finishObject(String &out) {
  if (out.length() > 0 && out.charAt(out.length() - 1) == ',') {
    out.remove(out.length() - 1);
  }
  out += "}\n";
}

void sendError(int code, const String &message) {
  String body = "{\"ok\":false,\"error\":\"";
  body += message;
  body += "\"}\n";
  server.send(code, "application/json; charset=utf-8", body);
}

void sendOK(const String &extra) {
  String body = "{\"ok\":true";
  if (extra.length()) {
    body += ',';
    body += extra;
  }
  body += "}\n";
  server.send(200, "application/json; charset=utf-8", body);
}

bool argument(const char *name, String &value) {
  if (!server.hasArg(name)) return false;
  value = server.arg(name);
  value.trim();
  return value.length() > 0;
}

bool numberArg(const char *name, uint16_t &value) {
  String text;
  if (!argument(name, text)) return false;
  for (unsigned i = 0; i < text.length(); ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
  }
  long parsed = text.toInt();
  if (parsed <= 0 || parsed > 4095) return false;
  value = (uint16_t)parsed;
  return true;
}

void sendState() {
  uint64_t now = nowMs();
  uint32_t drops = wifiDrops;
  uint8_t reason = wifiLastReason;
  double meanRaw = stats.samples ? (double)stats.sum / (double)stats.samples : 0.0;

  String out;
  out.reserve(1200);
  out += '{';
  field(out, "raw", (uint64_t)gasRaw);
  field(out, "ready", sampleReady);
  field(out, "gasPin", (uint64_t)GAS_PIN);
  field(out, "millivolts", (uint64_t)gasMv);
  field(out, "lowReading", lowSamples >= 10);
  decimal(out, "pct", relativePct(gasRaw));
  field(out, "pir", pirDetected);
  field(out, "alarm", alarmState.active);
  field(out, "reason", (uint64_t)alarmState.reason);
  field(out, "soundOn", buzzerOn);
  field(out, "buzzerReady", buzzerReady);
  field(out, "buzzerPassive", true);
  field(out, "buzzerHz", (uint64_t)BUZZER_FREQ_HZ);
  field(out, "muteSeconds", now < muteUntil ? (muteUntil - now + 999ULL) / 1000ULL : 0ULL);
  field(out, "testSeconds", now < testUntil ? (testUntil - now + 999ULL) / 1000ULL : 0ULL);
  field(out, "smoke", (uint64_t)config.smoke);
  field(out, "high", (uint64_t)config.high);
  field(out, "hysteresis", (uint64_t)config.hysteresis);
  field(out, "zero", (uint64_t)config.zero);
  field(out, "full", (uint64_t)config.full);
  field(out, "samples", stats.samples);
  field(out, "alarms", stats.alarms);
  field(out, "alarmSeconds", stats.alarmSeconds);
  field(out, "minRaw", stats.samples ? (uint64_t)stats.minimum : 0ULL);
  field(out, "maxRaw", stats.samples ? (uint64_t)stats.maximum : 0ULL);
  decimal(out, "minPct", stats.samples ? relativePct(stats.minimum) : 0.0);
  decimal(out, "maxPct", stats.samples ? relativePct(stats.maximum) : 0.0);
  decimal(out, "meanPct", relativePct((uint16_t)(meanRaw + 0.5)));
  field(out, "storageOK", storageOK);
  field(out, "boot", (uint64_t)stats.boot);
  field(out, "uptimeSeconds", now / 1000ULL);
  field(out, "resetCode", (uint64_t)bootReset);
  out += "\"resetReason\":\"";
  out += resetReasonName(bootReset);
  out += "\",";
  field(out, "wifiDrops", (uint64_t)drops);
  field(out, "wifiReason", (uint64_t)reason);
  finishObject(out);
  server.send(200, "application/json; charset=utf-8", out);
}

void sendHistory() {
  uint64_t now = nowMs();
  String out;
  out.reserve(12000);
  out += "{\"ok\":true,\"boot\":";
  out += String((unsigned long)stats.boot);
  out += ",\"samples\":";
  out += String((unsigned long long)stats.samples);
  out += ",\"alarms\":";
  out += String((unsigned long long)stats.alarms);
  out += ",\"alarmSeconds\":";
  out += String((unsigned long long)stats.alarmSeconds);
  out += ",\"events\":[";
  for (size_t i = 0; i < stats.eventCount; ++i) {
    Event &e = stats.events[(stats.eventHead + EVENT_CAP - stats.eventCount + i) % EVENT_CAP];
    uint32_t epoch = epochAt(e.boot, e.second, e.epoch);
    out += "{\"epoch\":";
    out += String((unsigned long)epoch);
    out += ",\"uptime\":";
    out += String((unsigned long)e.second);
    out += ",\"raw\":";
    out += String((unsigned)e.raw);
    out += ",\"pct\":";
    out += String((int)(relativePct(e.raw) + 0.5));
    out += ",\"reason\":";
    out += String((unsigned)e.reason);
    out += "},";
  }
  if (out.endsWith(",")) out.remove(out.length() - 1);
  out += "],\"buckets\":[";
  for (size_t i = 0; i < stats.bucketCount; ++i) {
    Bucket &b = stats.buckets[(stats.bucketHead + i) % BUCKET_CAP];
    uint32_t epoch = epochAt(b.boot, b.minute * 60, b.epoch);
    out += "{\"epoch\":";
    out += String((unsigned long)epoch);
    out += ",\"uptime\":";
    out += String((unsigned long)(b.minute * 60));
    out += ",\"mean\":";
    out += b.count ? String((int)(relativePct((uint16_t)(b.sum / b.count)) + 0.5)) : String("0");
    out += ",\"peak\":";
    out += String((int)(relativePct(b.peak) + 0.5));
    out += "},";
  }
  if (out.endsWith(",")) out.remove(out.length() - 1);
  out += "],\"current\":{\"raw\":";
  out += String((unsigned)gasRaw);
  out += ",\"pct\":";
  out += String((int)(relativePct(gasRaw) + 0.5));
  out += ",\"reason\":";
  out += String((unsigned)alarmState.reason);
  out += ",\"alarm\":";
  out += alarmState.active ? "true" : "false";
  out += "},\"now\":";
  out += String((unsigned long)(now / 1000ULL));
  out += "}\n";
  server.send(200, "application/json; charset=utf-8", out);
}

void handleRoot() { server.send_P(200, "text/html; charset=utf-8", WEB_UI); }

void setConfig() {
  Config next = config;
  if (!numberArg("smoke", next.smoke) || !numberArg("high", next.high) ||
      !numberArg("hysteresis", next.hysteresis) || !numberArg("zero", next.zero) ||
      !numberArg("full", next.full)) {
    sendError(400, "阈值必须是 1~4095 的整数");
    return;
  }
  if (!validConfig(next)) {
    sendError(400, "需满足 zero < full，且 smoke < high");
    return;
  }
  config = next;
  saveConfig();
  sendOK("");
}

void setMute() {
  String enabled;
  bool mute = argument("enabled", enabled) && enabled == "true";
  muteUntil = mute ? nowMs() + MUTE_MS : 0;
  sendOK(String("\"muteSeconds\":") + String((unsigned long)(mute ? MUTE_MS / 1000 : 0)));
}

void handleTest() {
  if (!buzzerReady) {
    sendError(503, "蜂鸣器 PWM 未初始化");
    return;
  }
  testUntil = nowMs() + TEST_MS;
  sendOK(String("\"testSeconds\":") + String((unsigned long)(TEST_MS / 1000)));
}

void setTime() {
  String epochText;
  if (!argument("epoch", epochText)) {
    sendError(400, "缺少 epoch");
    return;
  }
  uint32_t epoch = (uint32_t)epochText.toInt();
  if (epoch < 1600000000UL) {
    sendError(400, "epoch 无效");
    return;
  }
  syncEpoch = epoch;
  syncSecond = (uint32_t)(nowMs() / 1000ULL);
  bool changed = false;
  for (size_t i = 0; i < stats.eventCount; ++i) {
    Event &e = stats.events[(stats.eventHead + EVENT_CAP - stats.eventCount + i) % EVENT_CAP];
    if (e.boot == stats.boot && e.epoch == 0) {
      e.epoch = syncEpoch + (e.second - syncSecond);
      changed = true;
    }
  }
  for (size_t i = 0; i < stats.bucketCount; ++i) {
    Bucket &b = stats.buckets[(stats.bucketHead + i) % BUCKET_CAP];
    if (b.boot == stats.boot && b.epoch == 0) {
      b.epoch = syncEpoch + (b.minute * 60 - syncSecond);
      changed = true;
    }
  }
  if (changed) saveStats();
  sendOK(String("\"epoch\":") + String((unsigned long)syncEpoch));
}

void resetStats() {
  uint32_t boot = stats.boot;
  clearStats();
  stats.boot = boot;
  saveStats();
  sendOK("");
}

void registerRoutes() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, sendState);
  server.on("/api/history", HTTP_GET, sendHistory);
  server.on("/api/config", HTTP_POST, setConfig);
  server.on("/api/mute", HTTP_POST, setMute);
  server.on("/api/test", HTTP_POST, handleTest);
  server.on("/api/time", HTTP_POST, setTime);
  server.on("/api/reset", HTTP_POST, resetStats);
  server.onNotFound([]() {
    if (server.uri() == "/favicon.ico") {
      server.send(204);
    } else {
      sendError(404, "not found");
    }
  });
}

}  // namespace

void setup() {
  pinMode(POWER_PIN, OUTPUT);
  digitalWrite(POWER_PIN, HIGH);
  Serial.begin(115200);
  bootReset = esp_reset_reason();
  Serial.printf("Boot: %s (%d)\n", resetReasonName(bootReset), (int)bootReset);

  pinMode(PIR_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(GAS_PIN, ADC_11db);

  loadStorage();
  initBuzzer();
  registerRoutes();

  WiFi.mode(WIFI_STA);
  WiFi.setHostname("gas-alarm-s3");
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.onEvent(onWifiDisconnected, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("Connecting to WiFi...");

  lastSaveMs = nowMs();
  lastSampleMs = 0;
  lastDiagMs = 0;
}

void loop() {
  uint64_t now = nowMs();
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    sample(now);
  }
  if (now - lastSaveMs >= SAVE_MS) {
    lastSaveMs = now;
    saveStats();
  }
  updateBuzzer(now);
  maintainWifi(now);
  delay(2);
}
