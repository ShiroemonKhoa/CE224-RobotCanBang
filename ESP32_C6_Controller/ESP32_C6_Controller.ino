/**
  ******************************************************************************
  * @file           : ESP32_C6_Controller.ino
  * @brief          : Web Controller, Telemetry Gateway & Live Realtime Graph
  *                   for ESP32-C6 Super Mini (With Interactive Feedback)
  ******************************************************************************
  * Sơ đồ nối dây với STM32F407VET6:
  *   ESP32-C6 TX (GPIO16) -> STM32 PD6 (USART2_RX)
  *   ESP32-C6 RX (GPIO17) -> STM32 PD5 (USART2_TX)
  *   ESP32-C6 GND         -> Mass chung hệ thống (GND)
  *   ESP32-C6 5V          -> Nguồn 5V từ mạch Buck
  ******************************************************************************
  */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_wifi.h>

Preferences prefs;

// Thông tin Wi-Fi Access Point phát từ ESP32-C6
const char *ssid = "XeCanBang_C6";
const char *password = "12345678";

// Địa chỉ IP tĩnh tùy chỉnh cho xe (tránh trùng 192.168.4.1 mặc định của nhiều mạch ESP khác)
IPAddress ap_ip(192, 168, 50, 1);
IPAddress ap_gateway(192, 168, 50, 1);
IPAddress ap_subnet(255, 255, 255, 0);

// Chân UART kết nối STM32 (USART2 trên PD5/PD6)
#define STM32_RX_PIN 17 // Chân RX ESP32 nhận từ PD5 (TX) của STM32
#define STM32_TX_PIN 16 // Chân TX ESP32 truyền sang PD6 (RX) của STM32

WebServer server(80);

// Dữ liệu Telemetry nhận từ STM32
volatile float live_angle = 0.0f;
volatile float live_speed = 0.0f;
volatile int live_pwm_l = 0;
volatile int live_pwm_r = 0;
volatile int live_status = 0; // 0: Dừng/Ngã, 1: Đang cân bằng, 2: Chế độ Test
volatile float live_zero = -2.5f;
volatile unsigned long last_stm32_time = 0;
volatile unsigned long rx_bytes_total = 0;
char last_packet_str[64] = "Chua co";

// Trạng thái chống kẹt lệnh khi mất kết nối Wi-Fi hoàn toàn
bool drive_active = false;

// Cấu hình PID và Điểm 0 lưu vĩnh viễn trong Flash NVS của ESP32 (Chuẩn hóa xe 808g)
float saved_kp = 165.0f;
float saved_kd = 2.2f;
float saved_ksp = 0.38f;
float saved_ksi = 0.0016f;
float saved_zero = -3.55f;
bool config_synced = false;

// Giao diện Web HTML5 + CSS + Canvas Real-Time Graph (100% Offline, Không cần Internet)
const char PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
  <title>Xe Cân Bằng STM32 & ESP32-C6</title>
  <style>
    * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
    body {
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
      background: #12131c;
      color: #e0e6ed;
      text-align: center;
      margin: 0;
      padding: 10px;
      user-select: none;
    }
    h2 { margin: 6px 0 2px 0; color: #00d2ff; font-size: 20px; }
    .badge {
      display: inline-block;
      padding: 4px 12px;
      border-radius: 20px;
      font-size: 13px;
      font-weight: bold;
      margin-bottom: 4px;
    }
    .badge-ok { background: #00e676; color: #000; }
    .badge-warn { background: #ff9100; color: #000; }
    .badge-err { background: #ff1744; color: #fff; animation: blink 1s infinite; }
    @keyframes blink { 50% { opacity: 0.5; } }

    .diag-text { font-size: 11px; color: #7986cb; margin-bottom: 8px; }

    /* Toast Notification */
    #toast {
      position: fixed;
      top: 15px;
      left: 50%;
      transform: translateX(-50%);
      background: #00e676;
      color: #000;
      font-weight: bold;
      font-size: 14px;
      padding: 8px 18px;
      border-radius: 25px;
      box-shadow: 0 4px 15px rgba(0,230,118,0.5);
      display: none;
      z-index: 999;
      animation: fadeIn 0.2s;
    }
    @keyframes fadeIn { from { opacity: 0; transform: translate(-50%, -10px); } to { opacity: 1; transform: translate(-50%, 0); } }

    .card {
      background: #1b1d2a;
      border: 1px solid #2a2d42;
      border-radius: 12px;
      padding: 10px;
      margin-bottom: 10px;
      box-shadow: 0 4px 12px rgba(0,0,0,0.4);
    }
    .grid-4 {
      display: grid;
      grid-template-columns: 1fr 1fr 1fr 1fr;
      gap: 6px;
    }
    .box {
      background: #242738;
      padding: 8px 4px;
      border-radius: 8px;
      border: 1px solid #32364e;
    }
    .box-lbl { font-size: 11px; color: #8f9bb3; }
    .box-val { font-size: 18px; font-weight: bold; color: #00d2ff; margin-top: 2px; }

    /* Canvas Graph */
    #chart-container {
      position: relative;
      width: 100%;
      height: 160px;
      background: #0d0e15;
      border-radius: 8px;
      overflow: hidden;
      border: 1px solid #2e3248;
    }
    canvas { width: 100%; height: 100%; display: block; }

    /* D-PAD Controller */
    .ctrl-wrap {
      display: grid;
      grid-template-columns: 75px 75px 75px;
      grid-gap: 10px;
      justify-content: center;
      margin: 8px auto;
    }
    .btn {
      background: #292d42;
      color: #fff;
      border: 2px solid #3e4464;
      border-radius: 14px;
      height: 60px;
      font-size: 24px;
      font-weight: bold;
      cursor: pointer;
      display: flex;
      align-items: center;
      justify-content: center;
      box-shadow: 0 4px #181a27;
      transition: all 0.05s ease;
    }
    .btn:active, .btn.active {
      background: #00d2ff;
      color: #000;
      border-color: #00e676;
      transform: translateY(3px);
      box-shadow: 0 1px #181a27;
    }
    .btn-stop { background: #ff1744; border-color: #ff5252; color: #fff; }
    .btn-stop:active { background: #d50000; color: #fff; }

    /* Mode Switcher (Joystick / Keypad / DS4) */
    .mode-tabs {
      display: inline-flex;
      flex-wrap: wrap;
      justify-content: center;
      background: #12131c;
      border-radius: 10px;
      padding: 4px;
      margin-bottom: 10px;
      border: 1px solid #2e334d;
    }
    .mode-tab {
      background: transparent;
      color: #8f9bb3;
      border: none;
      padding: 7px 11px;
      border-radius: 7px;
      font-size: 13px;
      font-weight: bold;
      cursor: pointer;
      transition: all 0.15s ease;
    }
    .mode-tab.active {
      background: #00d2ff;
      color: #000;
    }

    /* Virtual Joystick */
    #joy-base {
      width: 210px;
      height: 210px;
      margin: 6px auto;
      border-radius: 50%;
      background: radial-gradient(circle, #1f2336 0%, #12131c 75%);
      border: 2px solid #3e4464;
      position: relative;
      touch-action: none;
      box-shadow: inset 0 0 18px rgba(0, 0, 0, 0.7);
    }
    #joy-base::before, #joy-base::after {
      content: "";
      position: absolute;
      background: rgba(143, 155, 179, 0.18);
      pointer-events: none;
    }
    #joy-base::before { left: 50%; top: 10px; bottom: 10px; width: 1px; transform: translateX(-50%); }
    #joy-base::after  { top: 50%; left: 10px; right: 10px; height: 1px; transform: translateY(-50%); }
    #joy-knob {
      width: 72px;
      height: 72px;
      border-radius: 50%;
      background: radial-gradient(circle at 35% 35%, #40e0ff, #0088cc);
      border: 2px solid #00e676;
      box-shadow: 0 4px 14px rgba(0, 210, 255, 0.45);
      position: absolute;
      left: 50%;
      top: 50%;
      transform: translate(-50%, -50%);
      pointer-events: none;
    }
    #joy-info {
      font-size: 12px;
      color: #8f9bb3;
      margin-top: 4px;
      font-weight: bold;
    }

    /* Action Buttons */
    .btn-action {
      background: #3d5afe;
      color: #fff;
      font-weight: bold;
      font-size: 14px;
      padding: 10px 16px;
      border-radius: 8px;
      border: none;
      cursor: pointer;
      margin: 4px;
      transition: all 0.2s ease;
    }
    .btn-test { background: #ff9100; color: #000; }
    .btn-action:active { filter: brightness(1.2); transform: translateY(1px); }

    /* PID Table */
    table { width: 100%; border-collapse: collapse; margin-top: 4px; }
    td { padding: 4px; font-size: 13px; }
    .pid-inp {
      width: 70px;
      padding: 6px;
      border-radius: 6px;
      border: 1px solid #3d5afe;
      background: #12131c;
      color: #00e676;
      text-align: center;
      font-weight: bold;
      font-size: 14px;
    }
  </style>
</head>
<body>
  <h2>ROBOT CÂN BẰNG STM32</h2>
  <div id="status-badge" class="badge badge-warn">ĐANG CHỜ KẾT NỐI STM32...</div>
  <div class="diag-text" id="diag-info">Đã nhận: 0 bytes | Gói: Chưa có</div>
  <div id="toast">Thông báo</div>

  <!-- Telemetry Dashboard -->
  <div class="card">
    <div class="grid-4">
      <div class="box">
        <div class="box-lbl">GÓC NGHIÊNG</div>
        <div class="box-val" id="ang">0.0&deg;</div>
      </div>
      <div class="box">
        <div class="box-lbl">TỐC ĐỘ</div>
        <div class="box-val" id="spd">0.0</div>
      </div>
      <div class="box">
        <div class="box-lbl">ENC TRÁI</div>
        <div class="box-val" id="pwml">0</div>
      </div>
      <div class="box">
        <div class="box-lbl">ENC PHẢI</div>
        <div class="box-val" id="pwmr">0</div>
      </div>
    </div>
  </div>

  <!-- Đồ thị Real-Time -->
  <div class="card">
    <div style="display:flex; justify-content:space-between; font-size:12px; margin-bottom:4px;">
      <span style="color:#00d2ff; font-weight:bold;">&#9644; Góc nghiêng (&deg;)</span>
      <span style="color:#ffd600; font-weight:bold;">&#9644; Tốc độ bánh</span>
      <span style="color:#8f9bb3;">Thang: &plusmn;30&deg;</span>
    </div>
    <div id="chart-container">
      <canvas id="liveChart" width="360" height="160"></canvas>
    </div>
  </div>

  <!-- Điều khiển Joystick, Keypad & Tay cầm DS4 -->
  <div class="card">
    <div class="mode-tabs">
      <button class="mode-tab active" id="tab-joy" onclick="setCtrlMode('joy')">&#127918; JOYSTICK</button>
      <button class="mode-tab" id="tab-dpad" onclick="setCtrlMode('dpad')">&#10010; KEYPAD</button>
      <button class="mode-tab" id="tab-ds4" onclick="setCtrlMode('ds4')">&#127918; DS4 WEB</button>
    </div>

    <div style="display:flex; justify-content:center; align-items:center; gap:10px; margin-bottom:8px;">
      <button class="btn-action" style="padding:5px 14px; margin:0; background:#292d42; border:1px solid #3e4464;" onclick="changeSpdLevel(-1)">&#8722;</button>
      <span id="spd-lvl-disp" style="font-size:13px; font-weight:bold; color:#ffd600;">Tốc độ: 7/10 (v=14)</span>
      <button class="btn-action" style="padding:5px 14px; margin:0; background:#292d42; border:1px solid #3e4464;" onclick="changeSpdLevel(1)">+</button>
    </div>

    <div id="joy-panel">
      <div id="joy-base">
        <div id="joy-knob"></div>
      </div>
      <div id="joy-info">Tiến/Lùi: 0 | Rẽ: 0</div>
    </div>

    <div id="dpad-panel" style="display:none;">
      <div class="ctrl-wrap">
        <div></div>
        <button class="btn" id="btn-fwd">&#9650;</button>
        <div></div>
        <button class="btn" id="btn-left">&#9664;</button>
        <button class="btn btn-stop" id="btn-stop">&#9632;</button>
        <button class="btn" id="btn-right">&#9654;</button>
        <div></div>
        <button class="btn" id="btn-bwd">&#9660;</button>
        <div></div>
      </div>
    </div>

    <div id="ds4-panel" style="display:none; padding:10px; background:#12131c; border-radius:10px; border:1px solid #2e334d; margin:6px 0;">
      <div id="ds4-status" style="font-size:13px; font-weight:bold; color:#ff9100;">Chưa thấy tay cầm — Nhấn nút bất kỳ trên DS4!</div>
      <div id="ds4-info" style="font-size:13px; color:#00d2ff; margin-top:6px; font-weight:bold;">Tiến/Lùi: 0 | Rẽ: 0</div>
      <div style="font-size:11px; color:#8f9bb3; margin-top:8px; line-height:1.45;">
        Cần Trái (Lên/Xuống): Tiến/Lùi | Cần Phải (Trái/Phải): Rẽ<br>
        L1 / R1: Giảm / Tăng tốc (thang 10) | X/O: Dừng | &#9651;: Bật/Tắt Motor | &#9633;: Test<br>
        <span style="color:#7986cb;">*Chrome trên ĐT/PC qua HTTP nếu không nhận tay cầm: bật flag <b>unsafely-treat-insecure-origin-as-secure</b> cho http://192.168.50.1 hoặc dùng <b>py ds4_control.py</b>.</span>
      </div>
    </div>

    <div style="margin-top:8px; display:flex; justify-content:center; flex-wrap:wrap;">
      <button class="btn-action btn-test" id="btn-test-motor" onclick="triggerTest()">&#9881; TEST ĐỘNG CƠ (2 Giây)</button>
      <button class="btn-action" id="btn-toggle-motor" style="background:#e91e63;" onclick="toggleMotor()">&#128308; TẮT ĐỘNG CƠ ĐỂ CÂN 0</button>
    </div>
  </div>

  <!-- Cân chỉnh PID Online -->
  <div class="card">
    <div style="font-size:14px; font-weight:bold; color:#00d2ff; margin-bottom:4px;">THÔNG SỐ BỘ ĐIỀU KHIỂN PID</div>
    <table>
      <tr>
        <td>Kp Góc:</td><td><input id="kp" class="pid-inp" value="165.0"></td>
        <td>Kd Góc:</td><td><input id="kd" class="pid-inp" value="2.20"></td>
      </tr>
      <tr>
        <td>Kp Tốc độ:</td><td><input id="ksp" class="pid-inp" value="0.38"></td>
        <td>Ki Tốc độ:</td><td><input id="ksi" class="pid-inp" value="0.0016"></td>
      </tr>
      <tr>
        <td>Điểm 0 cơ khí:</td>
        <td colspan="3"><input id="zero" class="pid-inp" style="width:110px" value="-3.55"> &deg;</td>
      </tr>
    </table>
    <div style="font-size:12px; color:#00e676; margin-top:4px;" id="current-zero-disp">Điểm 0 thực tế trên xe: 0.0&deg;</div>
    <div style="margin-top:8px;">
      <button class="btn-action" id="btn-save-pid" style="background:#00c853;" onclick="applyPID()">Lưu PID</button>
      <button class="btn-action" id="btn-save-zero" style="background:#ff6d00;" onclick="applyZero()">Lưu Điểm 0</button>
    </div>
  </div>

  <script>
    function showToast(msg, isErr) {
      var t = document.getElementById("toast");
      t.innerText = msg;
      t.style.background = isErr ? "#ff1744" : "#00e676";
      t.style.color = isErr ? "#fff" : "#000";
      t.style.display = "block";
      setTimeout(function() { t.style.display = "none"; }, 2000);
    }

    function sendReq(url, cb) {
      var x = new XMLHttpRequest();
      x.open("GET", url, true);
      x.timeout = 800;
      x.onload = function() { if (cb) cb(true); };
      x.onerror = x.ontimeout = function() { if (cb) cb(false); };
      x.send();
    }

    function sendDrive(v, w) {
      sendReq("/drive?v=" + v + "&w=" + w);
    }

    function triggerTest() {
      var btn = document.getElementById("btn-test-motor");
      btn.innerText = "⏳ ĐANG TEST ĐỘNG CƠ...";
      sendReq("/action?act=test", function(ok) {
        showToast("Đang test động cơ trong 2 giây!", false);
        setTimeout(function() { btn.innerText = "⚙ TEST ĐỘNG CƠ (2 Giây)"; }, 2200);
      });
    }

    var motorOff = false;
    function toggleMotor() {
      var btn = document.getElementById("btn-toggle-motor");
      if (!motorOff) {
        motorOff = true;
        sendReq("/action?act=motor_off", function(ok) {
          btn.innerText = "🟢 BẬT ĐỘNG CƠ CÂN BẰNG";
          btn.style.background = "#00c853";
          showToast("Đã TẮT động cơ để tìm Điểm 0!", false);
        });
      } else {
        motorOff = false;
        sendReq("/action?act=motor_on", function(ok) {
          btn.innerText = "🔴 TẮT ĐỘNG CƠ ĐỂ CÂN 0";
          btn.style.background = "#e91e63";
          showToast("Đã BẬT lại động cơ cân bằng!", false);
        });
      }
    }

    function applyPID() {
      var btn = document.getElementById("btn-save-pid");
      btn.innerText = "⏳ ĐANG LƯU...";
      var kp = document.getElementById("kp").value;
      var kd = document.getElementById("kd").value;
      var ksp = document.getElementById("ksp").value;
      var ksi = document.getElementById("ksi").value;
      var z = document.getElementById("zero").value;

      sendReq("/set_pid?kp=" + kp + "&kd=" + kd + "&ksp=" + ksp + "&ksi=" + ksi + "&z=" + z, function(ok) {
        if (ok) {
          btn.innerText = "✓ ĐÃ LƯU TẤT CẢ!";
          btn.style.background = "#00e676";
          btn.style.color = "#000";
          showToast("Đã lưu PID & Điểm 0 sang STM32 thành công!", false);
        } else {
          btn.innerText = "LỖI LƯU!";
          showToast("Lỗi gửi lệnh sang ESP32!", true);
        }
        setTimeout(function() {
          btn.innerText = "Lưu PID";
          btn.style.background = "#00c853";
          btn.style.color = "#fff";
        }, 1500);
      });
    }

    function applyZero() {
      var btn = document.getElementById("btn-save-zero");
      btn.innerText = "⏳ ĐANG LƯU...";
      var z = document.getElementById("zero").value;

      sendReq("/set_zero?z=" + z, function(ok) {
        if (ok) {
          btn.innerText = "✓ ĐÃ LƯU ĐIỂM 0 (" + z + "°)!";
          btn.style.background = "#00e676";
          btn.style.color = "#000";
          showToast("Đã cập nhật Điểm 0 cơ khí = " + z + "°!", false);
        } else {
          btn.innerText = "LỖI LƯU!";
          showToast("Lỗi gửi lệnh sang ESP32!", true);
        }
        setTimeout(function() {
          btn.innerText = "Lưu Điểm 0";
          btn.style.background = "#ff6d00";
          btn.style.color = "#fff";
        }, 1500);
      });
    }

    // Thang tốc độ 1-10 (Mặc định 7/10 => MAX_V = 14, MAX_W = 48; mỗi nấc +/-2 tốc độ, +/-3 góc rẽ)
    var speedLevel = 7;
    function getMaxV() { return speedLevel * 2; }
    function getMaxW() { return 27 + speedLevel * 3; }
    function changeSpdLevel(delta) {
      speedLevel = Math.max(1, Math.min(10, speedLevel + delta));
      document.getElementById("spd-lvl-disp").innerText = "Tốc độ: " + speedLevel + "/10 (v=" + getMaxV() + ")";
    }

    // Chuyển đổi qua lại giữa Joystick, Keypad và DS4 Web
    var activeCtrlMode = "joy";
    function setCtrlMode(mode) {
      activeCtrlMode = mode;
      sendDrive(0, 0);
      document.getElementById("joy-panel").style.display = (mode === "joy") ? "block" : "none";
      document.getElementById("dpad-panel").style.display = (mode === "dpad") ? "block" : "none";
      document.getElementById("ds4-panel").style.display = (mode === "ds4") ? "block" : "none";
      document.getElementById("tab-joy").className = "mode-tab" + ((mode === "joy") ? " active" : "");
      document.getElementById("tab-dpad").className = "mode-tab" + ((mode === "dpad") ? " active" : "");
      document.getElementById("tab-ds4").className = "mode-tab" + ((mode === "ds4") ? " active" : "");
    }

    // Xử lý Virtual Joystick (Kéo 360 độ mượt + chống nghẽn HTTP)
    (function() {
      var base = document.getElementById("joy-base");
      var knob = document.getElementById("joy-knob");
      var info = document.getElementById("joy-info");
      var MAX_R = 68;     // Bán kính kéo tối đa (px)
      var dragging = false;
      var activeTouchId = null;
      var lastSentTime = 0;
      var lastV = 0, lastW = 0;

      function updateJoy(clientX, clientY) {
        var rect = base.getBoundingClientRect();
        var cx = rect.left + rect.width / 2;
        var cy = rect.top + rect.height / 2;
        var dx = clientX - cx;
        var dy = clientY - cy;
        var dist = Math.sqrt(dx * dx + dy * dy);
        if (dist > MAX_R) {
          dx = (dx / dist) * MAX_R;
          dy = (dy / dist) * MAX_R;
        }
        knob.style.transform = "translate(calc(-50% + " + dx.toFixed(1) + "px), calc(-50% + " + dy.toFixed(1) + "px))";

        var nx = dx / MAX_R;
        var ny = -dy / MAX_R; // Kéo lên (dy < 0) -> Tiến (v > 0)
        var v = (Math.abs(ny) < 0.12) ? 0 : Math.round(ny * getMaxV());
        var w = (Math.abs(nx) < 0.12) ? 0 : Math.round(nx * getMaxW());
        info.innerText = "Tiến/Lùi: " + v + " | Rẽ: " + w;

        var now = Date.now();
        if ((v !== lastV || w !== lastW) && (now - lastSentTime >= 90)) {
          lastV = v; lastW = w;
          lastSentTime = now;
          sendDrive(v, w);
        }
      }

      function resetJoy() {
        if (!dragging) return;
        dragging = false;
        activeTouchId = null;
        knob.style.transform = "translate(-50%, -50%)";
        info.innerText = "Tiến/Lùi: 0 | Rẽ: 0";
        lastV = 0; lastW = 0;
        lastSentTime = Date.now();
        sendDrive(0, 0);
      }

      base.addEventListener("touchstart", function(e) {
        e.preventDefault();
        if (e.changedTouches.length > 0) {
          dragging = true;
          activeTouchId = e.changedTouches[0].identifier;
          updateJoy(e.changedTouches[0].clientX, e.changedTouches[0].clientY);
        }
      }, {passive: false});

      window.addEventListener("touchmove", function(e) {
        if (!dragging) return;
        for (var i = 0; i < e.changedTouches.length; i++) {
          if (e.changedTouches[i].identifier === activeTouchId) {
            e.preventDefault();
            updateJoy(e.changedTouches[i].clientX, e.changedTouches[i].clientY);
            break;
          }
        }
      }, {passive: false});

      window.addEventListener("touchend", function(e) {
        if (!dragging) return;
        for (var i = 0; i < e.changedTouches.length; i++) {
          if (e.changedTouches[i].identifier === activeTouchId) { resetJoy(); break; }
        }
      });
      window.addEventListener("touchcancel", resetJoy);

      base.addEventListener("mousedown", function(e) {
        e.preventDefault();
        dragging = true;
        updateJoy(e.clientX, e.clientY);
      });
      window.addEventListener("mousemove", function(e) {
        if (dragging && activeTouchId === null) updateJoy(e.clientX, e.clientY);
      });
      window.addEventListener("mouseup", function() {
        if (dragging && activeTouchId === null) resetJoy();
      });
    })();

    // Gán sự kiện Touch & Mouse cho D-Pad (tự lấy tốc độ theo thang 1-10)
    function bindBtn(id, vDir, wDir) {
      var el = document.getElementById(id);
      var start = function(e) {
        e.preventDefault();
        el.classList.add("active");
        var v = vDir * getMaxV();
        var w = wDir * Math.round(getMaxW() * 0.94);
        sendDrive(v, w);
      };
      var end = function(e) { e.preventDefault(); el.classList.remove("active"); sendDrive(0, 0); };
      el.addEventListener("touchstart", start, {passive: false});
      el.addEventListener("touchend", end, {passive: false});
      el.addEventListener("touchcancel", end, {passive: false});
      el.addEventListener("mousedown", start);
      el.addEventListener("mouseup", end);
    }

    bindBtn("btn-fwd", 1, 0);
    bindBtn("btn-bwd", -1, 0);
    bindBtn("btn-left", 0, -1);
    bindBtn("btn-right", 0, 1);
    bindBtn("btn-stop", 0, 0);

    // Xử lý Tay cầm DualShock 4 trực tiếp trên trình duyệt (HTML5 Gamepad API)
    (function() {
      var ds4LastV = 0, ds4LastW = 0, ds4LastSent = 0;
      var ds4PrevBtn = {};
      function dz(val) {
        if (Math.abs(val) < 0.15) return 0;
        return (val > 0 ? 1 : -1) * (Math.abs(val) - 0.15) / 0.85;
      }
      setInterval(function() {
        if (activeCtrlMode !== "ds4") { ds4LastV = 0; ds4LastW = 0; return; }
        var stEl = document.getElementById("ds4-status");
        var infEl = document.getElementById("ds4-info");
        if (!navigator.getGamepads) {
          stEl.style.color = "#ff1744";
          stEl.innerText = "Trình duyệt chặn Gamepad trên HTTP (Hãy bật flag Chrome hoặc dùng Python)";
          return;
        }
        var gps = navigator.getGamepads();
        var gp = null;
        for (var i = 0; i < gps.length; i++) {
          if (gps[i] && gps[i].connected) { gp = gps[i]; break; }
        }
        if (!gp) {
          stEl.style.color = "#ff9100";
          stEl.innerText = "Chưa thấy tay cầm — Cắm/Bluetooth DS4 rồi nhấn nút bất kỳ!";
          if (ds4LastV !== 0 || ds4LastW !== 0) {
            ds4LastV = 0; ds4LastW = 0; sendDrive(0, 0);
          }
          return;
        }
        stEl.style.color = "#00e676";
        stEl.innerText = "Đã kết nối: " + gp.id.substring(0, 36);

        // Nút nhấn cạnh (L1=4 giảm tốc, R1=5 tăng tốc, Square=2 test, Triangle=3 motor)
        var b = gp.buttons;
        function edge(idx) {
          var cur = (b[idx] && b[idx].pressed) ? 1 : 0;
          var trig = (cur && !ds4PrevBtn[idx]);
          ds4PrevBtn[idx] = cur;
          return trig;
        }
        if (edge(4)) { changeSpdLevel(-1); showToast("Tốc độ: " + speedLevel + "/10", false); }
        if (edge(5)) { changeSpdLevel(1); showToast("Tốc độ: " + speedLevel + "/10", false); }
        if (edge(3)) toggleMotor();
        if (edge(2)) triggerTest();

        var ny = dz(-(gp.axes[1] || 0)); // Cần trái lên/xuống
        var nx = dz(gp.axes[2] || 0);    // Cần phải trái/phải
        var v = Math.round(ny * getMaxV());
        var w = Math.round(nx * getMaxW());

        // Hỗ trợ thêm phím D-Pad (12=Up, 13=Down, 14=Left, 15=Right)
        if (b[12] && b[12].pressed) v = getMaxV();
        else if (b[13] && b[13].pressed) v = -getMaxV();
        if (b[14] && b[14].pressed) w = -Math.round(getMaxW() * 0.94);
        else if (b[15] && b[15].pressed) w = Math.round(getMaxW() * 0.94);

        // Nút X (0) hoặc O (1): dừng khẩn cấp
        if ((b[0] && b[0].pressed) || (b[1] && b[1].pressed)) { v = 0; w = 0; }

        infEl.innerText = "Tiến/Lùi: " + v + " | Rẽ: " + w;
        var now = Date.now();
        var changed = (v !== ds4LastV || w !== ds4LastW);
        var isStop = (v === 0 && w === 0);
        if (changed && (isStop || now - ds4LastSent >= 85)) {
          ds4LastV = v; ds4LastW = w; ds4LastSent = now;
          sendDrive(v, w);
        }
      }, 30);
    })();

    // Xử lý đồ thị Canvas Realtime
    var canvas = document.getElementById("liveChart");
    var ctx = canvas.getContext("2d");
    var maxPoints = 80;
    var angleHistory = new Array(maxPoints).fill(0);
    var speedHistory = new Array(maxPoints).fill(0);

    function resizeCanvas() {
      canvas.width = canvas.parentElement.clientWidth;
      canvas.height = canvas.parentElement.clientHeight;
    }
    window.addEventListener("resize", resizeCanvas);
    resizeCanvas();

    function drawChart() {
      var w = canvas.width;
      var h = canvas.height;
      var midY = h / 2;

      ctx.fillStyle = "#0d0e15";
      ctx.fillRect(0, 0, w, h);

      // Vẽ lưới trục tọa độ
      ctx.strokeStyle = "#25283d";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(0, midY); ctx.lineTo(w, midY); // Trục 0 độ
      ctx.moveTo(0, midY - h * 0.33); ctx.lineTo(w, midY - h * 0.33); // +20 deg
      ctx.moveTo(0, midY + h * 0.33); ctx.lineTo(w, midY + h * 0.33); // -20 deg
      ctx.stroke();

      // Vẽ đường Tốc độ (Vàng)
      ctx.strokeStyle = "#ffd600";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      var dx = w / (maxPoints - 1);
      for (var i = 0; i < maxPoints; i++) {
        var y = midY - (speedHistory[i] / 40.0) * (h / 2);
        if (i === 0) ctx.moveTo(0, y); else ctx.lineTo(i * dx, y);
      }
      ctx.stroke();

      // Vẽ đường Góc nghiêng (Xanh dương)
      ctx.strokeStyle = "#00d2ff";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      for (var i = 0; i < maxPoints; i++) {
        var y = midY - (angleHistory[i] / 30.0) * (h / 2);
        if (i === 0) ctx.moveTo(0, y); else ctx.lineTo(i * dx, y);
      }
      ctx.stroke();
    }

    // Polling dữ liệu Telemetry mỗi 220ms (nhẹ tải TCP cho ESP32-C6)
    var isFetching = false;
    setInterval(function() {
      if (isFetching) return;
      isFetching = true;

      var x = new XMLHttpRequest();
      x.open("GET", "/telemetry", true);
      x.timeout = 400;
      x.onload = function() {
        isFetching = false;
        if (x.status === 200) {
          try {
            var d = JSON.parse(x.responseText);
            if (!window.initialConfigLoaded && d.saved_kp !== undefined) {
              window.initialConfigLoaded = true;
              document.getElementById("kp").value = d.saved_kp.toFixed(1);
              document.getElementById("kd").value = d.saved_kd.toFixed(2);
              document.getElementById("ksp").value = d.saved_ksp.toFixed(2);
              document.getElementById("ksi").value = d.saved_ksi.toFixed(4);
              document.getElementById("zero").value = d.saved_zero.toFixed(2);
            }
            document.getElementById("ang").innerText = d.angle.toFixed(1) + "°";
            document.getElementById("spd").innerText = d.speed.toFixed(1);
            document.getElementById("pwml").innerText = d.pwml;
            document.getElementById("pwmr").innerText = d.pwmr;
            document.getElementById("current-zero-disp").innerText = "Điểm 0 thực tế trên xe: " + d.saved_zero.toFixed(2) + "°";
            document.getElementById("diag-info").innerText = "Đã nhận: " + d.rx_bytes + " bytes | Gói: " + d.last_pkt;

            var badge = document.getElementById("status-badge");
            if (d.online === 0) {
              badge.className = "badge badge-err";
              badge.innerText = "MẤT KẾT NỐI UART VỚI STM32!";
            } else if (d.state === 1) {
              badge.className = "badge badge-ok";
              badge.innerText = "XE ĐANG TỰ CÂN BẰNG (RUNNING)";
            } else if (d.state === 2) {
              badge.className = "badge badge-warn";
              badge.innerText = "CHẾ ĐỘ TEST ĐỘNG CƠ";
            } else {
              badge.className = "badge badge-warn";
              badge.innerText = "XE ĐANG DỰNG TẮT / NGHIÊNG QUÁ GÓC";
            }

            angleHistory.push(d.angle);
            angleHistory.shift();
            speedHistory.push(d.speed);
            speedHistory.shift();
            drawChart();
          } catch(e) {}
        }
      };
      x.onerror = x.ontimeout = function() { isFetching = false; };
      x.send();
    }, 220);
  </script>
</body>
</html>
)rawliteral";

// Hàm phân tích 1 ký tự từ chuỗi UART STM32
void parseTelemetryChar(char c) {
  static char buf[64];
  static uint8_t idx = 0;

  if (c == '$') {
    idx = 0;
    buf[idx++] = c;
  } else if (idx > 0 && idx < sizeof(buf) - 1) {
    buf[idx++] = c;
    if (c == '#') {
      buf[idx] = '\0';
      uint8_t j = 0;
      for (uint8_t k = 0; buf[k] != '\0' && j < sizeof(last_packet_str) - 1; k++) {
        char ch = buf[k];
        if (ch >= 0x20 && ch <= 0x7E && ch != '"' && ch != '\\') {
          last_packet_str[j++] = ch;
        }
      }
      last_packet_str[j] = '\0';

      long a_x10 = 0, s_x10 = 0, z_x10 = 0;
      float a_f = 0.0f, s_f = 0.0f;
      int pl = 0, pr = 0, st = 0;

      // 1. Phân tích định dạng số nguyên x10 có điểm 0 ($DATA,%ld,%ld,%d,%d,%d,%ld#)
      if (sscanf(buf, "$DATA,%ld,%ld,%d,%d,%d,%ld#", &a_x10, &s_x10, &pl, &pr, &st, &z_x10) >= 4) {
        live_angle = (float)a_x10 / 10.0f;
        live_speed = (float)s_x10 / 10.0f;
        live_pwm_l = pl;
        live_pwm_r = pr;
        live_status = st;
        live_zero = (float)z_x10 / 10.0f;
        last_stm32_time = millis();
      }
      // 2. Thử phân tích dạng 5 phần tử ($DATA,%ld,%ld,%d,%d,%d#)
      else if (sscanf(buf, "$DATA,%ld,%ld,%d,%d,%d#", &a_x10, &s_x10, &pl, &pr, &st) >= 4) {
        live_angle = (float)a_x10 / 10.0f;
        live_speed = (float)s_x10 / 10.0f;
        live_pwm_l = pl;
        live_pwm_r = pr;
        live_status = st;
        last_stm32_time = millis();
      }
      // 3. Dự phòng dạng số thực float ($DATA,%f,%f,%d,%d,%d#)
      else if (sscanf(buf, "$DATA,%f,%f,%d,%d,%d#", &a_f, &s_f, &pl, &pr, &st) >= 4) {
        live_angle = a_f;
        live_speed = s_f;
        live_pwm_l = pl;
        live_pwm_r = pr;
        live_status = st;
        last_stm32_time = millis();
      }
      idx = 0;
    }
  } else {
    idx = 0;
  }
}

void processStream(Stream &p) {
  while (p.available()) {
    char c = p.read();
    rx_bytes_total++;
    parseTelemetryChar(c);
  }
}

void sendCommandToSTM(const char* cmd) {
  Serial1.print(cmd);
}

void handleRoot() {
  server.send(200, "text/html", PAGE_HTML);
}

void handleDrive() {
  int v = server.hasArg("v") ? server.arg("v").toInt() : 0;
  int w = server.hasArg("w") ? server.arg("w").toInt() : 0;
  drive_active = (v != 0 || w != 0);
  char cmd[32];
  snprintf(cmd, sizeof(cmd), "$CMD,%d,%d#\r\n", v, w);
  sendCommandToSTM(cmd);
  server.send(200, "text/plain", "OK");
}

void handleAction() {
  String act = server.hasArg("act") ? server.arg("act") : "";
  if (act == "test") {
    drive_active = false;
    sendCommandToSTM("$TEST#\r\n");
  } else if (act == "motor_off") {
    drive_active = false;
    sendCommandToSTM("$MOTORS_OFF#\r\n");
  } else if (act == "motor_on") {
    sendCommandToSTM("$MOTORS_ON#\r\n");
  }
  server.send(200, "text/plain", "OK");
}

void loadConfigFromFlash() {
  prefs.begin("robot_cfg", false);
  saved_kp = prefs.getFloat("kp", 165.0f);
  saved_kd = prefs.getFloat("kd", 2.20f);
  saved_ksp = prefs.getFloat("ksp", 0.38f);
  saved_ksi = prefs.getFloat("ksi", 0.0016f);
  saved_zero = prefs.getFloat("zero", -3.55f);
  prefs.end();
}

void savePIDToFlash(float kp, float kd, float ksp, float ksi) {
  prefs.begin("robot_cfg", false);
  prefs.putFloat("kp", kp);
  prefs.putFloat("kd", kd);
  prefs.putFloat("ksp", ksp);
  prefs.putFloat("ksi", ksi);
  prefs.end();
  saved_kp = kp;
  saved_kd = kd;
  saved_ksp = ksp;
  saved_ksi = ksi;
}

void saveZeroToFlash(float z) {
  prefs.begin("robot_cfg", false);
  prefs.putFloat("zero", z);
  prefs.end();
  saved_zero = z;
}

void sendConfigToSTM32() {
  char buf[64];
  snprintf(buf, sizeof(buf), "$PID,%.1f,%.2f,%.2f,%.4f#\r\n", saved_kp, saved_kd, saved_ksp, saved_ksi);
  sendCommandToSTM(buf);
  delay(20);
  snprintf(buf, sizeof(buf), "$ZERO,%.2f#\r\n", saved_zero);
  sendCommandToSTM(buf);
}

void handleSetPID() {
  String kp = server.arg("kp");
  String kd = server.arg("kd");
  String ksp = server.arg("ksp");
  String ksi = server.arg("ksi");
  savePIDToFlash(kp.toFloat(), kd.toFloat(), ksp.toFloat(), ksi.toFloat());
  String cmd = "$PID," + kp + "," + kd + "," + ksp + "," + ksi + "#\r\n";
  sendCommandToSTM(cmd.c_str());
  if (server.hasArg("z")) {
    String z = server.arg("z");
    saveZeroToFlash(z.toFloat());
    String cmdZ = "$ZERO," + z + "#\r\n";
    delay(20);
    sendCommandToSTM(cmdZ.c_str());
  }
  server.send(200, "text/plain", "OK");
}

void handleSetZero() {
  String z = server.arg("z");
  saveZeroToFlash(z.toFloat());
  String cmd = "$ZERO," + z + "#\r\n";
  sendCommandToSTM(cmd.c_str());
  server.send(200, "text/plain", "OK");
}

void handleTelemetry() {
  int online = (millis() - last_stm32_time < 1200) ? 1 : 0;
  char json[420];
  snprintf(
    json, sizeof(json),
    "{\"angle\":%.2f,\"speed\":%.1f,\"pwml\":%d,\"pwmr\":%d,\"state\":%d,\"zero\":%.2f,"
    "\"online\":%d,\"rx_bytes\":%lu,\"last_pkt\":\"%s\","
    "\"saved_kp\":%.1f,\"saved_kd\":%.2f,\"saved_ksp\":%.2f,\"saved_ksi\":%.4f,\"saved_zero\":%.2f}",
    (double)live_angle, (double)live_speed, live_pwm_l, live_pwm_r, live_status, (double)live_zero,
    online, (unsigned long)rx_bytes_total, last_packet_str,
    (double)saved_kp, (double)saved_kd, (double)saved_ksp, (double)saved_ksi, (double)saved_zero
  );
  server.send(200, "application/json", json);
}

int pickBestApChannel() {
  WiFi.mode(WIFI_STA);
  delay(80);
  int n = WiFi.scanNetworks();
  const int cands[3] = {1, 6, 11};
  long score[3] = {0, 0, 0};

  for (int i = 0; i < n; i++) {
    int ch = WiFi.channel(i);
    long rssi = WiFi.RSSI(i);
    long sig = rssi + 100; // Cường độ nhiễu: càng gần 0 dBm điểm càng cao
    if (sig < 1) sig = 1;
    for (int c = 0; c < 3; c++) {
      int diff = ch - cands[c];
      if (diff < 0) diff = -diff;
      if (diff <= 3) {
        score[c] += (4 - diff) * sig; // Tính cả trùng kênh và kênh kề chồng lấn
      }
    }
  }
  WiFi.scanDelete();

  int bestIdx = 0;
  for (int c = 1; c < 3; c++) {
    if (score[c] < score[bestIdx]) bestIdx = c;
  }
  return cands[bestIdx];
}

void setup() {
  loadConfigFromFlash();

  // Dùng riêng Serial1 trên RX=17, TX=16 (tránh xung đột GPIO16/17 với Serial0)
  Serial1.begin(115200, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);

  // Tự quét Wi-Fi xung quanh trước khi phát AP để chọn kênh sạch nhất (1, 6 hoặc 11)
  WiFi.persistent(false);
  int bestCh = pickBestApChannel();

  // Khởi tạo Wi-Fi Access Point ổn định cho ESP32-C6 Super Mini
  WiFi.mode(WIFI_AP);
  delay(50);
  WiFi.setSleep(false);
  esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  WiFi.softAPConfig(ap_ip, ap_gateway, ap_subnet); // Phải gọi TRƯỚC softAP để cấp IP 192.168.50.1
  WiFi.softAP(ssid, password, bestCh, 0, 4);       // Tự chọn kênh ít nhiễu nhất, tối đa 4 thiết bị
  WiFi.setTxPower(WIFI_POWER_17dBm);               // Cân bằng độ khỏe sóng & nhiệt trên Super Mini
  esp_wifi_set_ps(WIFI_PS_NONE);                   // Tắt hoàn toàn tiết kiệm điện ở tầng ESP-IDF
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
  esp_wifi_set_inactive_time(WIFI_IF_AP, 3600);    // Giữ kết nối 1 giờ, không tự kick sau 300s mặc định

  // Cấu hình các Endpoint Web Server
  server.on("/", handleRoot);
  server.on("/drive", handleDrive);
  server.on("/action", handleAction);
  server.on("/set_pid", handleSetPID);
  server.on("/set_zero", handleSetZero);
  server.on("/telemetry", handleTelemetry);

  server.begin();
}

void loop() {
  server.handleClient();
  processStream(Serial1);

  // Failsafe: nếu toàn bộ thiết bị rớt khỏi Wi-Fi khi xe đang chạy -> dừng ngay
  if (drive_active && WiFi.softAPgetStationNum() == 0) {
    sendCommandToSTM("$CMD,0,0#\r\n");
    drive_active = false;
  }

  // Tự động đồng bộ cấu hình đã lưu sang STM32 khi STM32 vừa kết nối
  if (!config_synced && last_stm32_time > 0 && (millis() - last_stm32_time < 800)) {
    sendConfigToSTM32();
    config_synced = true;
  }
}
