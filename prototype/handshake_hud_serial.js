/* Tech-006 Handshake-Sphere | Web Serial Bridge (230400 baud) */
let liveTelem = null, serialPort = null;

(function initSerialUI() {
  const rows = document.querySelectorAll(".row");
  if (!rows.length) return;
  const btn = document.createElement("button");
  btn.id = "usbBtn";
  btn.innerText = "🔌 USB ESP32";
  btn.onclick = connectSerial;
  rows[rows.length - 1].appendChild(btn);
})();

async function connectSerial() {
  if (!("serial" in navigator)) return alert("Web Serial не поддерживается");
  let reader = null;
  try {
    serialPort = await navigator.serial.requestPort();
    await serialPort.open({ baudRate: 230400 });
    document.getElementById("usbBtn").innerText = "🟢 LIVE ESP32";
    const dec = new TextDecoderStream();
    serialPort.readable.pipeTo(dec.writable).catch(() => {});
    reader = dec.readable.getReader();
    let buf = "";
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      buf += value;
      const lines = buf.split("\n");
      buf = lines.pop();
      for (const line of lines) parseLine(line.trim());
    }
  } catch (e) {
    console.error("Serial:", e);
  } finally {
    try { if (reader) reader.releaseLock(); } catch {}
    try { if (serialPort) await serialPort.close(); } catch {}
    serialPort = null;
    liveTelem = null;
    const btn = document.getElementById("usbBtn");
    if (btn) btn.innerText = "🔌 USB ESP32";
  }
}

function parseLine(s) {
  const p = s.split(",");
  if (p.length !== 10) return;
  const alpha = parseFloat(p[1]), delta = parseFloat(p[2]), psi = parseFloat(p[3]);
  const masses = p.slice(4, 10).map(Number);
  if (!isFinite(alpha) || !isFinite(delta) || !isFinite(psi)) return;
  if (masses.some(m => !isFinite(m))) return;
  liveTelem = { state: p[0], alpha: alpha, delta: delta, psi: psi, masses: masses };
}

