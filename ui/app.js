"use strict";
const $ = id => document.getElementById(id), key = new URLSearchParams(location.search).get("k");
const feet = !navigator.language || /^en-(US|LR)|^my/i.test(navigator.language) || navigator.language === "en";
const long = m => feet ? (m * 3.28084 < 3 ? `${Math.round(m * 39.37)} in` : `${(m * 3.28084).toFixed(1)} ft`) : m < 1 ? `${Math.round(m * 100)} cm` : `${m.toFixed(1)} m`;
let cam = 0;                                             // the camera that the panel is about
let s = null, said = "", saidUntil = 0, editing = false, areas = null;

const OF = ["/camera", "/measure", "/move", "/zoom", "/mark", "/unmark", "/feel", "/network", "/center"];
async function ask(path, args = {}) {
  if (OF.includes(path)) args = { cam, ...args };
  let r; try { r = await fetch(path, { method: "POST", headers: { "X-Key": key }, body: JSON.stringify(args) }); } catch { return complain("Stage Follow has stopped. Open it again."); }
  if (!r.ok) { complain((await r.json().catch(() => ({}))).error || "That didn't work."); return false; }
  return true;
}
function complain(text) { said = text; saidUntil = Date.now() + 7000; if (s) show(); return false; }

/* A press counts if it ends on the button it began on. Safari, and with it the Mac app, can lose a
   click when anything in the button is redrawn meanwhile, so nothing is redrawn without need either. */
const words = Object.getOwnPropertyDescriptor(Node.prototype, "textContent");
Object.defineProperty(Node.prototype, "textContent", { ...words, set(v) { if (words.get.call(this) !== String(v ?? "")) words.set.call(this, v); } });
let pressed = null, done = null, doneAt = 0;
addEventListener("pointerdown", e => { const b = e.target.closest?.("button"); pressed = b && !e.button && !b.dataset.way && !b.dataset.zoom ? b : null; }, true);
addEventListener("pointercancel", () => pressed = null, true);
addEventListener("pointerup", e => {
  const b = pressed, r = b?.getBoundingClientRect(); pressed = null; if (!b || !b.isConnected) return;
  if (e.clientX < r.left - 10 || e.clientX > r.right + 10 || e.clientY < r.top - 10 || e.clientY > r.bottom + 10) return;
  done = b; doneAt = performance.now(); b.click();
}, true);
addEventListener("click", e => { if (e.isTrusted && e.detail && done && performance.now() - doneAt < 600) { e.stopImmediatePropagation(); e.preventDefault(); done = null; } }, true);

/* ---- the panel: one step open at a time ---- */
const STEPS = ["lidarStep", "stageStep", "cameraStep", "lineStep"];
let chosen = null, current = "", changing = false;      // chosen: a step the user opened, or "" for none
STEPS.forEach(id => $(id).querySelector(".head").onclick = () => { chosen = $(id).querySelector(".body").hidden ? id : ""; if (editing) $("edit").click(); show(); });
function steps(done, locks) {
  const next = STEPS.find((_, k) => !done[k]) || "";
  if (next !== current) { current = next; if (!editing) chosen = null; }
  const wish = chosen ?? next, open = locks[STEPS.indexOf(wish)] ? "" : wish;
  STEPS.forEach((id, k) => {
    const e = $(id), head = e.querySelector(".head"), locked = locks[k];
    e.classList.toggle("ok", done[k]); e.classList.toggle("now", id === next); e.classList.toggle("later", !done[k] && id !== next);
    head.disabled = locked; head.ariaExpanded = open === id; e.querySelector(".body").hidden = open !== id;
  });
}
function fold(on) { document.body.classList.toggle("folded", on); $("fold").textContent = on ? "Show setup" : "Hide setup"; $("fold").ariaExpanded = !on; try { localStorage.folded = on ? 1 : ""; } catch {} }
$("fold").onclick = () => fold(!document.body.classList.contains("folded"));
try { if (localStorage.folded) fold(true); } catch {}

async function ports() {
  const list = await fetch(`/ports?k=${key}`).then(r => r.json()).catch(() => []), old = $("port").value;
  $("port").replaceChildren(...list.map(([d, name, kind]) => new Option(kind === "computer" ? `Lidar on ${name}` : kind === "lidar" ? `Lidar (${d.split(/[\\/]/).pop()})` : d.split(/[\\/]/).pop(), d)), new Option("Lidar on another computer…", "other"));
  $("noLidar").hidden = list.some(([, , kind]) => kind === "lidar" || kind === "computer");
  if (!old && s?.source.startsWith("net:")) { if ([...$("port").options].some(o => o.value === s.source)) $("port").value = s.source; else { $("port").value = "other"; $("other").value = s.source.slice(4); } }
  if (old && [...$("port").options].some(o => o.value === old)) $("port").value = old;
}
setInterval(() => { if (!s?.lidar && document.activeElement !== $("port")) ports(); }, 3000);
$("port").onchange = () => { show(); if ($("port").value === "other") $("other").focus(); else $("port").blur(); };
$("connect").onclick = () => s?.lidar ? ask("/disconnect") : ask("/connect", { port: $("port").value === "other" ? "net:" + $("other").value.trim() : $("port").value });
$("other").onkeydown = e => { if (e.key === "Enter") $("connect").click(); };
$("practice").onclick = () => ask("/connect", { port: "practice" });
$("share").onclick = () => ask("/share", { on: !s.sharing }); $("shareInstead").onclick = () => ask("/share", { on: true });
$("learn").onclick = () => ask("/learn");
$("cameraForm").onsubmit = async e => { e.preventDefault(); if (await ask("/camera", { host: $("host").value, user: $("user").value, password: $("password").value })) changing = false; };
$("practiceCamera").onclick = async () => { if (await ask("/camera", { host: "practice" })) changing = false; };
$("change").onclick = () => { changing = true; show(); $("host").focus(); };
$("measure").onclick = () => ask("/measure");
let marking = false;
$("mark").onclick = async () => { marking = true; show(); await ask("/mark"); marking = false; show(); };
$("phoneOn").onclick = () => ask("/phone", { on: true }); $("phoneOff").onclick = () => ask("/phone", { on: false });
$("unmark").onclick = () => ask("/unmark");
$("go").onclick = toggle;
function toggle() { ask(s?.following ? "/hold" : "/start"); }

/* ---- several cameras: the panel sets up one at a time ---- */
function pick(k) { if (k === cam || !s.cameras[k]) return; stopTurn(); cam = k; changing = false; chosen = null; feelUntil = 0; spotsShown = netsShown = ""; $("host").value = $("user").value = $("password").value = ""; if (document.activeElement !== view) document.activeElement.blur(); one(); show(); }
function one() { cam = Math.min(cam, s.cameras.length - 1); const c = s.cameras[cam]; Object.assign(s, { camera: c, spots: c.spots, error: c.error, shot: c.shot, feel: c.feel }); s.network.camera = c.network; }
$("center").onclick = () => ask("/center");
$("add").onclick = async () => { const k = s.cameras.length; if (await ask("/addcamera")) { const t = setInterval(() => { if (s.cameras.length > k) { clearInterval(t); pick(k); } }, 40); setTimeout(() => clearInterval(t), 3000); } };
$("removeCamera").onclick = () => { changing = false; $("host").value = ""; ask("/removecamera", { cam }); };
$("called").onchange = e => { ask("/namecamera", { cam, name: e.target.value }); e.target.blur(); }; $("called").onkeydown = e => { if (e.key === "Enter") e.target.blur(); };
const ready = c => c.on && c.measuring === null && c.spots.length > 2 && c.error !== null;
let rigsShown = "";
function cameras(able, gone, hidden) {                   // able: lidar and stage are ready
  const many = s.cameras.length > 1; $("tabs").hidden = $("rigs").hidden = $("naming").hidden = $("removeCamera").hidden = !many; $("add").hidden = s.cameras.length >= s.most;
  $("removeCamera").disabled = s.camera.following; if (document.activeElement !== $("called")) $("called").value = s.camera.name;
  const text = many ? JSON.stringify(s.cameras.map(c => c.name)) : "";
  if (text !== rigsShown) {
    rigsShown = text; $("tabs").replaceChildren(...s.cameras.map((c, k) => { const b = document.createElement("button"); b.textContent = c.name; b.onclick = () => pick(k); return b; }));
    $("rigs").replaceChildren(...s.cameras.map((c, k) => { const b = document.createElement("button"); b.innerHTML = '<b></b><span class="act"></span><span class="does"></span><span class="off"><i></i></span>'; b.firstChild.textContent = c.name; b.onclick = () => ask(s.cameras[k].following ? "/hold" : "/start", { cam: k }); return b; }));
  }
  if (many) s.cameras.forEach((c, k) => {
    $("tabs").children[k].ariaPressed = k === cam; const b = $("rigs").children[k], state = !c.following ? (c.trouble ? "alarm" : "") : !able || c.trouble ? "alarm" : gone || hidden ? "wait" : "follow";
    if (state) b.dataset.state = state; else delete b.dataset.state;
    b.disabled = !c.following && !(able && ready(c)); b.querySelector(".act").textContent = c.following ? "Hold" : "Follow";
    b.querySelector(".does").textContent = c.trouble ? "Not answering" : !c.on ? "Not connected" : c.measuring !== null ? "Sensing speeds" : c.following ? (!able || gone ? "Holding the shot" : hidden ? "Holding on" : "Following") : !ready(c) ? "Needs lining up" : "Holding";
  });
}

for (const use of ["camera", "lidar", "phone"]) $(use + "Network").onchange = e => { e.target.blur(); ask("/network", { use, name: e.target.value }); };
let netsShown = "";
function networks() {
  const text = JSON.stringify([s.networks, s.network]); if (text === netsShown || /Network$/.test(document.activeElement.id)) return; netsShown = text;
  for (const use of ["camera", "lidar", "phone"]) {
    const now = s.network[use], list = s.networks.map(n => new Option(`${n.label} (${n.address})`, n.id));
    if (now && !s.networks.some(n => n.id === now)) list.push(new Option(`${s.chosen[now]} (not connected)`, now));
    $(use + "Network").replaceChildren(new Option("Automatic", ""), ...list); $(use + "Network").value = now;
  }
}

const FEEL = ["slack", "ease", "lead"], ABOUT = { Lock: "The most accurate. Follows every step, even if that looks restless.", Tight: "Stays close to the speaker. Even small steps move the shot.", Glide: "Closer than Natural, and just as gentle.", Natural: "Small steps don't move the shot. Good for most talks.", Calm: "Moves gently and trails a bit more. Best with a wider shot." };
let feelTimer, feelUntil = 0, styleOn = "";
for (const id of FEEL) $(id).oninput = () => { const args = { cam, [id]: +$(id).value }; feelUntil = Date.now() + 800; labels(); clearTimeout(feelTimer); feelTimer = setTimeout(() => ask("/feel", args), 120); };
document.querySelectorAll("[data-feel]").forEach(b => b.onclick = () => { const v = b.dataset.feel.split(",").map(Number); FEEL.forEach((id, k) => $(id).value = v[k]); styleOn = b.dataset.style || ""; feelUntil = Date.now() + 800; labels(); ask("/feel", { slack: v[0], ease: v[1], lead: v[2], style: b.dataset.style || "" }); });
function labels() {
  const v = FEEL.map(id => +$(id).value); $("slackOut").textContent = long(v[0]); $("easeOut").textContent = v[1] < 0.25 ? "Quick" : v[1] < 0.4 ? "Natural" : v[1] < 1.1 ? "Calm" : "Very calm"; $("leadOut").textContent = `${v[2].toFixed(2)} s`;
  let about = "Your own settings."; document.querySelectorAll("[data-feel]").forEach(b => { b.ariaPressed = b.dataset.feel.split(",").every((x, k) => Math.abs(x - v[k]) < 0.006) && (b.dataset.style || "") === styleOn; if (b.ariaPressed === "true") about = ABOUT[b.textContent]; }); $("feelHelp").textContent = about;
}

/* Turning by hand: say so again and again while a button is down, or the camera stops. */
let turning = null, stopping = null;
let queue = Promise.resolve(), waiting = 0;              // one after another, or a stop could overtake a start
function inTurn(path, args, must) { if (waiting && !must) return; waiting++; queue = queue.then(() => ask(path, args)).finally(() => waiting--); }
function pull(way) { stopTurn(); const at = cam, send = first => inTurn("/zoom", { cam: at, speed: way * 24 }, first === true); stopping = () => inTurn("/zoom", { cam: at, speed: 0 }, true); send(true); turning = setInterval(send, 200); }
function turn(way) { stopTurn(); const at = cam, send = first => inTurn("/move", { cam: at, pan: way[0] * $("pace").value, tilt: way[1] * $("pace").value }, first === true); stopping = () => inTurn("/move", { cam: at, pan: 0, tilt: 0 }, true); send(true); turning = setInterval(send, 200); }
function stopTurn() { if (turning) { clearInterval(turning); turning = null; stopping(); } }
document.querySelectorAll("[data-way]").forEach(b => { b.onpointerdown = e => { b.setPointerCapture(e.pointerId); turn(b.dataset.way.split(",").map(Number)); }; b.onpointerup = b.onpointercancel = stopTurn; });
document.querySelectorAll("[data-zoom]").forEach(b => { b.onpointerdown = e => { b.setPointerCapture(e.pointerId); pull(+b.dataset.zoom); }; b.onpointerup = b.onpointercancel = stopTurn; });
const zooms = { Equal: 1, NumpadAdd: 1, Minus: -1, NumpadSubtract: -1 };
const arrows = { ArrowUp: [0, 1], ArrowDown: [0, -1], ArrowLeft: [-1, 0], ArrowRight: [1, 0] };
addEventListener("keydown", e => {
  const at = document.activeElement, slider = at.type === "range";       // Space must always work, except where one types
  if (/^(INPUT|SELECT)$/.test(at.tagName) && !slider) { if (e.key === "Escape") at.blur(); return; }
  if (slider && arrows[e.key]) return;
  if (e.code === "Space") { e.preventDefault(); if (!e.repeat && (s?.following || !$("go").disabled)) toggle(); }
  else if (e.key === "Escape") ask("/hold");
  else if (/^[1-4]$/.test(e.key) && !e.metaKey && !e.ctrlKey && !e.altKey) pick(e.key - 1);
  else if (zooms[e.code] && s?.camera.on && !e.metaKey && !e.ctrlKey) { e.preventDefault(); if (!e.repeat) pull(zooms[e.code]); }
  else if (arrows[e.key] && s?.camera.on) { e.preventDefault(); if (!e.repeat) turn(arrows[e.key]); }
});
addEventListener("keyup", e => { if (arrows[e.key] || zooms[e.code]) stopTurn(); }); addEventListener("blur", stopTurn);

/* ---- what the state means ---- */
let spotsShown = "";
const sum = (id, text, warn) => { $(id).textContent = text; $(id).classList.toggle("warn", !!warn); };
function show() {
  const l = s.lidar, on = l?.status === "scanning", c = s.camera, target = s.people.find(p => p.target), out = s.sharing, lined = s.spots.length > 2 && s.error !== null;
  steps([on, s.learned && !s.learning && !s.walk && s.shape !== "walk", c.on && c.measuring === null, lined], [s.following, s.following, c.following, c.following]);
  $("framing").hidden = !c.following; $("center").hidden = !c.trim.some(v => Math.abs(v) > .04);
  const many = s.cameras.length > 1; $("locked").hidden = !s.following; $("locked").textContent = many ? "Lidar and stage are locked while a camera follows. A camera can be set up while it holds." : "The setup is locked while the camera follows. Press Hold to change it."; if (s.following && editing) $("edit").click();

  sum("lidarSum", !l ? "" : on ? (l.remote ? `On ${l.remote}` : l.practice ? "Practice" : "Connected") : l.status === "connecting" ? "Connecting…" : "Not answering", l && !on && l.status !== "connecting");
  $("lidarDone").textContent = !l ? "" : on ? (l.remote ? `Receiving from ${l.remote}${l.via ? ` through ${l.via}` : ""}.` : l.practice ? "Showing the practice stage." : `Connected. ${l.info}`) : l.status === "connecting" ? "Connecting…" : l.message || "Not connected.";
  $("connect").textContent = l ? "Disconnect" : "Connect"; $("connect").classList.toggle("again", !!l); $("lidarPick").hidden = $("practice").hidden = !!l;
  $("other").hidden = $("port").value !== "other"; $("share").hidden = !l || !!l.remote; $("shareHelp").hidden = !out; $("shareInstead").hidden = !on || !!l.remote || s.learned || !!s.learning;
  $("share").ariaPressed = !!out; $("share").textContent = out ? "Stop sending" : "Send to another computer";
  if (out) $("shareHelp").textContent = `On the other computer, choose “Lidar on ${out.name}”. If it isn't listed, choose “Lidar on another computer…” and enter ${out.at.join(" or ") || "this computer's address"}. Keep this window open.`;
  for (const id of ["stageStep", "cams", "cameraStep", "lineStep", "shotStep", "go"]) $(id).hidden = !!out;
  if (out) { $("lidarStep").querySelector(".body").hidden = false; $("lidarStep").querySelector(".head").ariaExpanded = true; }

  sum("stageSum", s.learning ? "Learning" : s.walk ? "Walking" : s.learned && s.shape === "walk" ? "Walk the edge" : s.learned ? "Learned" : "");
  $("learn").disabled = !on || !!s.learning; $("learn").classList.toggle("again", s.learned && !s.learning); $("learn").textContent = s.learning ? (s.learning.in ? `Step off the stage, ${s.learning.in}…` : `Learning, ${Math.round(s.learning.part * 100)}%`) : s.learned ? "Learn the empty stage again" : "Learn the empty stage";
  $("learnHelp").textContent = s.learned ? "Learn it again whenever the lidar or something on the stage has been moved." : "Clear the stage first. Lecterns, monitors and drums stay where they are.";

  const form = !c.on || changing;
  sum("cameraSum", !c.on ? "" : c.trouble ? "Not answering" : c.host === "practice" ? "Practice" : c.host, c.on && c.trouble);
  if (!$("host").value && c.host && c.host !== "practice" && document.activeElement !== $("host")) { $("host").value = c.host; $("user").value = c.user; }
  networks(); const several = new Set(s.networks.map(n => n.id)).size > 1;
  $("cameraNet").hidden = !several && !s.network.camera || c.host === "practice" && c.on && !changing; $("lidarNet").hidden = !several && !s.network.lidar || !!l && !l.remote && !out;
  document.querySelectorAll(".overlap").forEach(e => e.hidden = !s.overlap || !!s.network[e.parentNode.id.slice(0, -3)]);
  $("cameraVia").textContent = c.on && !form && c.via ? `Connected through ${c.via}.` : "";
  $("cameraForm").hidden = !form; $("measuring").hidden = form; $("change").hidden = form;
  $("measure").disabled = c.measuring !== null; $("measure").textContent = c.measuring !== null ? `Sensing, ${Math.round(c.measuring * 100)}%` : "Sense it all now";
  $("sensed").textContent = c.sensed ? `Sensed. The camera answers in ${c.delay.toFixed(2)} s.` : "Not sensed yet. Turning the camera is enough.";

  sum("lineSum", s.spots.length ? `${s.spots.length} ${s.spots.length > 1 ? "spots" : "spot"}` : "");
  $("pad").hidden = !c.on; $("mark").textContent = marking ? "Hold still…" : "Save this spot"; $("mark").disabled = marking || !c.on || !target || target.hidden || c.measuring !== null; $("mark").classList.toggle("again", lined && s.spots.length > 5);
  $("markHelp").textContent = !c.on ? "Connect the camera first." : !target ? "Waiting for someone to stand on the stage." : target.hidden ? "The lidar can't see them there. Something is in the way." : s.spots.length < 3 ? `${3 - s.spots.length} more to go before it can follow.` : s.spots.length < 4 ? "It can follow now. A fourth spot makes it more accurate." : "";
  document.querySelectorAll(".zoom").forEach(e => e.hidden = !c.on); document.querySelectorAll(".zoomNow").forEach(e => e.textContent = typeof c.zoom === "number" ? `${Math.round(c.zoom * 100)}%` : "");
  const f = s.phone; $("phoneOn").hidden = !!f; $("phoneBox").hidden = !f; $("phoneNet").hidden = !several && !s.network.phone;
  if (f) {
    $("phoneSeen").textContent = f.seen ? "Your phone is connected." : f.url ? "Scan this with your phone's camera." : "This computer isn't on that network."; $("code").hidden = !!f.seen || !f.url;
    if (f.url && $("code").dataset.url !== f.url) { $("code").dataset.url = f.url; $("code").src = `/code?k=${key}&v=${encodeURIComponent(f.url)}`; }
    $("phoneHelp").textContent = f.seen ? "" : f.url ? "The phone has to be on the same network as this computer. Keep the code to yourself: it controls the camera." : "";
  }
  const text = JSON.stringify(s.spots);
  if (text !== spotsShown) { spotsShown = text; $("spots").replaceChildren(...s.spots.map((p, k) => { const li = document.createElement("li"), b = document.createElement("button"); li.textContent = `Spot ${k + 1}`; b.textContent = "Remove"; b.ariaLabel = `Remove spot ${k + 1}`; b.onclick = () => ask("/unmark", { number: k }); li.append(b); return li; })); }
  $("unmark").hidden = s.spots.length < 2;
  if (Date.now() > feelUntil && !document.activeElement.matches("input[type=range]:active")) { FEEL.forEach((id, k) => $(id).value = s.feel[k]); styleOn = s.camera.style; labels(); }

  const base = !on ? (s.following ? "No lidar. Holding the shot." : l ? "Waiting for the lidar" : "Connect the lidar to begin") : s.learning ? (s.learning.in ? "Everyone off the stage, please" : "Learning the empty stage") : !s.learned ? "Next, learn the empty stage" : s.walk ? (s.walk.closed ? "All the way around. Use this outline?" : s.walk.path.length ? "Drawing the outline" : "Waiting for someone to walk the edge") : s.shape === "walk" ? "Next, walk the edge of the stage" : "", some = s.cameras.some(ready), it = many ? c.name : "the camera";
  const missing = base || (some ? "" : !c.on ? `Next, connect ${it}` : c.measuring !== null ? "Sensing the camera's speeds" : `Next, line up ${it}`), active = s.cameras.filter(c => c.following).length;
  const gone = !target || s.lost;
  $("status").textContent = out ? (!on ? "The lidar isn't answering. Trying again…" : out.to.length ? `Sending to ${out.to.join(" and ")}` : "Ready to send. Waiting for the other computer.") : missing || (s.following ? (gone ? "Lost them. Holding the shot." : target.hidden ? (s.veiled ? "Something is in the way. Holding on." : "They're hidden. Holding on.") : !many ? "Following" : active === s.cameras.length ? "All cameras follow" : `${active} of ${s.cameras.length} cameras follow`) : target ? `Ready. The ${many ? "cameras are" : "camera is"} holding.` : s.people.length ? "Ready. Click the person to follow." : "Ready. Nobody is on stage.");
  $("go").disabled = !!missing && !s.following; $("go").classList.toggle("on", s.following); $("goText").textContent = (s.following ? "Hold" : "Follow") + (many ? " all" : "");
  if (out) $("rigs").hidden = true; else cameras(!base, gone, target?.hidden);
  const loud = Date.now() < saidUntil; $("note").textContent = loud ? said : s.note; $("note").classList.toggle("warn", loud || s.warn);
  const bad = s.cameras.find(c => c.following && c.trouble) || s.cameras.find(c => c.trouble), alert = l?.status === "waiting" || l?.remote && l.status !== "scanning" && l.message ? l.message : bad && !out ? (many ? `${bad.name}: ${bad.trouble}` : bad.trouble) : out ? "" : s.moved && s.learned ? "The lidar or something big seems to have moved. Learn the empty stage again." : ""; $("alert").hidden = !alert; $("alert").textContent = alert;
  const state = out ? (on && out.to.length ? "follow" : on ? "" : "alarm") : !s.following ? "" : !on || bad?.following ? "alarm" : gone || target.hidden ? "wait" : "follow";
  if (state) document.body.dataset.state = state; else delete document.body.dataset.state;
}

/* ---- updates: only ever offered, and never in the middle of a show ---- */
$("record").onclick = () => ask("/record");
$("credits").onclick = async () => { const p = $("creditsText"); if (!p.textContent) p.textContent = await fetch(`/credits?k=${key}`).then(r => r.text()).catch(() => ""); p.hidden = !p.hidden; if (!p.hidden) p.scrollIntoView({ block: "nearest" }); };
$("look").onclick = () => ask("/look"); $("update").onclick = () => ask("/update");
let left = false;
function about() {
  const a = s.app, busy = a.status === "downloading" || a.status === "starting";
  $("version").textContent = `Stage Follow ${a.version}.`; $("updateNote").textContent = a.status === "looking" ? "Looking…" : a.note;
  $("look").hidden = !a.active || !!a.found || busy; $("look").disabled = a.status === "looking";
  $("offer").hidden = !a.found; $("offerText").textContent = `Version ${a.found} is out`;
  $("update").disabled = busy || s.following;
  $("update").textContent = a.status === "downloading" ? `Downloading, ${Math.round(a.progress * 100)}%` : a.status === "starting" ? "Restarting…" : s.following ? "Hold first to update" : a.status === "failed" ? "Try again" : "Update and restart";
  $("page").hidden = a.status !== "failed"; $("page").href = a.page;
  if (a.leaving && !left) { left = true; setTimeout(() => window.close(), 300); }
}

/* ---- where the lidar stands: draws the stage around it ---- */
const UNIT = feet ? 0.3048 : 1, box = z => { const xs = z.map(p => p[0]), ys = z.map(p => p[1]); return [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)]; };
const typed = id => { const v = parseFloat($(id).value.replace(",", ".")) * UNIT; return v >= 1.5 && v <= 40 ? v : null; };
let placeNow = "", placeUntil = 0;                        // just chosen: wait for the app to catch up
const markPlace = () => document.querySelectorAll("[data-place]").forEach(b => b.ariaPressed = b.dataset.place === placeNow);
function setPlace(where) {
  const w = typed("wide"), d = typed("deep"), gap = 0.15; if (!w || !d) return showPlace(true); placeNow = where; placeUntil = Date.now() + 700; markPlace(); setTimeout(showPlace, 720);
  const [x0, x1, y0, y1] = where === "left" ? [gap, w + gap, -d / 2, d / 2] : where === "right" ? [-w - gap, -gap, -d / 2, d / 2] : [-w / 2, w / 2, gap, d + gap];
  ask("/areas", { zone: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], ignore: s.ignore });
}
$("isOwn").onclick = () => { if (s.shape === "box") ask("/shape"); };
$("isBox").onclick = () => { showPlace(true); if (s.shape !== "box") setPlace(placeNow); };
$("walk").onclick = () => ask("/walk", { do: s.walk ? "use" : "start" }); $("walkStop").onclick = () => ask("/walk", { do: "stop" });
document.querySelectorAll("[data-place]").forEach(b => b.onclick = () => setPlace(b.dataset.place));
for (const id of ["wide", "deep"]) { $(id).onchange = () => setPlace(placeNow); $(id).onkeydown = e => { if (e.key === "Enter") $(id).blur(); }; }
function showPlace(force) {
  const [x0, x1, y0, y1] = box(s.zone), w = x1 - x0, middle = (x0 + x1) / 2, far = Math.max(...s.zone.map(p => Math.hypot(...p)));
  const own = s.shape !== "box", can = s.learned && !s.learning;
  $("place").hidden = editing || !!s.walk; $("isBox").ariaPressed = !own; $("isOwn").ariaPressed = own; $("boxed").hidden = own || !!s.lidar?.practice;
  $("walking").hidden = !own || !can || editing; $("walkStop").hidden = !s.walk;
  $("learnHelp").hidden = !!s.walk || own && can; $("learn").hidden = $("edit").hidden = !!s.walk;
  $("walk").classList.toggle("main", !!s.walk?.closed || !s.walk && s.shape === "walk"); $("walk").textContent = s.walk ? (s.walk.closed ? "Use this outline" : "Close with a straight line") : s.shape === "own" ? "Walk the edge again" : "Walk the edge"; $("walk").disabled = !!s.walk && s.walk.path.length < 12;
  $("walkHelp").textContent = s.walk ? "One person walks along the edge, about a foot inside it, all the way around. On a wide stage, only walk around the part the speaker uses. If the wrong person is picked, click the right one." : s.shape === "own" ? "" : "Someone walks along the edge once, and the lidar draws the outline. Everyone else stays off the stage.";
  if (Date.now() < placeUntil && !force) return;
  placeNow = middle > w / 4 ? "left" : middle < -w / 4 ? "right" : "front";
  markPlace();
  for (const [id, v] of [["wide", w], ["deep", y1 - y0]]) if (force || document.activeElement !== $(id)) $(id).value = `${+(v / UNIT).toFixed(1)} ${feet ? "ft" : "m"}`;
  $("placeHelp").textContent = far > 11 ? `The far corner is ${long(far)} from the lidar, about as far as it sees. That's fine if the speaker stays nearer, within about ${feet ? "30 ft" : "9 m"}.` : placeNow === "front" ? "" : "The lidar is halfway up the side. If yours isn't, drag the corners with Edit areas.";
  }

/* How far the speaker is from the middle of the shot, as the camera sees it. */
let shown = 0, wordsAt = 0, sides = [];
function meter() {
  const p = s.people.find(p => p.target), can = !!p && !p.hidden && !s.sharing && s.lidar?.status === "scanning", q = p && (smooth.get(p.n) || [p.x, p.y]);
  const away = shot => (q[0] - shot.camera[0]) * shot.ray[1] - (q[1] - shot.camera[1]) * shot.ray[0];
  if (s.cameras.length > 1) s.cameras.forEach((c, k) => {
    const track = $("rigs").children[k]?.lastChild; if (!track) return; const on = can && !!c.shot?.ray, v = on ? sides[k] = (sides[k] || 0) + (away(c.shot) - (sides[k] || 0)) * 0.36 : 0;
    track.style.visibility = on ? "" : "hidden"; if (on) track.firstChild.style.transform = `translateX(${Math.max(-1, Math.min(1, v / 1.2)) * (track.clientWidth / 2 - 3)}px)`;
  });
  $("meter").hidden = !can || !s.shot?.ray || s.cameras.length > 1; if ($("meter").hidden) return;
  shown += (away(s.shot) - shown) * 0.36;
  const side = $("track").clientWidth / 2 - 7; $("dot").style.transform = `translateX(${Math.max(-1, Math.min(1, shown / 1.2)) * side}px)`;
  if (performance.now() - wordsAt > 250) { wordsAt = performance.now(); $("off").textContent = Math.abs(shown) < 0.1 ? "Centered" : Math.abs(shown) > 3 ? "Far outside the shot" : `${long(Math.abs(shown))} ${shown < 0 ? "left" : "right"} of center`; }
}

/* ---- the stage from above ---- */
const view = $("view"), g = view.getContext("2d");
let scale = 60, ox = 0, oy = 0, smooth = new Map();
const px = (x, y) => [ox + x * scale, oy - y * scale], back = (a, b) => [(a - ox) / scale, (oy - b) / scale];
function fit() {
  const r = view.getBoundingClientRect(), d = devicePixelRatio || 1;
  if (view.width !== Math.round(r.width * d) || view.height !== Math.round(r.height * d)) { view.width = r.width * d; view.height = r.height * d; }
  g.setTransform(d, 0, 0, d, 0, 0);
  if (drag) return r;                                    // hold still while something is dragged
  const all = [...(areas || s).zone, [0, -0.6], ...(areas || s).ignore.flat(), ...(s.walk?.path || [])], xs = all.map(p => p[0]), ys = all.map(p => p[1]);
  const x0 = Math.min(...xs) - 0.8, x1 = Math.max(...xs) + 0.8, y0 = Math.min(...ys) - 0.5, y1 = Math.max(...ys) + 0.8;
  const k = Math.min(r.width / (x1 - x0), r.height / (y1 - y0)); scale = scale + (k - scale) * 0.5; if (Math.abs(k - scale) < 0.2) scale = k;
  ox = r.width / 2 - (x0 + x1) / 2 * scale; oy = r.height / 2 + (y0 + y1) / 2 * scale; return r;
}
function path(c) { g.beginPath(); c.forEach((p, i) => i ? g.lineTo(...px(...p)) : g.moveTo(...px(...p))); g.closePath(); }
const STATE = { follow: "70,212,138", wait: "242,181,68", alarm: "255,125,107" }, FONT = '12px -apple-system, "Helvetica Neue", sans-serif';
let over = null;                                         // the person under the pointer
function write(text, u, v, color, align = "center") { g.fillStyle = color; g.font = FONT; g.textAlign = align; g.fillText(text, u, v); }
let drawnAt = 0;
function draw() {
  requestAnimationFrame(draw); const time = performance.now(); if (!s || time - drawnAt < 30) return; drawnAt = time;      // 30 times a second is plenty
  const r = fit(), a = areas || s, tone = s.following && STATE[document.body.dataset.state] || "236,239,241"; g.clearRect(0, 0, r.width, r.height);
  if (!s.sharing) {
    // The floor, with a line every 5 feet or every meter.
    const xs = a.zone.map(p => p[0]), ys = a.zone.map(p => p[1]), x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys), step = feet ? 1.524 : 1;
    path(a.zone); g.fillStyle = "#1a1e22"; g.fill(); g.save(); g.clip(); g.strokeStyle = "#262b30"; g.lineWidth = 1; g.beginPath();
    for (let x = x0 + step; x < x1; x += step) { g.moveTo(...px(x, y0)); g.lineTo(...px(x, y1)); } for (let y = y0 + step; y < y1; y += step) { g.moveTo(...px(x0, y)); g.lineTo(...px(x1, y)); } g.stroke(); g.restore();
    for (const c of a.ignore) { path(c); g.fillStyle = "rgba(13,15,17,.75)"; g.fill(); g.strokeStyle = editing ? "#eceff1" : "#343b42"; g.lineWidth = 1; g.stroke(); const m = c.reduce((t, p) => [t[0] + p[0] / c.length, t[1] + p[1] / c.length], [0, 0]); write("Ignored", ...px(...m), "#9aa3ab"); }
    path(a.zone); g.strokeStyle = editing ? "#eceff1" : "#3a424a"; g.lineWidth = 1.5; g.stroke();
    const [m, n] = px(x0, y1); write(feet ? "Lines are 5 ft apart" : "Lines are 1 m apart", m, n - 10, "#7f8890", "left");
  }
  // Where the cameras look, as beams from the house.
  const names = []; if (!s.sharing) for (const c of s.cameras) if (c.shot?.ray) {
    const tone = c.following && STATE[document.body.dataset.state] || "236,239,241", strong = (c.following ? .2 : .1) * (s.cameras.length > 1 && c !== s.camera ? .6 : 1);
    const [cx, cy] = c.shot.camera, [dx, dy] = c.shot.ray, far = 60, w = 0.045; g.beginPath(); g.moveTo(...px(cx, cy)); g.lineTo(...px(cx + (dx - dy * w) * far, cy + (dy + dx * w) * far)); g.lineTo(...px(cx + (dx + dy * w) * far, cy + (dy - dx * w) * far)); g.closePath();
    const f = g.createLinearGradient(0, r.height, 0, 0); f.addColorStop(0, `rgba(${tone},.03)`); f.addColorStop(.45, `rgba(${tone},${strong})`); f.addColorStop(1, `rgba(${tone},.02)`); g.fillStyle = f; g.fill();
    if (s.cameras.length > 1 && Math.abs(dy) > .05) { const y = (oy - (r.height - 36)) / scale, t = (y - cy) / dy; if (t > 0) names.push([c, px(cx + dx * t, y)[0]]); }
  }
  // What the lidar sees.
  g.fillStyle = "#5d6872"; for (const [x, y] of s.dots) { const [u, v] = px(x, y); g.fillRect(u - 1, v - 1, 2, 2); }
  if (s.walk?.path.length) { g.beginPath(); s.walk.path.forEach((p, i) => i ? g.lineTo(...px(...p)) : g.moveTo(...px(...p))); g.strokeStyle = s.walk.closed ? "rgb(70,212,138)" : "#eceff1"; g.lineWidth = 3; g.lineJoin = g.lineCap = "round"; g.stroke(); }
  s.spots.forEach(([x, y], k) => { const [u, v] = px(x, y); g.fillStyle = "#2f363d"; g.beginPath(); g.arc(u, v, 10, 0, 7); g.fill(); write(k + 1, u, v + 4, "#b4bcc3"); });
  if (s.shot?.spot) { const [u, v] = px(...s.shot.spot); g.strokeStyle = `rgba(${tone},.6)`; g.lineWidth = 1.5; g.setLineDash([3, 5]); g.beginPath(); g.arc(u, v, Math.max(s.feel[0], 0.08) * scale + 12, 0, 7); g.stroke(); g.setLineDash([]); }
  const now = new Map();
  for (const p of s.people) {
    const o = smooth.get(p.n) || [p.x, p.y], q = [o[0] + (p.x - o[0]) * 0.58, o[1] + (p.y - o[1]) * 0.58]; now.set(p.n, q);
    const [u, v] = px(...q), size = Math.max(11, 0.22 * scale), color = p.target ? tone : "120,134,146", speed = Math.hypot(p.vx, p.vy); g.globalAlpha = p.hidden ? 0.45 : 1;
    if (speed > 0.3) { g.strokeStyle = `rgba(${color},.7)`; g.lineWidth = 4; g.lineCap = "round"; g.beginPath(); g.moveTo(u, v); g.lineTo(u + p.vx * scale * 0.6, v - p.vy * scale * 0.6); g.stroke(); }
    g.fillStyle = `rgb(${color})`; g.beginPath(); g.arc(u, v, size, 0, 7); g.fill();
    if (p.target || over === p.n) { g.lineWidth = 2; g.strokeStyle = `rgba(${color},.4)`; g.beginPath(); g.arc(u, v, size + 6, 0, 7); g.stroke(); }
    if (!p.target && s.people.length > 1) write(over === p.n ? "Click to follow" : "Not followed", u, v + size + 20, "#9aa3ab");
    g.globalAlpha = 1;
  }
  names.sort((a, b) => a[1] - b[1]).forEach(([c, u], k) => { if (k) u = Math.max(u, names[k - 1][1] + 84); names[k][1] = u; if (u > 40 && u < r.width - 40) write(c.name, u, r.height - 36, c === s.camera ? "#eceff1" : "#7f8890"); });
  smooth = now; meter();
  g.fillStyle = "#fff"; for (const [x, y] of s.found) { const [u, v] = px(x, y); g.fillRect(u - 1, v - 1, 2, 2); }
  const [u, v] = px(0, 0); g.fillStyle = s.lidar?.status === "scanning" ? "#eceff1" : "#59636d"; g.beginPath(); g.arc(u, v, 8, 0, 7); g.fill(); g.fillStyle = "#0d0f11"; g.beginPath(); g.moveTo(u, v - 5); g.lineTo(u + 3.5, v + 3); g.lineTo(u - 3.5, v + 3); g.fill();
  { const [x0, x1] = box(a.zone), left = x0 > -0.3 && x1 > 0; write("Lidar", u + (left ? -14 : 14), v + 4, "#9aa3ab", left ? "right" : "left"); } write("Audience", r.width / 2, r.height - 14, "#7f8890");
  if (editing) for (const c of [a.zone, ...a.ignore]) for (const p of c) { g.fillStyle = "#eceff1"; const [m, n] = px(...p); g.beginPath(); g.arc(m, n, 6, 0, 7); g.fill(); }
}

/* ---- choosing people and editing areas ---- */
let drag = null;
$("edit").onclick = () => { editing = !editing; areas = editing ? { zone: s.zone.map(p => [...p]), ignore: s.ignore.map(c => c.map(p => [...p])) } : null; $("edit").ariaPressed = editing; $("edit").textContent = editing ? "Done" : "Edit areas"; $("editing").hidden = !editing; };
$("ignore").onclick = () => { const xs = areas.zone.map(p => p[0]), ys = areas.zone.map(p => p[1]), x = (Math.min(...xs) + Math.max(...xs)) / 2, y = (Math.min(...ys) + Math.max(...ys)) / 2; areas.ignore.push([[x - 0.8, y - 0.6], [x + 0.8, y - 0.6], [x + 0.8, y + 0.6], [x - 0.8, y + 0.6]]); saveAreas(); };
async function saveAreas() { await ask("/areas", areas); }
const spot = e => { const r = view.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
const corner = (m, n) => { for (const c of [areas.zone, ...areas.ignore]) for (let i = 0; i < c.length; i++) { const [u, v] = px(...c[i]); if (Math.hypot(u - m, v - n) < 13) return { c, i }; } };
const nearest = (m, n) => { const near = (s?.people || []).map(p => { const [u, v] = px(p.x, p.y); return [Math.hypot(u - m, v - n), p.n]; }).sort((a, b) => a[0] - b[0])[0]; return near && near[0] < 40 ? near[1] : null; };
view.onpointerdown = e => {
  const [m, n] = spot(e); view.focus();
  if (!editing) { const near = nearest(m, n); if (near !== null) ask("/person", { number: near }); return; }
  drag = corner(m, n);
  if (!drag) for (const c of [areas.zone, ...areas.ignore]) for (let i = 0; i < c.length; i++) {          // on a line: a new corner
    const [a, b] = px(...c[i]), [d, f] = px(...c[(i + 1) % c.length]), t = ((m - a) * (d - a) + (n - b) * (f - b)) / ((d - a) ** 2 + (f - b) ** 2);
    if (t > 0 && t < 1 && Math.hypot(a + t * (d - a) - m, b + t * (f - b) - n) < 8 && !drag) { c.splice(i + 1, 0, back(m, n)); drag = { c, i: i + 1 }; }
  }
  if (drag) view.setPointerCapture(e.pointerId);
};
view.onpointermove = e => { const [m, n] = spot(e); if (drag) { drag.c[drag.i] = back(m, n); return; } over = editing ? null : nearest(m, n); view.style.cursor = editing ? (corner(m, n) ? "grab" : "default") : over !== null && !s.people.find(p => p.n === over)?.target ? "pointer" : "default"; };
view.onpointerleave = () => over = null;
view.onpointerup = () => { if (drag) { drag = null; saveAreas(); } };
view.ondblclick = e => {
  if (!editing) return; const hit = corner(...spot(e)); if (!hit) return;
  if (hit.c.length > 3) hit.c.splice(hit.i, 1); else if (hit.c !== areas.zone) areas.ignore = areas.ignore.filter(c => c !== hit.c); saveAreas();
};

navigator.locks?.request("stage-follow", () => new Promise(() => {}));      // a page with a lock isn't put to sleep
const events = new EventSource(`/events?k=${key}`);
events.onmessage = e => { const first = !s; s = JSON.parse(e.data); one(); show(); about(); showPlace(); if (first) { draw(); ports(); } };
events.onerror = () => { if (left) { $("status").textContent = "The new version opens in its own window. You can close this one."; return; } $("status").textContent = "Stage Follow has stopped. Open it again."; document.body.dataset.state = "alarm"; };
