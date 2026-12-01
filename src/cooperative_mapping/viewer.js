"use strict";
const maps = document.querySelector("#maps"), details = document.querySelector("#details");
const status = document.querySelector("#status");
const colors = {swarm1: "#1687df", swarm2: "#d14f23"};
const panels = new Map(), pictures = new Map(), tracks = new Map();
let viewSignature;
function transform(p, t) {
  if (!p || !t) return p;
  const c = Math.cos(t[2]), s = Math.sin(t[2]);
  return [t[0] + c*p[0] - s*p[1], t[1] + s*p[0] + c*p[1], p[2] + t[2]];
}
async function picture(packet) {
  if (!packet) return null;
  if (pictures.has(packet.revision)) return pictures.get(packet.revision);
  const data = Uint8Array.from(atob(packet.data), x => x.charCodeAt(0));
  const bytes = new Int8Array(await new Response(new Blob([data]).stream()
    .pipeThrough(new DecompressionStream("deflate"))).arrayBuffer());
  const [h, w] = packet.shape;
  if (h*w !== bytes.length) throw Error("Unexpected map size");
  const image = document.createElement("canvas");
  image.width = w;
  image.height = h;
  const ctx = image.getContext("2d"), rgb = ctx.createImageData(w, h);
  for (let r = 0; r < h; r++) for (let c = 0; c < w; c++) {
    const v = bytes[r*w+c], i = ((h-1-r)*w+c)*4;
    const shade = v < 0 ? 125 : Math.round(249 - 244*v/100);
    rgb.data[i] = rgb.data[i+1] = rgb.data[i+2] = shade;
    rgb.data[i+3] = 255;
  }
  ctx.putImageData(rgb, 0, 0);
  const result = {image, geometry: packet.geometry};
  pictures.set(packet.revision, result);
  if (pictures.size > 8) pictures.delete(pictures.keys().next().value);
  return result;
}
function panel(key, name) {
  if (panels.has(key)) return panels.get(key);
  const box = document.createElement("section"), title = document.createElement("h2");
  const canvas = document.createElement("canvas");
  canvas.setAttribute("aria-label", name);
  title.textContent = name;
  box.append(title, canvas);
  maps.append(box);
  const p = {canvas, zoom: 1, dx: 0, dy: 0, pic: null};
  panels.set(key, p);
  canvas.addEventListener("wheel", e => {
    e.preventDefault();
    const old = p.zoom;
    p.zoom = Math.max(0.5, Math.min(20, p.zoom*Math.exp(-e.deltaY*0.002)));
    p.dx = e.offsetX - canvas.clientWidth/2 - (e.offsetX-canvas.clientWidth/2-p.dx)*p.zoom/old;
    p.dy = e.offsetY - canvas.clientHeight/2 - (e.offsetY-canvas.clientHeight/2-p.dy)*p.zoom/old;
    draw(p);
  }, {passive:false});
  canvas.addEventListener("pointerdown", e => canvas.setPointerCapture(e.pointerId));
  canvas.addEventListener("pointermove", e => {
    if (!canvas.hasPointerCapture(e.pointerId)) return;
    p.dx += e.movementX;
    p.dy += e.movementY;
    draw(p);
  });
  return p;
}
function draw(p) {
  const canvas = p.canvas, w = canvas.clientWidth, h = canvas.clientHeight;
  const ratio = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.round(w*ratio));
  canvas.height = Math.max(1, Math.round(h*ratio));
  const ctx = canvas.getContext("2d");
  ctx.scale(ratio, ratio);
  if (!p.pic) {
    ctx.fillStyle = "#aec4d6";
    ctx.font = "16px system-ui";
    ctx.fillText("Waiting for map…", 18, 30);
    return;
  }
  const {image, geometry:[res,x,y,yaw]} = p.pic;
  const scale = Math.min((w-24)/image.width, (h-24)/image.height)*p.zoom;
  const left = (w-image.width*scale)/2+p.dx, bottom = (h+image.height*scale)/2+p.dy;
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(image,left,bottom-image.height*scale,image.width*scale,image.height*scale);
  function point(pose) {
    const c = Math.cos(yaw), s = Math.sin(yaw), dx = pose[0]-x, dy = pose[1]-y;
    return [left + (c*dx+s*dy)*scale/res, bottom - (-s*dx+c*dy)*scale/res];
  }
  for (const {robot, pose, goal, trail, radius} of p.robots) {
    const color = colors[robot];
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    trail.forEach((sample, i) => i ? ctx.lineTo(...point(sample)) : ctx.moveTo(...point(sample)));
    ctx.stroke();
    if (goal) {
      const [gx, gy] = point(goal);
      ctx.beginPath();
      ctx.moveTo(gx-6,gy-6); ctx.lineTo(gx+6,gy+6);
      ctx.moveTo(gx-6,gy+6); ctx.lineTo(gx+6,gy-6);
      ctx.stroke();
    }
    if (!pose) continue;
    const [px, py] = point(pose), r = Math.max(5, radius*scale/res);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(px,py,r,0,2*Math.PI);
    ctx.fill();
    ctx.strokeStyle = "#06101a";
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(px,py);
    ctx.lineTo(px+Math.cos(pose[2]-yaw)*r*1.55,py-Math.sin(pose[2]-yaw)*r*1.55);
    ctx.stroke();
    ctx.font = "bold 14px system-ui";
    ctx.fillStyle = "#fff";
    ctx.strokeText(robot,px+r+4,py-5);
    ctx.fillText(robot,px+r+4,py-5);
  }
}
function track(robot) {
  if (!robot.run_id) return [];
  const previous = tracks.get(robot.robot);
  const trail = previous?.run === robot.run_id ? previous.trail : [];
  const last = trail.at(-1), p = robot.pose;
  if (p && (!last || Math.hypot(p[0]-last[0],p[1]-last[1]) >= 0.045)) {
    trail.push(p);
    if (trail.length > 1000) trail.shift();
  }
  tracks.set(robot.robot, {run: robot.run_id, trail});
  return trail;
}
function displayRobot(robot, alignment) {
  const online = robot.online !== false;
  return {robot:robot.robot, radius:robot.radius ?? 0.14,
          pose: online ? transform(robot.pose,alignment) : null,
          goal: online ? transform(robot.intent?.goal,alignment) : null,
          trail: track(online ? robot : {...robot,pose:null}).map(p => transform(p,alignment))};
}
async function render(data) {
  const {shared, local, remote, grids} = data;
  const signature = [Boolean(shared),local.run_id,remote.run_id].join("/");
  if (signature !== viewSignature) {
    viewSignature = signature;
    maps.replaceChildren();
    panels.clear();
  }
  status.textContent = data.mode;
  maps.classList.toggle("shared", Boolean(shared));
  const items = shared ? [["shared","Shared map",[displayRobot(local),displayRobot(remote,shared)]]]
    : [local,remote].sort((a,b) => a.robot.localeCompare(b.robot))
      .map(r => [r.robot,r.robot+" · local map",[displayRobot(r)]]);
  for (const [key,label,robots] of items) {
    const p = panel(key,label);
    p.pic = await picture(grids[key]);
    p.robots = robots;
    draw(p);
  }
  details.replaceChildren();
  for (const r of [local,remote].sort((a,b) => a.robot.localeCompare(b.robot))) {
    const info = document.createElement("div");
    info.className = "robot";
    info.style.borderLeft = "5px solid "+colors[r.robot];
    info.textContent = r.robot + " · " + (r.online === false ? "offline / last map"
      : r.guard || (r.intent?.kind === "home" ? "returning home"
                   : r.intent?.goal ? "frontier reserved" : "no active goal"));
    details.append(info);
  }
}
async function poll() {
  try {
    const response = await fetch("/view",{cache:"no-store",signal:AbortSignal.timeout(3000)});
    if (!response.ok) throw Error(response.status);
    const latest = await response.json();
    await render(latest);
  } catch {
    status.textContent = "Viewer connection interrupted · displayed map may be stale";
  } finally {
    setTimeout(poll,550);
  }
}
document.querySelector("#fit").addEventListener("click", () => {
  for(const p of panels.values()){ p.zoom=1; p.dx=p.dy=0; draw(p); }
});
window.addEventListener("resize", () => {for(const p of panels.values()) draw(p);});
poll();
