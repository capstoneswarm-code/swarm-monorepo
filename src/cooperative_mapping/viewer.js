"use strict";
const maps = document.querySelector("#maps"), details = document.querySelector("#details");
const status = document.querySelector("#status");
const colors = {swarm1: "#1687df", swarm2: "#d14f23"};
const panels = new Map(), pictures = new Map(), tracks = new Map();
let viewSignature, lastView;
const enabled = id => document.querySelector("#"+id).checked;
function transform(p, t) {
  if (!p || !t) return p;
  const c = Math.cos(t[2]), s = Math.sin(t[2]);
  const xy = [t[0] + c*p[0] - s*p[1], t[1] + s*p[0] + c*p[1]];
  return p.length === 3 ? [...xy,p[2]+t[2]] : xy;
}
async function unpack(packet) {
  const data = Uint8Array.from(atob(packet.data), x => x.charCodeAt(0));
  return new Int8Array(await new Response(new Blob([data]).stream()
    .pipeThrough(new DecompressionStream("deflate"))).arrayBuffer());
}
async function picture(packet, votePacket, cleared = []) {
  if (!packet) return null;
  const cacheKey = [packet.revision, votePacket?.revision ?? "", cleared.join(",")].join("/");
  if (pictures.has(cacheKey)) return pictures.get(cacheKey);
  const [bytes, votes] = await Promise.all([unpack(packet), votePacket ? unpack(votePacket) : null]);
  const [h, w] = packet.shape;
  if (h*w !== bytes.length) throw Error("Unexpected map size");
  const free = new Set(cleared);
  for (const i of free) if (i >= 0 && i < bytes.length) bytes[i] = 0;
  const image = document.createElement("canvas");
  image.width = w;
  image.height = h;
  const ctx = image.getContext("2d"), rgb = ctx.createImageData(w, h);
  const reports = votes ? document.createElement("canvas") : null;
  let reportsCtx, reportsRgb;
  if (reports) {
    if (h*w !== votes.length) throw Error("Unexpected obstacle report size");
    reports.width = w; reports.height = h;
    reportsCtx = reports.getContext("2d"); reportsRgb = reportsCtx.createImageData(w, h);
  }
  for (let r = 0; r < h; r++) for (let c = 0; c < w; c++) {
    const index = r*w+c, v = bytes[index], i = ((h-1-r)*w+c)*4;
    const single = !free.has(index) && (votes?.[index] === 1 || votes?.[index] === 2);
    const shade = v < 0 || single ? 125 : Math.round(249 - 244*v/100);
    rgb.data[i] = rgb.data[i+1] = rgb.data[i+2] = shade;
    rgb.data[i+3] = 255;
    if (single) {
      reportsRgb.data.set(votes[index] === 1 ? [23, 115, 195, 255] : [229, 129, 31, 255], i);
    }
  }
  ctx.putImageData(rgb, 0, 0);
  if (reports) reportsCtx.putImageData(reportsRgb, 0, 0);
  const result = {image, reports, geometry: packet.geometry, bytes};
  Object.defineProperty(result, "points", {get() {
    if (this.pointImage) return this.pointImage;
    const layer = document.createElement("canvas");
    layer.width = w; layer.height = h;
    const context = layer.getContext("2d"), pixels = context.createImageData(w,h);
    for (let r = 0; r < h; r++) for (let c = 0; c < w; c++) {
      const index = r*w+c, i = ((h-1-r)*w+c)*4;
      const occupied = !free.has(index) && (votes ? votes[index] === 3 : bytes[index] >= 65);
      pixels.data[i] = occupied ? 105 : 14;
      pixels.data[i+1] = occupied ? 209 : 25;
      pixels.data[i+2] = occupied ? 255 : 35;
      pixels.data[i+3] = 255;
    }
    context.putImageData(pixels,0,0);
    return this.pointImage = layer;
  }});
  pictures.set(cacheKey, result);
  if (pictures.size > 8) pictures.delete(pictures.keys().next().value);
  return result;
}
function panel(key, name) {
  if (panels.has(key)) return panels.get(key);
  const box = document.createElement("section"), title = document.createElement("h2");
  const canvas = document.createElement("canvas");
  canvas.setAttribute("aria-label", name);
  title.textContent = name;
  const inspector = document.createElement("a");
  inspector.textContent = "Inspect ↗";
  inspector.href = "/inspect/"+key+"/";
  inspector.target = "_blank";
  inspector.rel = "noopener";
  title.append(inspector);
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
  const pic = (enabled("raw-map") ? null : p.navigationPic) ?? p.pic;
  if (!pic) {
    ctx.fillStyle = "#aec4d6";
    ctx.font = "16px system-ui";
    ctx.fillText("Waiting for map…", 18, 30);
    return;
  }
  const {image, geometry:[res,x,y,yaw]} = pic;
  const scale = Math.min((w-24)/image.width, (h-24)/image.height)*p.zoom;
  const left = (w-image.width*scale)/2+p.dx, bottom = (h+image.height*scale)/2+p.dy;
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(enabled("points") ? pic.points : image,left,bottom-image.height*scale,image.width*scale,image.height*scale);
  if (enabled("single-reports") && pic.reports) {
    ctx.drawImage(pic.reports,left,bottom-image.height*scale,image.width*scale,image.height*scale);
  }
  function point(pose) {
    const c = Math.cos(yaw), s = Math.sin(yaw), dx = pose[0]-x, dy = pose[1]-y;
    return [left + (c*dx+s*dy)*scale/res, bottom - (-s*dx+c*dy)*scale/res];
  }
  for (const {robot, pose, goal, home, trail, radius, debug, alignment} of p.robots) {
    const project = p => point(transform(p,alignment));
    if (enabled("frontiers") && debug.frontiers) {
      const palette = {boundary:"#00b8c9", unreachable:"#727a83", filtered:"#d88913", eligible:"#13994e"};
      for (const [name,group] of Object.entries(debug.frontiers.groups)) {
        const r = name === "boundary" ? 1 : 2;
        ctx.fillStyle = palette[name];
        for (const xy of group.points) {
          const [x,y] = project(xy);
          ctx.fillRect(x-r,y-r,2*r,2*r);
        }
      }
    }
    if (enabled("scan")) {
      ctx.fillStyle = robot === "swarm1" ? "#00c7bd" : "#ffba6a";
      for (const xy of debug.scan ?? []) {
        const [x,y] = project(xy);
        ctx.fillRect(x-1,y-1,2,2);
      }
    }
    if (enabled("nav") && debug.navigation?.points?.length) {
      ctx.strokeStyle = robot === "swarm1" ? "#aa4fdf" : "#d14f23";
      ctx.fillStyle = ctx.strokeStyle;
      ctx.lineWidth = 2;
      ctx.beginPath();
      const points = debug.navigation.points.map(project);
      points.forEach(([x,y],i) => i ? ctx.lineTo(x,y) : ctx.moveTo(x,y));
      ctx.stroke();
      let previous;
      for (const [x,y] of points) {
        if (previous && Math.hypot(x-previous[0],y-previous[1]) < Math.max(9,0.25*scale/res)) continue;
        ctx.beginPath();ctx.arc(x,y,2.5,0,2*Math.PI);ctx.fill();
        previous = [x,y];
      }
    }
    const color = colors[robot];
    if (enabled("clearance") && home && debug.navigation_map?.home_radius) {
      const [hx,hy] = point(home);
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.setLineDash([4,3]);
      ctx.beginPath();
      ctx.arc(hx,hy,debug.navigation_map.home_radius*scale/res,0,2*Math.PI);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.font = "bold 12px system-ui";
      ctx.strokeStyle = "#111";
      ctx.fillStyle = "#fff";
      ctx.strokeText(robot+" home",hx+6,hy-8);
      ctx.fillText(robot+" home",hx+6,hy-8);
    }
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
    if (enabled("clearance")) {
      for (const [key,stroke,dash] of [["local","#d4ad00",[3,3]],["global","#da42b3",[8,4]]]) {
        const value = debug.clearance?.[key]?.radius;
        if (!Number.isFinite(value) || value <= 0) continue;
        ctx.setLineDash(dash);
        ctx.strokeStyle = stroke;
        ctx.beginPath();ctx.arc(px,py,value*scale/res,0,2*Math.PI);ctx.stroke();
      }
      ctx.setLineDash([]);
    }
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
  return {robot:robot.robot, radius:robot.radius ?? 0.14, alignment, debug:online ? (robot.debug ?? {}) : {},
          pose: online ? transform(robot.pose,alignment) : null,
          goal: online ? transform(robot.intent?.goal,alignment) : null,
          home: online ? transform(robot.home,alignment) : null,
          trail: track(online ? robot : {...robot,pose:null}).map(p => transform(p,alignment))};
}
async function render(data) {
  lastView = data;
  const {shared, local, remote, grids} = data;
  document.querySelector("#archive").hidden = !data.has_archive;
  const diag = data.registration ?? {};
  const checks = [];
  if (diag.feature_input) checks.push(diag.feature_input);
  if (Number.isFinite(diag.matches)) checks.push(diag.matches+" mutual matches"+(diag.min_matches ? " / "+diag.min_matches+" minimum" : ""));
  if (Number.isFinite(diag.inliers)) checks.push(diag.inliers+" rigid-fit inliers"+(diag.min_inliers ? " / "+diag.min_inliers+" minimum" : ""));
  if (Number.isFinite(diag.overlap_fraction)) checks.push((100*diag.overlap_fraction).toFixed(1)+"% known overlap"+(diag.min_overlap ? " / "+Math.round(100*diag.min_overlap)+"% minimum" : ""));
  if (Number.isFinite(diag.wall_agreement)) checks.push((100*diag.wall_agreement).toFixed(1)+"% wall agreement"+(diag.min_wall_agreement ? " / "+Math.round(100*diag.min_wall_agreement)+"% minimum" : ""));
  document.querySelector("#registration").textContent = [diag.reason, ...checks].filter(Boolean).join(" · ");
  const signature = [Boolean(shared),Boolean(data.archived),local.run_id,remote.run_id].join("/");
  if (signature !== viewSignature) {
    viewSignature = signature;
    maps.replaceChildren();
    panels.clear();
  }
  status.textContent = data.mode;
  if (shared && data.votes) {
    status.textContent += ` · obstacle reports: both = dark, ${local.robot} only = blue, ${remote.robot} only = orange`;
  }
  maps.classList.toggle("shared", Boolean(shared));
  const items = shared ? [["shared",data.archived ? "Last shared map · offline" : "Shared map",[displayRobot(local),displayRobot(remote,shared)]]]
    : [local,remote].sort((a,b) => a.robot.localeCompare(b.robot))
      .map(r => [r.robot,r.robot+" · local map",[displayRobot(r)]]);
  for (const [key,label,robots] of items) {
    const p = panel(key,label);
    const packet = grids[key], votes = key === "shared" ? data.votes : null;
    const owner = key === remote.robot ? remote : local;
    const overlay = owner.debug?.navigation_overlay;
    p.pic = await picture(packet, votes);
    p.navigationPic = !data.archived && !enabled("raw-map") && overlay?.key === key
      && overlay.revision === packet?.revision ? await picture(packet, votes, overlay.cells) : null;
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
                   : r.intent?.kind === "yield" ? "pulling aside for peer"
                   : r.intent?.kind === "rescan" ? "mapping from a new viewpoint"
                   : r.intent?.goal ? "frontier reserved" : "no active goal"));
    if (r.online !== false && r.debug) {
      const debug = r.debug;
      const extra = document.createElement("p");
      const counts = debug.frontiers?.groups;
      const footprints = Object.entries(debug.clearance ?? {})
        .map(([kind,v])=>kind+" R "+v.radius.toFixed(3)+" m");
      const notes = [debug.status, ...footprints];
      const mapCheck = debug.navigation_map;
      if (mapCheck?.home_radius) {
        notes.push(`Home R ${mapCheck.home_radius.toFixed(3)} m: raw ${mapCheck.home_raw}, static ${mapCheck.home_static}, live cost ${mapCheck.home_live ?? "unavailable"}`);
      } else if (mapCheck) {
        notes.push("Home pose not received yet");
      }
      if (mapCheck?.body_live != null) {
        notes.push(`Cost under robot: ${mapCheck.body_live}`);
      }
      if (mapCheck?.body_cleared) {
        notes.push(`${mapCheck.body_cleared} old peer marks under the body ignored for navigation`);
      }
      if (enabled("frontiers") && counts) notes.push(counts.eligible.count+" eligible, "+counts.filtered.count+" reserved/filtered, "+counts.unreachable.count+" unreachable");
      if (debug.collision?.zone && debug.collision.action !== 0) notes.push("Collision Monitor: "+debug.collision.zone);
      if (debug.mapping_peer_returns) notes.push(`Mapping filter: ${debug.mapping_peer_returns} returns inside peer clearance`);
      if (debug.mapping_dynamic_returns) notes.push(`Live obstacles: ${debug.mapping_dynamic_returns} returns kept out of SLAM`);
      if (debug.lidar_short_returns) notes.push(`A1M8: ${debug.lidar_short_returns} returns below 0.15 m discarded`);
      const body = debug.body_scan;
      if (body) {
        notes.push(`BodyStop scan: ${body.inside} returns inside ${body.radius_m.toFixed(3)} m`);
      }
      const recent = debug.body_scan_recent_hit;
      const hit = (body?.inside ? body : recent)?.points?.[0];
      if (hit) {
        const label = body?.inside ? "Nearest return" : "Recent near return";
        notes.push(`${label}: x ${hit.x_m.toFixed(3)} m, y ${hit.y_m.toFixed(3)} m (base_link)`);
      }
      extra.textContent = notes.filter(Boolean).join(" · ");
      info.append(extra);
      if (enabled("motion")) {
        const table = document.createElement("table");
        const row = document.createElement("tr");
        for (const title of ["Motion stage","m/s","rad/s"]) {
          const cell=document.createElement("th");cell.textContent=title;row.append(cell);
        }
        table.append(row);
        for (const name of ["Nav2","Smoothed","After collision check","To wheel bridge","Wheel odometry","EKF odometry","IMU gyro"]) {
          const row=document.createElement("tr");
          const values=debug.motion?.[name];
          for (const value of [name, ...(values ? values.map(x=>x===null?"—":x.toFixed(3)) : ["—","—"])]) {
            const cell=document.createElement("td");cell.textContent=value;row.append(cell);
          }
          table.append(row);
        }
        info.append(table);
        if (debug.wheels) {
          const wheels = document.createElement("p");
          const lr = values => values ? values.map(x=>x.toFixed(3)).join(" / ") : "—";
          wheels.textContent = "L/R wheel speeds (m/s) · sent "+lr(debug.wheels.target)
            +" · encoder "+lr(debug.wheels.measured);
          info.append(wheels);
        }
      }
    }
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
    if (lastView?.shared && !lastView.archived) {
      await render({...lastView, archived:true,
        local:{...lastView.local,online:false},
        remote:{...lastView.remote,online:false},
        mode:"Viewer offline · showing last shared map"}).catch(()=>{});
    }
    status.textContent = lastView?.shared
      ? "Viewer offline · showing last shared map"
      : "Viewer connection interrupted · displayed map may be stale";
  } finally {
    setTimeout(poll,550);
  }
}
document.querySelector("#fit").addEventListener("click", () => {
  for(const p of panels.values()){ p.zoom=1; p.dx=p.dy=0; draw(p); }
});
for (const id of ["points","scan","nav","frontiers","clearance","motion","single-reports","raw-map"]) {
  document.querySelector("#"+id).addEventListener("change", () => {
    for(const p of panels.values()) draw(p);
    if(lastView && (id==="motion" || id==="frontiers" || id==="raw-map")) render(lastView).catch(()=>{});
  });
}
window.addEventListener("resize", () => {for(const p of panels.values()) draw(p);});
poll();
