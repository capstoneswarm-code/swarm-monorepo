"use strict";
const el = (id) => document.getElementById(id);
let reference, observed, preview, result, marks, savingObservation;
let refPoints = [],
    obsPoints = [];
let selectedIndex = -1;
let alignmentConfirmed = false;
let filterTimer;
let comparisonVersion = 0;
const cursor = new Map();
const areaFormat = new Intl.NumberFormat(undefined, { maximumFractionDigits: 1 });
const ink = {
    free: [247, 249, 249],
    wall: [29, 48, 64],
    unknown: [174, 186, 193],
    reference: [16, 119, 111],
    observed: [182, 85, 34],
    added: [212, 71, 49],
    removed: [36, 114, 190],
};

async function api(path, data, upload = false) {
    const options =
        data === undefined
            ? {}
            : {
                  method: "POST",
                  headers: { "Content-Type": upload ? "application/zip" : "application/json" },
                  body: upload ? data : JSON.stringify(data),
              };
    const response = await fetch("/api/" + path, options);
    const value = await response.json();
    if (!response.ok) throw Error(value.error || "Request failed.");
    return value;
}

async function work(task) {
    el("workspace").disabled = true;
    el("message").hidden = true;
    try {
        await task();
    } catch (error) {
        el("message").textContent = error.message;
        el("message").hidden = false;
    } finally {
        el("workspace").disabled = false;
    }
}

function decode(value) {
    const bytes = Int8Array.from(atob(value.grid_b64), (ch) => ch.charCodeAt(0));
    return { meta: value, bytes };
}
function gridInfo(grid) {
    const m = grid.meta;
    return (
        m.width + " × " + m.height + " cells · " + +(m.resolution * 100).toFixed(3) + " cm per cell"
    );
}
function clearResults() {
    result = null;
    marks = null;
    selectedIndex = -1;
    el("markers").replaceChildren();
    el("change-outline").hidden = true;
    el("results").hidden = true;
    el("changes").replaceChildren();
}
function clearPreview() {
    alignmentConfirmed = false;
    comparisonVersion++;
    clearTimeout(filterTimer);
    preview = null;
    clearResults();
    el("review").hidden = true;
    el("compare").disabled = true;
}

function draw(id, grid, overlay = null) {
    const canvas = el(id);
    canvas.hidden = !grid;
    if (!grid) return;
    const { width, height } = grid.meta;
    canvas.width = width;
    canvas.height = height;
    canvas.style.setProperty("--ratio", String(width / height));
    const ctx = canvas.getContext("2d"),
        pixels = ctx.createImageData(width, height);
    for (let row = 0; row < height; row++) {
        for (let col = 0; col < width; col++) {
            const i = row * width + col,
                cell = grid.bytes[i];
            let color = cell < 0 ? ink.unknown : cell === 100 ? ink.wall : ink.free;
            if (overlay) {
                const obs = overlay.bytes[i];
                if (id === "change-map") {
                    if (marks[i] === 1) color = ink.added;
                    else if (marks[i] === 2) color = ink.removed;
                    else if (cell < 0 || obs < 0) color = ink.unknown;
                    else color = obs === 100 ? ink.wall : ink.free;
                } else if (cell === 100 && obs === 100) color = ink.wall;
                else if (cell === 100) color = ink.reference;
                else if (obs === 100) color = ink.observed;
                else if (cell < 0 || obs < 0) color = ink.unknown;
            }
            const dst = 4 * ((height - 1 - row) * width + col);
            pixels.data[dst] = color[0];
            pixels.data[dst + 1] = color[1];
            pixels.data[dst + 2] = color[2];
            pixels.data[dst + 3] = 255;
        }
    }
    ctx.putImageData(pixels, 0, 0);
    const isReference = id === "ref-map";
    if (isReference || id === "obs-map") {
        const size = Math.max(2, Math.min(width, height) * 0.019);
        const points = isReference ? refPoints : obsPoints;
        points.forEach(([x, y], i) => {
            ctx.fillStyle = "#134a79";
            ctx.strokeStyle = "white";
            ctx.lineWidth = size / 4;
            ctx.beginPath();
            ctx.arc(x, height - y, size, 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();
            ctx.font = "bold " + size * 1.65 + "px system-ui";
            ctx.textAlign = "center";
            ctx.textBaseline = "middle";
            ctx.fillStyle = "white";
            ctx.fillText(String(i + 1), x, height - y);
        });
        if (canvas.matches(":focus-visible") && cursor.has(id)) {
            const [x, y] = cursor.get(id);
            ctx.strokeStyle = "#b65522";
            ctx.lineWidth = Math.max(1, size / 3);
            ctx.strokeRect(x - size, height - y - size, 2 * size, 2 * size);
        }
    }
}
function showInputs() {
    for (const [role, grid] of [
        ["ref", reference],
        ["obs", observed],
    ]) {
        draw(role + "-map", grid);
        el(role + "-empty").hidden = !!grid;
        el(role + "-meta").textContent = grid
            ? gridInfo(grid)
            : role === "ref"
              ? "No reference selected"
              : "No observation loaded";
        const canvas = el(role + "-map");
        const pick = !!(reference && observed && el("method").value === "corners");
        canvas.classList.toggle("pick", pick);
        canvas.tabIndex = pick ? 0 : -1;
    }
    el("reuse").disabled = !observed;
    el("method").disabled = !(reference && observed);
}
function world(grid, [col, row]) {
    const m = grid.meta,
        c = Math.cos(m.yaw),
        s = Math.sin(m.yaw);
    return [m.ox + (c * col - s * row) * m.resolution, m.oy + (s * col + c * row) * m.resolution];
}
function pairBody() {
    return { reference: Number(el("reference").value), observed: observed.meta };
}
async function alignment() {
    clearPreview();
    const mode = el("method").value,
        note = el("alignment-note");
    el("reset").hidden = mode !== "corners" || !reference || !observed;
    showInputs();
    if (!reference || !observed) {
        note.textContent = "Load both maps to review their alignment.";
        return;
    }
    const body = { ...pairBody(), mode };
    if (mode === "corners") {
        if (refPoints.length < 2 || obsPoints.length < 2) {
            note.textContent =
                "Pick two distinct wall corners on each map in the same order. Reference " +
                refPoints.length +
                "/2 · Observed " +
                obsPoints.length +
                "/2.";
            return;
        }
        body.ref_points = refPoints.map((p) => world(reference, p));
        body.obs_points = obsPoints.map((p) => world(observed, p));
    }
    note.textContent = "Aligning maps…";
    let response;
    try {
        response = await api("preview", body);
    } catch (error) {
        note.textContent = "Alignment needs review.";
        throw error;
    }
    if (!response.aligned) {
        el("method").value = "corners";
        await alignment();
        note.textContent = "No reliable automatic fit. " + note.textContent;
        return;
    }
    preview = response;
    preview.alignedGrid = decode(response.grid);
    draw("overlay", reference, preview.alignedGrid);
    el("review").hidden = false;
    if (!response.known) {
        note.textContent = "No known cells overlap. Match wall corners or change the reference.";
        return;
    }
    const prefix = {
        auto: "Automatic fit proposed.",
        corners: "Corner fit ready.",
        common: "Using the maps’ original coordinates.",
    };
    note.textContent =
        prefix[mode] +
        " Check that the walls overlap before comparing. " +
        (response.coverage * 100).toFixed(1) +
        "% of the reference grid is known in both maps.";
    el("compare").disabled = false;
}
function resetPicks() {
    refPoints = [];
    obsPoints = [];
    cursor.clear();
}
async function changedMaps() {
    resetPicks();
    el("method").value = "auto";
    await alignment();
}
async function refreshLibrary(selected) {
    const options = await api("references");
    const select = el("reference");
    select.replaceChildren(new Option("Choose a reference", ""));
    for (const r of options) select.add(new Option(r.name, String(r.id)));
    select.value = String(selected || "");
    reference = select.value ? decode(await api("references/" + select.value)) : null;
}
function remember(value) {
    try {
        localStorage.setItem("swarm.reference", value);
    } catch {
        /* Library is stored on disk. */
    }
}
el("reference").onchange = () =>
    work(async () => {
        reference = null;
        clearPreview();
        showInputs();
        const id = el("reference").value;
        if (id) reference = decode(await api("references/" + id));
        remember(id);
        await changedMaps();
    });
async function importFile(file) {
    if (!file || file.size > 32 * 1024 * 1024)
        throw Error("Choose a robot export ZIP up to 32 MiB.");
    return decode(await api("upload", file, true));
}
el("upload").onchange = () =>
    work(async () => {
        observed = null;
        await changedMaps();
        if (el("upload").files.length) observed = await importFile(el("upload").files[0]);
        await changedMaps();
    });
async function importReference(files) {
    if (files.length === 1 && /\.zip$/i.test(files[0].name)) return importFile(files[0]);
    const yaml = Array.from(files).find((f) => /\.ya?ml$/i.test(f.name));
    const image = Array.from(files).find((f) => /\.(pgm|png)$/i.test(f.name));
    if (files.length !== 2 || !yaml || !image)
        throw Error("Select one robot ZIP, or both the map YAML and its PGM/PNG image.");
    if (yaml.size > 65536 || image.size > 20 * 1024 * 1024)
        throw Error("Choose a map YAML under 64 KiB and image under 20 MiB.");
    const data = await new Promise((resolve, reject) => {
        const reader = new FileReader();
        reader.onload = () => resolve(reader.result.split(",")[1]);
        reader.onerror = () => reject(Error("Could not read the map image."));
        reader.readAsDataURL(image);
    });
    return decode(
        await api("reference-files", {
            yaml: await yaml.text(),
            image_name: image.name,
            image: data,
        }),
    );
}
function saveDialog(reuse) {
    savingObservation = reuse;
    el("save-form").reset();
    el("file-row").hidden = reuse;
    el("baseline-file").required = !reuse;
    el("save-error").textContent = "";
    el("save-source").textContent = reuse ? el("upload").files[0].name : "";
    if (reuse) el("name").value = el("upload").files[0].name.replace(/\.zip$/i, "");
    el("save-dialog").showModal();
}
el("add").onclick = () => saveDialog(false);
el("reuse").onclick = () => saveDialog(true);
el("cancel").onclick = () => el("save-dialog").close();
el("save-dialog").oncancel = (event) => {
    if (el("save").disabled) event.preventDefault();
};
el("save-form").onsubmit = async (event) => {
    event.preventDefault();
    const name = el("name").value.trim();
    for (const field of el("save-form").elements) field.disabled = true;
    try {
        const grid = savingObservation
            ? observed
            : await importReference(el("baseline-file").files);
        const saved = await api("save", { name, grid: grid.meta });
        el("save-dialog").close();
        await work(async () => {
            await refreshLibrary(saved.id);
            remember(saved.id);
            await changedMaps();
        });
    } catch (error) {
        el("save-error").textContent = error.message;
    } finally {
        for (const field of el("save-form").elements) field.disabled = false;
    }
};
el("method").onchange = () =>
    work(async () => {
        resetPicks();
        await alignment();
    });
el("reset").onclick = () =>
    work(async () => {
        resetPicks();
        await alignment();
    });
function pick(id, point) {
    if (el("workspace").disabled || el("method").value !== "corners" || !observed || !reference)
        return;
    const points = id === "ref-map" ? refPoints : obsPoints;
    if (points.length >= 2) return;
    points.push(point);
    work(alignment);
}
for (const id of ["ref-map", "obs-map"]) {
    const canvas = el(id);
    canvas.onclick = (event) => {
        const r = canvas.getBoundingClientRect();
        pick(id, [
            ((event.clientX - r.left) / r.width) * canvas.width,
            ((r.bottom - event.clientY) / r.height) * canvas.height,
        ]);
    };
    canvas.onkeydown = (event) => {
        const p = cursor.get(id) || [canvas.width / 2, canvas.height / 2];
        if (event.key === "Enter" || event.key === " ") {
            event.preventDefault();
            pick(id, p.slice());
            return;
        }
        const delta = {
            ArrowLeft: [-1, 0],
            ArrowRight: [1, 0],
            ArrowDown: [0, -1],
            ArrowUp: [0, 1],
        }[event.key];
        if (!delta) return;
        event.preventDefault();
        const step = event.shiftKey ? 10 : 1;
        cursor.set(id, [
            Math.max(0.5, Math.min(canvas.width - 0.5, p[0] + delta[0] * step)),
            Math.max(0.5, Math.min(canvas.height - 0.5, p[1] + delta[1] * step)),
        ]);
        draw(id, id === "ref-map" ? reference : observed);
    };
}
function selectChange(index, revealCard = false) {
    const cards = el("changes").children;
    if (selectedIndex >= 0) cards[selectedIndex].setAttribute("aria-pressed", "false");
    selectedIndex = index;
    const card = cards[index];
    card.setAttribute("aria-pressed", "true");
    const { width, height } = reference.meta;
    const [left, bottom, right, top] = result.changes[index].bounds_cells;
    const outline = el("change-outline");
    Object.assign(outline.style, {
        left: (100 * left) / width + "%",
        top: 100 - (100 * top) / height + "%",
        width: (100 * (right - left)) / width + "%",
        height: (100 * (top - bottom)) / height + "%",
    });
    outline.hidden = false;
    placeMarkers();
    if (revealCard) {
        const list = el("changes");
        const offset = card.getBoundingClientRect().top - list.getBoundingClientRect().top;
        if (offset < 0) list.scrollTop += offset;
        else if (offset + card.offsetHeight > list.clientHeight)
            list.scrollTop += offset + card.offsetHeight - list.clientHeight;
    }
}

function placeMarkers() {
    if (!result || selectedIndex < 0 || el("results").hidden) return;
    const layer = el("markers");
    layer.hidden = !el("show-markers").checked;
    if (layer.hidden) return;
    const { width, height } = layer.getBoundingClientRect();
    if (!width || !height) return;
    const grid = reference.meta;
    const visible = [];
    const radius = Math.min(14, width / 2, height / 2);
    // Place the selected alert first, then the largest alerts that fit at this screen size.
    const pins = Array.from(layer.children);
    const selected = pins[selectedIndex];
    for (const pin of [selected, ...pins.filter((p) => p !== selected)]) {
        const index = Number(pin.value);
        pin.setAttribute("aria-pressed", String(index === selectedIndex));
        if (visible.length >= 12) {
            pin.hidden = true;
            continue;
        }
        const [left, bottom, right, top] = result.changes[index].bounds_cells;
        const centerX = ((left + right) / (2 * grid.width)) * width;
        const centerY = (1 - (bottom + top) / (2 * grid.height)) * height;
        const x = Math.max(radius, Math.min(width - radius, centerX));
        const y = Math.max(radius, Math.min(height - radius, centerY));
        pin.hidden = visible.some(([px, py]) => Math.hypot(px - x, py - y) < 32);
        if (!pin.hidden) {
            visible.push([x, y]);
            pin.style.left = x + "px";
            pin.style.top = y + "px";
        }
    }
}
new ResizeObserver(placeMarkers).observe(el("change-surface"));
el("show-markers").onchange = placeMarkers;

function showResults() {
    const { changes, total, added, removed, coverage, min_cells } = result;
    el("alert-total").textContent = total;
    el("added-count").textContent = added;
    el("removed-count").textContent = removed;
    el("coverage").textContent = (coverage * 100).toFixed(1) + "%";
    const limit = total > changes.length ? `Showing the largest ${changes.length} of ${total}. ` : "";
    el("result-note").textContent = total
        ? limit + `Minimum change area: ${min_cells} reference ${min_cells === 1 ? "cell" : "cells"}.`
        : "No changes meet the current thresholds.";
    el("show-markers").disabled = !changes.length;
    el("change-surface").style.setProperty("--ratio", reference.meta.width / reference.meta.height);
    draw("change-map", reference, preview.alignedGrid);
    for (const [i, c] of changes.entries()) {
        const label = c.kind === "added" ? "Added region" : "Removed region";
        const card = document.createElement("button");
        card.type = "button";
        card.className = "change " + c.kind;
        card.setAttribute("aria-pressed", "false");
        const title = document.createElement("strong");
        title.textContent = `#${i + 1}  ${label}`;
        const area = document.createElement("span");
        area.textContent = areaFormat.format(c.area_m2 * 10000) + " cm²";
        const position = document.createElement("small");
        position.textContent = `(${c.centroid_m.map((v) => v.toFixed(2)).join(", ")}) m`;
        card.append(title, area, position);
        card.onclick = () => selectChange(i);
        el("changes").append(card);

        const pin = document.createElement("button");
        pin.type = "button";
        pin.className = "change-pin " + c.kind;
        pin.value = String(i);
        pin.textContent = String(i + 1);
        pin.setAttribute("aria-label", `Locate alert ${i + 1}, ${label.toLowerCase()}`);
        pin.onclick = () => selectChange(i, true);
        el("markers").append(pin);
    }
    el("changes").scrollTop = 0;
    el("results").hidden = false;
    if (changes.length) selectChange(0);
}
async function refreshComparison(version, scroll = false) {
    try {
        const next = await api("compare", {
            ...pairBody(),
            transform: preview.transform,
            min_area_cm2: el("area").valueAsNumber,
            tolerance_cm: el("tolerance").valueAsNumber,
        });
        if (version !== comparisonVersion) return;
        clearResults();
        result = next;
        marks = Uint8Array.from(atob(next.mask), (ch) => ch.charCodeAt(0));
        showResults();
        if (scroll) el("area").closest(".actions").scrollIntoView({ block: "start", behavior: "smooth" });
    } catch (error) {
        if (version !== comparisonVersion) return;
        clearResults();
        el("message").textContent = error.message;
        el("message").hidden = false;
    }
}

function filtersChanged() {
    clearTimeout(filterTimer);
    const version = ++comparisonVersion;
    if (!alignmentConfirmed) return;
    el("message").hidden = true;
    if (!el("area").validity.valid || !el("tolerance").validity.valid) {
        clearResults();
        return;
    }
    el("result-note").textContent = "Updating alerts…";
    filterTimer = setTimeout(() => refreshComparison(version), 200);
}
el("area").oninput = filtersChanged;
el("tolerance").oninput = () => {
    const value = el("tolerance").valueAsNumber;
    if (Number.isFinite(value) && value >= 0) {
        el("tolerance-slider").max = Math.max(30, Math.ceil(value));
        el("tolerance-slider").value = value;
    }
    filtersChanged();
};
el("tolerance-slider").oninput = () => {
    el("tolerance").value = el("tolerance-slider").value;
    filtersChanged();
};
el("compare").onclick = () => {
    if (!preview || !el("area").reportValidity() || !el("tolerance").reportValidity()) return;
    clearTimeout(filterTimer);
    alignmentConfirmed = true;
    work(() => refreshComparison(++comparisonVersion, true));
};
work(async () => {
    let selected;
    try {
        selected = localStorage.getItem("swarm.reference");
    } catch {
        /* Optional preference. */
    }
    await refreshLibrary(selected);
    await changedMaps();
});
