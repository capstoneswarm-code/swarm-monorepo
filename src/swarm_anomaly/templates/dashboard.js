"use strict";
const el = (id) => document.getElementById(id);
let reference, observed, preview, result, marks, selectedChange, savingObservation;
let refPoints = [],
    obsPoints = [];
const cursor = new Map();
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
    selectedChange = null;
    el("results").hidden = true;
    el("changes").replaceChildren();
}
function clearPreview() {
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
    if (id === "change-map" && selectedChange) {
        const [x0, y0, x1, y1] = selectedChange.bounds_cells;
        ctx.strokeStyle = "#142535";
        ctx.lineWidth = Math.max(1, width / 300);
        ctx.strokeRect(x0 - 1, height - y1 - 1, x1 - x0 + 2, y1 - y0 + 2);
    }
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
el("area").oninput = clearResults;
el("tolerance").oninput = clearResults;
el("compare").onclick = () =>
    work(async () => {
        clearResults();
        if (!preview || !el("area").reportValidity() || !el("tolerance").reportValidity()) return;
        result = await api("compare", {
            ...pairBody(),
            transform: preview.transform,
            min_area_cm2: el("area").valueAsNumber,
            tolerance_cm: el("tolerance").valueAsNumber,
        });
        marks = Uint8Array.from(atob(result.mask), (ch) => ch.charCodeAt(0));
        draw("change-map", reference, preview.alignedGrid);
        el("coverage").textContent = (result.coverage * 100).toFixed(1) + "% comparable";
        el("result-note").textContent =
            result.added +
            " added · " +
            result.removed +
            " removed candidate regions · Minimum " +
            result.min_cells +
            " reference cells" +
            (result.total > result.changes.length
                ? ". Showing the largest " + result.changes.length + " of " + result.total + "."
                : ".");
        for (const c of result.changes) {
            const button = document.createElement("button");
            button.type = "button";
            button.className = "change";
            button.setAttribute("aria-pressed", "false");
            button.textContent =
                (c.kind === "added" ? "Added" : "Removed") +
                " · " +
                +(c.area_m2 * 10000).toFixed(1) +
                " cm² · (" +
                c.centroid_m.map((x) => x.toFixed(2)).join(", ") +
                ") m";
            button.onclick = () => {
                el("changes")
                    .querySelector("[aria-pressed=true]")
                    ?.setAttribute("aria-pressed", "false");
                selectedChange = c;
                button.setAttribute("aria-pressed", "true");
                draw("change-map", reference, preview.alignedGrid);
            };
            el("changes").append(button);
        }
        el("results").hidden = false;
        el("results").scrollIntoView({ block: "start", behavior: "smooth" });
    });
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
