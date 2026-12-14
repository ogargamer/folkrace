/**
 * Modular Race Track Studio & Webots/Map Exporter
 * Fully Parameterized: Customizable Tile Size, Track Width, 100% Seamless Wall Alignment,
 * Exact Mouse-Aligned Obstacle Drawing & Down-Arrow Undo.
 */

// Track & Canvas State
let canvas, ctx;
let scale = 50.0; // Pixels per meter
let offsetX = 0;
let offsetY = 0;
let isDragging = false;
let dragStartX = 0;
let dragStartY = 0;

// Active Tool
let activeTool = 'select'; // 'select', 'rect', 'circle', 'startline', 'eraser'
let drawingItem = null;

// Track Parameters (in meters)
let TILE_SIZE = 1.2;     // 1200mm
let TRACK_WIDTH = 1.0;   // 1000mm
let WALL_MARGIN = 0.1;   // 100mm (computed: (TILE_SIZE - TRACK_WIDTH) / 2)
let WALL_HEIGHT = 0.12;  // 120mm (for 3D Webots World export)
let BRIDGE_HEIGHT = 0.32; // deck surface above the floor
const DECK_THICK = 0.02;
const RAMP_BLEND = 0.15; // rounded foot and crest of a ramp

// Largest obstacles (metres). There is no smallest size.
const RECT_MAX_LONG = 0.3;   // either way round
const RECT_MAX_SHORT = 0.1;
const PILLAR_MAX_DIAMETER = 0.15;

// Track Definition
// Block Types: 'straight', 'turn_left', 'turn_right', 'ramp_up', 'deck', 'ramp_down'
let trackBlocks = [];
let obstacles = []; // { type: 'rect'|'circle', ... }
let racingLine = null; // { layout, points: [[x, y, speed], ...] } of the layout it was computed for
let startLine = null; // { x, y, heading }

// Obstacle Selection & Editing State
let selectedObstacleIndex = -1;
let hoveredObstacleIndex = -1;
let movingObstacle = null;
let currentEditIndex = -1;

// Robot Initial Spawn Pose (Customizable starting position and heading)
let robotStartPose = {
    x: 0.60,
    y: 0.00,
    yaw_deg: 0.0
};

// Cursor state for adding next block
let cursor = {
    x: 0.0,
    y: 0.0,
    heading: 0, // 0: East (+X), 1: North (+Y), 2: West (-X), 3: South (-Y)
    level: 0    // 0: floor, 1: up on the bridge
};

// Heading Unit Vectors (East, North, West, South)
const DIR_VECTORS = [
    { x: 1, y: 0 },  // 0: East (+X)
    { x: 0, y: 1 },  // 1: North (+Y)
    { x: -1, y: 0 }, // 2: West (-X)
    { x: 0, y: -1 }  // 3: South (-Y)
];

// Left Normal Vectors (perpendicular to heading)
const LEFT_VECTORS = [
    { x: 0, y: 1 },   // 0: North
    { x: -1, y: 0 },  // 1: West
    { x: 0, y: -1 },  // 2: South
    { x: 1, y: 0 }    // 3: East
];

function init() {
    canvas = document.getElementById('track-canvas');
    ctx = canvas.getContext('2d');

    resizeCanvas();
    window.addEventListener('resize', resizeCanvas);

    const mm = v => Math.round(v * 1000);
    document.getElementById('obstacle-limits').textContent =
        `Largest: rectangle ${mm(RECT_MAX_SHORT)} × ${mm(RECT_MAX_LONG)} mm, pillar Ø ${mm(PILLAR_MAX_DIAMETER)} mm`;

    setupEventListeners();
    setupKeyboardShortcuts();
    updateParametersFromInputs();
    updateRobotPoseInputs();
    recenterView();
    render();
}

function resizeCanvas() {
    canvas.width = canvas.parentElement.clientWidth;
    canvas.height = canvas.parentElement.clientHeight;
    render();
}

function getCanvasMousePos(e) {
    const rect = canvas.getBoundingClientRect();
    return {
        x: e.clientX - rect.left,
        y: e.clientY - rect.top
    };
}

function updateParametersFromInputs() {
    const tileSizeInput = parseFloat(document.getElementById('input-tile-size').value) || 1200;
    const trackWidthInput = parseFloat(document.getElementById('input-track-width').value) || 1000;
    const wallHeightEl = document.getElementById('input-wall-height');
    const wallHeightInput = wallHeightEl ? parseFloat(wallHeightEl.value) || 120 : 120;

    TILE_SIZE = Math.max(0.3, tileSizeInput / 1000.0);
    TRACK_WIDTH = Math.max(0.1, Math.min(TILE_SIZE - 0.05, trackWidthInput / 1000.0));
    WALL_MARGIN = (TILE_SIZE - TRACK_WIDTH) / 2.0;
    WALL_HEIGHT = Math.max(0.05, wallHeightInput / 1000.0);
    const bridgeInput = parseFloat(document.getElementById('input-bridge-height').value) || 320;
    BRIDGE_HEIGHT = Math.max(0.05, bridgeInput / 1000.0);

    // Update UI Badges & Labels
    const marginMm = Math.round(WALL_MARGIN * 1000);
    document.getElementById('val-wall-margin').textContent = `${marginMm} mm (${(marginMm / 10).toFixed(1)}cm)`;
    document.getElementById('badge-tile-size').textContent = `${Math.round(TILE_SIZE * 1000)}mm`;
    document.getElementById('stat-width').textContent = `${TRACK_WIDTH.toFixed(2)} m`;
    document.getElementById('stat-margin').textContent = `${(marginMm / 10).toFixed(1)} cm`;
    document.getElementById('label-straight').textContent = `Straight (${TILE_SIZE.toFixed(1)}m)`;

    // Rebuild existing blocks geometry to match new parameters
    rebuildTrackBlocksGeometry();
    updateStats();
    render();
}

function rebuildTrackBlocksGeometry() {
    let curX = 0.0;
    let curY = 0.0;
    let curH = 0;
    let level = 0;

    for (const b of trackBlocks) {
        // A straight laid while up on the bridge is a deck piece
        if (b.type === 'straight' && level === 1) b.type = 'deck';

        b.startX = curX;
        b.startY = curY;
        b.startHeading = curH;

        const fwd = DIR_VECTORS[curH];
        const left = LEFT_VECTORS[curH];

        if (b.type === 'turn_left' || b.type === 'turn_right') {
            const side = b.type === 'turn_left' ? 1 : -1;
            const rCenter = TILE_SIZE / 2.0;
            b.center = {
                x: curX + side * left.x * rCenter,
                y: curY + side * left.y * rCenter
            };
            b.endX = curX + (fwd.x + side * left.x) * rCenter;
            b.endY = curY + (fwd.y + side * left.y) * rCenter;
            curH = (curH + (side === 1 ? 1 : 3)) % 4;
        } else {
            b.endX = curX + fwd.x * TILE_SIZE;
            b.endY = curY + fwd.y * TILE_SIZE;
            if (b.type === 'ramp_up') level = 1;
            if (b.type === 'ramp_down') level = 0;
        }

        b.endHeading = curH;
        curX = b.endX;
        curY = b.endY;
    }

    cursor.x = curX;
    cursor.y = curY;
    cursor.heading = curH;
    cursor.level = level;
}

// Centre of the square tile a block occupies
function blockCell(b) {
    const fwd = DIR_VECTORS[b.startHeading];
    return { x: b.startX + fwd.x * TILE_SIZE / 2.0, y: b.startY + fwd.y * TILE_SIZE / 2.0 };
}

// Tiles used twice are only valid as a straight passing sideways under a deck
function analyzeLayout() {
    const cells = new Map();
    for (const b of trackBlocks) {
        const c = blockCell(b);
        const key = `${Math.round(c.x / (TILE_SIZE / 2))},${Math.round(c.y / (TILE_SIZE / 2))}`;
        if (!cells.has(key)) cells.set(key, []);
        cells.get(key).push(b);
    }

    const crossings = [];
    let overlaps = 0;
    for (const list of cells.values()) {
        if (list.length < 2) continue;
        const deck = list.find(b => b.type === 'deck');
        const under = list.find(b => b.type === 'straight');
        if (list.length === 2 && deck && under && (deck.startHeading + under.startHeading) % 2 === 1) {
            crossings.push({ deck, under });
        } else {
            overlaps++;
        }
    }
    return { crossings, overlaps };
}

function recenterView() {
    if (trackBlocks.length === 0) {
        offsetX = canvas.width / 2;
        offsetY = canvas.height / 2;
        scale = 60.0;
        return;
    }

    // Compute bounding box
    let minX = 0, maxX = 0, minY = 0, maxY = 0;
    for (const b of trackBlocks) {
        minX = Math.min(minX, b.startX, b.endX);
        maxX = Math.max(maxX, b.startX, b.endX);
        minY = Math.min(minY, b.startY, b.endY);
        maxY = Math.max(maxY, b.startY, b.endY);
    }

    const spanX = Math.max(4.0, (maxX - minX) + 2.4);
    const spanY = Math.max(4.0, (maxY - minY) + 2.4);
    const midX = (minX + maxX) / 2;
    const midY = (minY + maxY) / 2;

    scale = Math.min(canvas.width / spanX, canvas.height / spanY) * 0.85;
    offsetX = canvas.width / 2 - midX * scale;
    offsetY = canvas.height / 2 + midY * scale;
    render();
}

// -------------------------------------------------------------
// BLOCK PLACEMENT (STRAIGHT, TURN LEFT, TURN RIGHT, UNDO)
// -------------------------------------------------------------

function addBlock(type, message) {
    trackBlocks.push({ type });
    rebuildTrackBlocksGeometry();
    updateStats();
    render();
    showToast(message, 'success');
}

function addStraightBlock() {
    const up = cursor.level === 1;
    addBlock(up ? 'deck' : 'straight', up ? 'Added Bridge Deck' : `Added Straight (${TILE_SIZE.toFixed(1)}m)`);
}

function addRampBlock() {
    const up = cursor.level === 0;
    addBlock(up ? 'ramp_up' : 'ramp_down', up ? 'Added Ramp Up' : 'Added Ramp Down');
}

function addTurn(type, message) {
    if (cursor.level === 1) {
        showToast('No turns on the bridge: ramp down first (R)', 'error');
        return;
    }
    addBlock(type, message);
}

function addTurnLeftBlock() {
    addTurn('turn_left', 'Added Turn Left (90°)');
}

function addTurnRightBlock() {
    addTurn('turn_right', 'Added Turn Right (90°)');
}

function undoPreviousBlock() {
    if (trackBlocks.length === 0) {
        showToast('No blocks to delete', 'error');
        return;
    }

    trackBlocks.pop();
    rebuildTrackBlocksGeometry();
    updateStats();
    render();
    showToast('Deleted previous block (Undo)', 'success');
}

function clearTrack() {
    if (confirm('Clear entire track layout?')) {
        trackBlocks = [];
        obstacles = [];
        startLine = null;
        rebuildTrackBlocksGeometry();
        recenterView();
        updateStats();
        render();
        showToast('Track cleared', 'success');
    }
}

function isClosedLoop() {
    return trackBlocks.length >= 4 && Math.hypot(cursor.x, cursor.y) < 0.15 && cursor.heading === 0 && cursor.level === 0;
}

function updateStats() {
    document.getElementById('stat-blocks').textContent = trackBlocks.length;
    
    let totalLen = 0;
    const rCenter = TILE_SIZE / 2.0;
    for (const b of trackBlocks) {
        if (b.type === 'turn_left' || b.type === 'turn_right') {
            totalLen += (Math.PI * rCenter) / 2.0;
        } else {
            totalLen += TILE_SIZE;
        }
    }
    document.getElementById('stat-length').textContent = `${totalLen.toFixed(1)} m`;

    const { crossings, overlaps } = analyzeLayout();
    const bridges = trackBlocks.filter(b => b.type === 'ramp_up').length;
    const bridgeEl = document.getElementById('stat-bridge');
    if (overlaps > 0) {
        bridgeEl.textContent = `⚠ ${overlaps} overlapping tile(s)`;
        bridgeEl.style.color = 'var(--accent-amber)';
    } else {
        bridgeEl.textContent = bridges ? `${bridges} (${crossings.length} underpass)` : 'None';
        bridgeEl.style.color = bridges ? 'var(--accent-green)' : 'var(--text-muted)';
    }

    const ramp = document.getElementById('label-ramp');
    ramp.textContent = cursor.level === 1 ? 'Ramp Down' : 'Ramp Up (Bridge)';

    const closureEl = document.getElementById('stat-closure');
    if (trackBlocks.length >= 4) {
        const dist = Math.hypot(cursor.x - 0, cursor.y - 0);
        if (isClosedLoop()) {
            closureEl.textContent = 'CLOSED LOOP ✓';
            closureEl.style.color = 'var(--accent-green)';
        } else {
            closureEl.textContent = `Gap: ${dist.toFixed(2)}m`;
            closureEl.style.color = 'var(--accent-amber)';
        }
    } else {
        closureEl.textContent = 'Open Track';
        closureEl.style.color = 'var(--text-muted)';
    }
}

// -------------------------------------------------------------
// COORDINATE CONVERSIONS
// -------------------------------------------------------------

function worldToScreen(wx, wy) {
    return {
        x: offsetX + wx * scale,
        y: offsetY - wy * scale
    };
}

function screenToWorld(sx, sy) {
    return {
        x: (sx - offsetX) / scale,
        y: -(sy - offsetY) / scale
    };
}

// -------------------------------------------------------------
// RENDERING ENGINE (100% SEAMLESS ALIGNMENT)
// -------------------------------------------------------------

function render() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    drawGrid();
    drawTrack();
    drawRacingLine();
    drawObstacles();
    drawPlacementCursor();

    if (drawingItem) {
        drawTempItem(drawingItem);
    }
}

function drawGrid() {
    const minW = screenToWorld(0, canvas.height);
    const maxW = screenToWorld(canvas.width, 0);

    const startX = Math.floor(minW.x / TILE_SIZE) * TILE_SIZE;
    const endX = Math.ceil(maxW.x / TILE_SIZE) * TILE_SIZE;
    const startY = Math.floor(minW.y / TILE_SIZE) * TILE_SIZE;
    const endY = Math.ceil(maxW.y / TILE_SIZE) * TILE_SIZE;

    ctx.lineWidth = 1;
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.04)';

    for (let x = startX; x <= endX; x += TILE_SIZE) {
        const p1 = worldToScreen(x, minW.y);
        const p2 = worldToScreen(x, maxW.y);
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
    }

    for (let y = startY; y <= endY; y += TILE_SIZE) {
        const p1 = worldToScreen(minW.x, y);
        const p2 = worldToScreen(maxW.x, y);
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
    }

    // Origin Axes
    const origin = worldToScreen(0, 0);
    ctx.strokeStyle = 'rgba(0, 240, 255, 0.25)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(origin.x - 20, origin.y);
    ctx.lineTo(origin.x + 20, origin.y);
    ctx.moveTo(origin.x, origin.y - 20);
    ctx.lineTo(origin.x, origin.y + 20);
    ctx.stroke();
}

function drawTrack() {
    // Floor first, then ramps, then the deck, so a bridge covers what passes under it
    const layer = b => (b.type === 'deck' ? 2 : (b.type.startsWith('ramp') ? 1 : 0));
    for (const b of [...trackBlocks].sort((a, c) => layer(a) - layer(c))) {
        if (b.type === 'turn_left' || b.type === 'turn_right') {
            drawCurveTile(b);
        } else if (b.type === 'deck') {
            ctx.save();
            ctx.globalAlpha = 0.72;
            drawStraightTile(b, '#3b4a6b', '#ff7aa8');
            ctx.restore();
        } else if (b.type === 'straight') {
            drawStraightTile(b);
        } else {
            drawStraightTile(b, '#2a3550');
            drawRampArrows(b);
        }
    }
}

// Chevrons on a ramp point uphill
function drawRampArrows(b) {
    const dir = b.type === 'ramp_up' ? b.startHeading : (b.startHeading + 2) % 4;
    const c = blockCell(b);
    const p = worldToScreen(c.x, c.y);
    const s = TRACK_WIDTH * scale * 0.18;

    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-dir * (Math.PI / 2));
    ctx.strokeStyle = '#ffb800';
    ctx.lineWidth = 2;
    for (const k of [-1.3, 0, 1.3]) {
        ctx.beginPath();
        ctx.moveTo(k * s - s / 2, -s);
        ctx.lineTo(k * s + s / 2, 0);
        ctx.lineTo(k * s - s / 2, s);
        ctx.stroke();
    }
    ctx.restore();
}

function drawStraightTile(b, road = '#1a2233', wall = '#ff0055') {
    const left = LEFT_VECTORS[b.startHeading];

    const pStart = worldToScreen(b.startX, b.startY);
    const pEnd = worldToScreen(b.endX, b.endY);

    // Mathematical wall center offset from centerline
    const wallOffset = (TILE_SIZE + TRACK_WIDTH) / 4.0;

    // 1. Drivable Road Surface
    ctx.save();
    ctx.strokeStyle = road;
    ctx.lineWidth = TRACK_WIDTH * scale;
    ctx.lineCap = 'butt';
    ctx.beginPath();
    ctx.moveTo(pStart.x, pStart.y);
    ctx.lineTo(pEnd.x, pEnd.y);
    ctx.stroke();

    // Center dashed line
    ctx.strokeStyle = 'rgba(0, 240, 255, 0.25)';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([8, 8]);
    ctx.beginPath();
    ctx.moveTo(pStart.x, pStart.y);
    ctx.lineTo(pEnd.x, pEnd.y);
    ctx.stroke();
    ctx.setLineDash([]);

    // 2. Left Wall Barrier
    const leftWStart = worldToScreen(b.startX + left.x * wallOffset, b.startY + left.y * wallOffset);
    const leftWEnd = worldToScreen(b.endX + left.x * wallOffset, b.endY + left.y * wallOffset);
    ctx.strokeStyle = wall;
    ctx.lineWidth = WALL_MARGIN * scale;
    ctx.beginPath();
    ctx.moveTo(leftWStart.x, leftWStart.y);
    ctx.lineTo(leftWEnd.x, leftWEnd.y);
    ctx.stroke();

    // 3. Right Wall Barrier
    const rightWStart = worldToScreen(b.startX - left.x * wallOffset, b.startY - left.y * wallOffset);
    const rightWEnd = worldToScreen(b.endX - left.x * wallOffset, b.endY - left.y * wallOffset);
    ctx.strokeStyle = wall;
    ctx.lineWidth = WALL_MARGIN * scale;
    ctx.beginPath();
    ctx.moveTo(rightWStart.x, rightWStart.y);
    ctx.lineTo(rightWEnd.x, rightWEnd.y);
    ctx.stroke();

    ctx.restore();
}

function drawCurveTile(b) {
    const isLeft = b.type === 'turn_left';
    const cScreen = worldToScreen(b.center.x, b.center.y);

    const startAngle = Math.atan2(-(b.startY - b.center.y), b.startX - b.center.x);
    const endAngle = Math.atan2(-(b.endY - b.center.y), b.endX - b.center.x);

    // Exact radii matching the straight tile
    const rCenter = TILE_SIZE / 2.0;
    const rInnerWall = (TILE_SIZE - TRACK_WIDTH) / 4.0;
    const rOuterWall = TILE_SIZE - (TILE_SIZE - TRACK_WIDTH) / 4.0;

    ctx.save();

    // 1. Drivable Road Surface (Radius rCenter, Width TRACK_WIDTH)
    ctx.strokeStyle = '#1a2233';
    ctx.lineWidth = TRACK_WIDTH * scale;
    ctx.beginPath();
    ctx.arc(cScreen.x, cScreen.y, rCenter * scale, startAngle, endAngle, isLeft);
    ctx.stroke();

    // Center dashed line
    ctx.strokeStyle = 'rgba(0, 240, 255, 0.25)';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([8, 8]);
    ctx.beginPath();
    ctx.arc(cScreen.x, cScreen.y, rCenter * scale, startAngle, endAngle, isLeft);
    ctx.stroke();
    ctx.setLineDash([]);

    // 2. Inner Wall Arc (Radius rInnerWall, Thickness WALL_MARGIN)
    ctx.strokeStyle = '#ff0055';
    ctx.lineWidth = WALL_MARGIN * scale;
    ctx.beginPath();
    ctx.arc(cScreen.x, cScreen.y, rInnerWall * scale, startAngle, endAngle, isLeft);
    ctx.stroke();

    // 3. Outer Wall Arc (Radius rOuterWall, Thickness WALL_MARGIN)
    ctx.strokeStyle = '#ff0055';
    ctx.lineWidth = WALL_MARGIN * scale;
    ctx.beginPath();
    ctx.arc(cScreen.x, cScreen.y, rOuterWall * scale, startAngle, endAngle, isLeft);
    ctx.stroke();

    ctx.restore();
}

function updateRobotPoseInputs() {
    document.getElementById('input-robot-x').value = robotStartPose.x.toFixed(2);
    document.getElementById('input-robot-y').value = robotStartPose.y.toFixed(2);
    document.getElementById('input-robot-yaw').value = Math.round(robotStartPose.yaw_deg);
    document.getElementById('label-robot-yaw').textContent = `${Math.round(robotStartPose.yaw_deg)}°`;
}

function snapRobotToStart() {
    const b = trackBlocks.find(t => t.type === 'straight') || trackBlocks[0];
    if (b) {
        robotStartPose.x = (b.startX + b.endX) / 2.0;
        robotStartPose.y = (b.startY + b.endY) / 2.0;
        robotStartPose.yaw_deg = b.startHeading * 90.0;
    } else {
        robotStartPose.x = TILE_SIZE / 2.0;
        robotStartPose.y = 0.0;
        robotStartPose.yaw_deg = 0.0;
    }
    updateRobotPoseInputs();
    render();
    showToast('Snapped Robot to Track Start', 'success');
}

function findObstacleAt(wx, wy) {
    for (let i = obstacles.length - 1; i >= 0; i--) {
        const obs = obstacles[i];
        if (obs.type === 'circle') {
            const d = Math.hypot(wx - obs.cx, wy - obs.cy);
            if (d <= obs.radius + 0.06) return i;
        } else if (obs.type === 'rect') {
            const minX = Math.min(obs.x1, obs.x2) - 0.04;
            const maxX = Math.max(obs.x1, obs.x2) + 0.04;
            const minY = Math.min(obs.y1, obs.y2) - 0.04;
            const maxY = Math.max(obs.y1, obs.y2) + 0.04;
            if (wx >= minX && wx <= maxX && wy >= minY && wy <= maxY) return i;
        }
    }
    return -1;
}

// Width and height cut down to the largest allowed rectangle, lying or standing
function limitRect(w, h) {
    return w >= h
        ? [Math.min(w, RECT_MAX_LONG), Math.min(h, RECT_MAX_SHORT)]
        : [Math.min(w, RECT_MAX_SHORT), Math.min(h, RECT_MAX_LONG)];
}

// Cuts an obstacle down to the largest allowed size around its middle. True = it was too big
function limitObstacle(obs) {
    if (obs.type === 'circle') {
        const tooBig = obs.radius > PILLAR_MAX_DIAMETER / 2 + 1e-9;
        obs.radius = Math.min(obs.radius, PILLAR_MAX_DIAMETER / 2);
        return tooBig;
    }
    const w0 = Math.abs(obs.x2 - obs.x1), h0 = Math.abs(obs.y2 - obs.y1);
    const [w, h] = limitRect(w0, h0);
    if (w0 - w < 1e-9 && h0 - h < 1e-9) return false;
    const cx = (obs.x1 + obs.x2) / 2, cy = (obs.y1 + obs.y2) / 2;
    Object.assign(obs, { x1: cx - w / 2, x2: cx + w / 2, y1: cy - h / 2, y2: cy + h / 2 });
    return true;
}

// The line of the last test, as long as the track is still the same. Purple = slow, yellow = fast
function drawRacingLine() {
    if (!racingLine || racingLine.layout !== JSON.stringify(layoutData())) return;
    const pts = racingLine.points;
    const speeds = pts.map(p => p[2]);
    const slow = Math.min(...speeds), span = Math.max(...speeds) - slow || 1;

    ctx.save();
    ctx.lineWidth = 3;
    ctx.lineCap = 'round';
    for (let i = 0; i < pts.length; i++) {
        const next = pts[(i + 1) % pts.length];
        const a = worldToScreen(pts[i][0], pts[i][1]);
        const b = worldToScreen(next[0], next[1]);
        const f = (pts[i][2] - slow) / span;
        ctx.strokeStyle = `rgb(${122 + 123 * f}, ${92 + 163 * f}, ${255 - 165 * f})`;
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
        ctx.stroke();
    }
    ctx.restore();
}

function drawObstacles() {
    for (let i = 0; i < obstacles.length; i++) {
        const obs = obstacles[i];
        const isHovered = (i === hoveredObstacleIndex);
        const isSelected = (i === selectedObstacleIndex);

        if (obs.type === 'rect') {
            const p1 = worldToScreen(Math.min(obs.x1, obs.x2), Math.max(obs.y1, obs.y2));
            const w = Math.abs(obs.x2 - obs.x1) * scale;
            const h = Math.abs(obs.y2 - obs.y1) * scale;

            ctx.save();
            ctx.fillStyle = isSelected ? 'rgba(0, 240, 255, 0.7)' : (isHovered ? 'rgba(255, 215, 0, 0.9)' : 'rgba(255, 184, 0, 0.85)');
            ctx.strokeStyle = isSelected ? '#00f0ff' : (isHovered ? '#fff' : '#ffb800');
            ctx.lineWidth = (isHovered || isSelected) ? 2.5 : 1.5;
            ctx.fillRect(p1.x, p1.y, w, h);
            ctx.strokeRect(p1.x, p1.y, w, h);

            if (isHovered || isSelected) {
                // Dimensions tag
                const widthMm = Math.round(Math.abs(obs.x2 - obs.x1) * 1000);
                const heightMm = Math.round(Math.abs(obs.y2 - obs.y1) * 1000);
                ctx.font = '10px "JetBrains Mono", monospace';
                ctx.fillStyle = '#00f0ff';
                ctx.textAlign = 'center';
                ctx.fillText(`${widthMm}mm × ${heightMm}mm (Right-click to edit)`, p1.x + w / 2, p1.y - 6);
            }
            ctx.restore();

        } else if (obs.type === 'circle') {
            const center = worldToScreen(obs.cx, obs.cy);
            const r = obs.radius * scale;

            ctx.save();
            ctx.fillStyle = isSelected ? 'rgba(0, 240, 255, 0.7)' : (isHovered ? 'rgba(255, 215, 0, 0.9)' : 'rgba(255, 184, 0, 0.85)');
            ctx.strokeStyle = isSelected ? '#00f0ff' : (isHovered ? '#fff' : '#ffb800');
            ctx.lineWidth = (isHovered || isSelected) ? 2.5 : 1.5;
            ctx.beginPath();
            ctx.arc(center.x, center.y, r, 0, Math.PI * 2);
            ctx.fill();
            ctx.stroke();

            if (isHovered || isSelected) {
                // Diameter tag
                const diamMm = Math.round(obs.radius * 2 * 1000);
                ctx.font = '10px "JetBrains Mono", monospace';
                ctx.fillStyle = '#00f0ff';
                ctx.textAlign = 'center';
                ctx.fillText(`Ø ${diamMm}mm (Right-click to edit)`, center.x, center.y - r - 6);
            }
            ctx.restore();
        }
    }

    if (startLine) {
        const p = worldToScreen(startLine.x, startLine.y);
        ctx.save();
        ctx.translate(p.x, p.y);
        ctx.rotate(-startLine.heading * (Math.PI / 2));
        ctx.fillStyle = '#00ff88';
        ctx.strokeStyle = '#fff';
        ctx.lineWidth = 2;
        ctx.fillRect(-4, -(TRACK_WIDTH * scale) / 2, 8, TRACK_WIDTH * scale);
        ctx.strokeRect(-4, -(TRACK_WIDTH * scale) / 2, 8, TRACK_WIDTH * scale);
        ctx.restore();
    }

    // Always Draw Robot Initial Spawn Pose
    drawRobotStartPose();
}

function drawRobotStartPose() {
    const p = worldToScreen(robotStartPose.x, robotStartPose.y);
    const rad = -robotStartPose.yaw_deg * (Math.PI / 180.0);
    const rSize = Math.max(12, 0.22 * scale); // ~22cm robot footprint

    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(rad);

    // Glowing Chassis
    ctx.shadowColor = '#00f0ff';
    ctx.shadowBlur = 14;
    ctx.fillStyle = '#00f0ff';
    ctx.beginPath();
    ctx.arc(0, 0, rSize, 0, Math.PI * 2);
    ctx.fill();

    // Dark Inner Core
    ctx.fillStyle = '#07090e';
    ctx.beginPath();
    ctx.arc(0, 0, rSize * 0.72, 0, Math.PI * 2);
    ctx.fill();

    // Directional Pointer Arrow
    ctx.strokeStyle = '#ff007a';
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(rSize * 1.9, 0);
    ctx.stroke();

    // Arrowhead
    ctx.fillStyle = '#ff007a';
    ctx.beginPath();
    ctx.moveTo(rSize * 1.9, 0);
    ctx.lineTo(rSize * 1.35, -5.5);
    ctx.lineTo(rSize * 1.35, 5.5);
    ctx.closePath();
    ctx.fill();

    // Wheels representation
    ctx.fillStyle = '#ffb800';
    ctx.fillRect(-rSize * 0.7, -rSize - 3, rSize * 1.4, 5);
    ctx.fillRect(-rSize * 0.7, rSize - 2, rSize * 1.4, 5);

    ctx.restore();

    // Coordinate Label Tag
    ctx.save();
    ctx.font = '11px "JetBrains Mono", monospace';
    ctx.fillStyle = '#00f0ff';
    ctx.textAlign = 'center';
    ctx.fillText(`ROBOT START (${robotStartPose.x.toFixed(2)}m, ${robotStartPose.y.toFixed(2)}m, ${Math.round(robotStartPose.yaw_deg)}°)`, p.x, p.y - rSize - 10);
    ctx.restore();
}

function drawPlacementCursor() {
    const p = worldToScreen(cursor.x, cursor.y);
    const fwd = DIR_VECTORS[cursor.heading];

    ctx.save();
    ctx.fillStyle = '#00f0ff';
    ctx.shadowColor = '#00f0ff';
    ctx.shadowBlur = 12;

    // Pulsing Cursor Point
    ctx.beginPath();
    ctx.arc(p.x, p.y, 6, 0, Math.PI * 2);
    ctx.fill();

    // Forward Heading Arrow
    ctx.strokeStyle = '#00f0ff';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(p.x + fwd.x * 24, p.y - fwd.y * 24);
    ctx.stroke();

    ctx.restore();
}

function drawTempItem(item) {
    if (item.type === 'rect') {
        const p1 = worldToScreen(Math.min(item.x1, item.x2), Math.max(item.y1, item.y2));
        const w = Math.abs(item.x2 - item.x1) * scale;
        const h = Math.abs(item.y2 - item.y1) * scale;

        ctx.fillStyle = 'rgba(255, 184, 0, 0.4)';
        ctx.strokeStyle = '#ffb800';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([4, 4]);
        ctx.fillRect(p1.x, p1.y, w, h);
        ctx.strokeRect(p1.x, p1.y, w, h);
        ctx.setLineDash([]);
        drawSizeTag(`${Math.round(w / scale * 1000)} × ${Math.round(h / scale * 1000)} mm`, p1.x + w / 2, p1.y - 6);
    } else if (item.type === 'circle') {
        const center = worldToScreen(item.cx, item.cy);
        const r = item.radius * scale;

        ctx.fillStyle = 'rgba(255, 184, 0, 0.4)';
        ctx.strokeStyle = '#ffb800';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.arc(center.x, center.y, r, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.setLineDash([]);
        drawSizeTag(`Ø ${Math.round(item.radius * 2000)} mm`, center.x, center.y - r - 6);
    }
}

function drawSizeTag(text, x, y) {
    ctx.font = '11px "JetBrains Mono", monospace';
    ctx.fillStyle = '#00f0ff';
    ctx.textAlign = 'center';
    ctx.fillText(text, x, y);
}

// -------------------------------------------------------------
// EVENT LISTENERS & EXACT CANVAS MOUSE COORDINATES
// -------------------------------------------------------------

function setupEventListeners() {
    // Parameter Inputs
    document.getElementById('input-tile-size').addEventListener('input', updateParametersFromInputs);
    document.getElementById('input-track-width').addEventListener('input', updateParametersFromInputs);
    const wallHeightEl = document.getElementById('input-wall-height');
    if (wallHeightEl) wallHeightEl.addEventListener('input', updateParametersFromInputs);
    document.getElementById('input-bridge-height').addEventListener('input', updateParametersFromInputs);

    // Robot Initial Pose Inputs
    document.getElementById('input-robot-x').addEventListener('input', (e) => {
        robotStartPose.x = parseFloat(e.target.value) || 0.0;
        render();
    });
    document.getElementById('input-robot-y').addEventListener('input', (e) => {
        robotStartPose.y = parseFloat(e.target.value) || 0.0;
        render();
    });
    document.getElementById('input-robot-yaw').addEventListener('input', (e) => {
        robotStartPose.yaw_deg = parseFloat(e.target.value) || 0.0;
        document.getElementById('label-robot-yaw').textContent = `${Math.round(robotStartPose.yaw_deg)}°`;
        render();
    });
    document.getElementById('btn-snap-robot').addEventListener('click', snapRobotToStart);

    // Block Buttons
    document.getElementById('btn-add-straight').addEventListener('click', addStraightBlock);
    document.getElementById('btn-add-left').addEventListener('click', addTurnLeftBlock);
    document.getElementById('btn-add-right').addEventListener('click', addTurnRightBlock);
    document.getElementById('btn-add-ramp').addEventListener('click', addRampBlock);
    document.getElementById('btn-undo-block').addEventListener('click', undoPreviousBlock);
    document.getElementById('btn-clear').addEventListener('click', clearTrack);

    // Load JSON Button & File Picker
    const btnLoadJson = document.getElementById('btn-load-json');
    const inputLoadJson = document.getElementById('input-load-json');
    if (btnLoadJson && inputLoadJson) {
        btnLoadJson.addEventListener('click', () => inputLoadJson.click());
        inputLoadJson.addEventListener('change', onJsonFileSelected);
    }

    // Zoom & Recenter
    document.getElementById('btn-zoom-in').addEventListener('click', () => { scale *= 1.2; render(); });
    document.getElementById('btn-zoom-out').addEventListener('click', () => { scale /= 1.2; render(); });
    document.getElementById('btn-recenter').addEventListener('click', recenterView);

    // Tool Selector
    document.querySelectorAll('.btn-tool').forEach(btn => {
        btn.addEventListener('click', () => {
            document.querySelectorAll('.btn-tool').forEach(b => b.classList.remove('active'));
            btn.classList.add('active');
            activeTool = btn.dataset.tool;
            if (activeTool === 'select') canvas.style.cursor = 'grab';
            else if (activeTool === 'move') canvas.style.cursor = 'default';
            else canvas.style.cursor = 'crosshair';
        });
    });

    // Exporters
    document.getElementById('btn-export-png').addEventListener('click', exportMapPNG);
    document.getElementById('btn-export-yaml').addEventListener('click', exportMapYAML);
    document.getElementById('btn-save-json').addEventListener('click', exportTrackJSON);
    
    // Webots Exporters (Header & Sidebar)
    const btnWebots = document.getElementById('btn-export-webots');
    if (btnWebots) btnWebots.addEventListener('click', exportWebotsWorld);
    const btnWebotsSide = document.getElementById('btn-export-webots-side');
    if (btnWebotsSide) btnWebotsSide.addEventListener('click', exportWebotsWorld);

    const btnSaveBundle = document.getElementById('btn-save-bundle');
    if (btnSaveBundle) btnSaveBundle.addEventListener('click', saveLocalBundle);
    document.getElementById('btn-test-track').addEventListener('click', () => startJob('/api/test_track'));
    document.getElementById('btn-upload-map').addEventListener('click', () => startJob('/api/upload_map'));
    document.getElementById('btn-remove-map').addEventListener('click', () => startJob('/api/remove_map'));

    // Mouse Interaction with getCanvasMousePos() for exact alignment
    canvas.addEventListener('mousedown', onMouseDown);
    canvas.addEventListener('mousemove', onMouseMove);
    window.addEventListener('mouseup', onMouseUp);
    canvas.addEventListener('wheel', onWheel);
    canvas.addEventListener('contextmenu', onContextMenu);

    // Modal Action Buttons
    document.getElementById('modal-btn-close').addEventListener('click', closeObstacleDimensionModal);
    document.getElementById('modal-btn-cancel').addEventListener('click', closeObstacleDimensionModal);
    document.getElementById('modal-btn-save').addEventListener('click', saveObstacleDimensions);
    document.getElementById('modal-btn-delete').addEventListener('click', deleteObstacleFromModal);
}

function setupKeyboardShortcuts() {
    window.addEventListener('keydown', (e) => {
        const modal = document.getElementById('obstacle-modal');
        if (modal.style.display === 'flex') {
            if (e.key === 'Escape') {
                closeObstacleDimensionModal();
            } else if (e.key === 'Enter') {
                saveObstacleDimensions();
            }
            return;
        }

        if (e.target.tagName === 'INPUT') return;

        if (e.key === 'w' || e.key === 'W' || e.key === 'ArrowUp') {
            addStraightBlock();
        } else if (e.key === 'a' || e.key === 'A' || e.key === 'ArrowLeft') {
            addTurnLeftBlock();
        } else if (e.key === 'd' || e.key === 'D' || e.key === 'ArrowRight') {
            addTurnRightBlock();
        } else if (e.key === 'r' || e.key === 'R') {
            addRampBlock();
        } else if (e.key === 's' || e.key === 'S' || e.key === 'ArrowDown' || e.key === 'Backspace' || e.key === 'Delete') {
            undoPreviousBlock();
        }
    });
}

function onMouseDown(e) {
    if (e.button === 2) return; // Right-click is handled by onContextMenu

    const m = getCanvasMousePos(e);
    const wPos = screenToWorld(m.x, m.y);

    if (activeTool === 'move') {
        const idx = findObstacleAt(wPos.x, wPos.y);
        if (idx !== -1) {
            selectedObstacleIndex = idx;
            const obs = obstacles[idx];
            movingObstacle = {
                index: idx,
                startMouseW: { x: wPos.x, y: wPos.y },
                orig: JSON.parse(JSON.stringify(obs))
            };
            canvas.style.cursor = 'grabbing';
            render();
            return;
        } else {
            // Pan if clicked on empty canvas
            isDragging = true;
            dragStartX = m.x - offsetX;
            dragStartY = m.y - offsetY;
            canvas.style.cursor = 'grabbing';
            return;
        }
    }

    if (activeTool === 'select' || e.button === 1 || (e.button === 0 && e.shiftKey)) {
        isDragging = true;
        dragStartX = m.x - offsetX;
        dragStartY = m.y - offsetY;
        canvas.style.cursor = 'grabbing';
    } else if (activeTool === 'robot') {
        robotStartPose.x = wPos.x;
        robotStartPose.y = wPos.y;
        updateRobotPoseInputs();
        render();
        showToast('Robot position updated (drag to set heading)', 'success');
    } else if (activeTool === 'rect') {
        drawingItem = {
            type: 'rect',
            x1: wPos.x,
            y1: wPos.y,
            x2: wPos.x,
            y2: wPos.y
        };
    } else if (activeTool === 'circle') {
        drawingItem = {
            type: 'circle',
            cx: wPos.x,
            cy: wPos.y,
            radius: 0
        };
    } else if (activeTool === 'startline') {
        startLine = {
            x: wPos.x,
            y: wPos.y,
            heading: cursor.heading
        };
        showToast('Start Line placed', 'success');
        render();
    } else if (activeTool === 'eraser') {
        eraseClosestObstacle(wPos.x, wPos.y);
    }
}

function onMouseMove(e) {
    const m = getCanvasMousePos(e);

    if (movingObstacle) {
        const wPos = screenToWorld(m.x, m.y);
        const dx = wPos.x - movingObstacle.startMouseW.x;
        const dy = wPos.y - movingObstacle.startMouseW.y;
        const obs = obstacles[movingObstacle.index];

        if (obs.type === 'rect') {
            obs.x1 = movingObstacle.orig.x1 + dx;
            obs.x2 = movingObstacle.orig.x2 + dx;
            obs.y1 = movingObstacle.orig.y1 + dy;
            obs.y2 = movingObstacle.orig.y2 + dy;
        } else if (obs.type === 'circle') {
            obs.cx = movingObstacle.orig.cx + dx;
            obs.cy = movingObstacle.orig.cy + dy;
        }
        render();
        return;
    }

    if (isDragging) {
        offsetX = m.x - dragStartX;
        offsetY = m.y - dragStartY;
        render();
        return;
    }

    if (activeTool === 'move') {
        const wPos = screenToWorld(m.x, m.y);
        const hIdx = findObstacleAt(wPos.x, wPos.y);
        if (hIdx !== hoveredObstacleIndex) {
            hoveredObstacleIndex = hIdx;
            canvas.style.cursor = (hIdx !== -1) ? 'grab' : 'default';
            render();
        }
        return;
    }

    if (activeTool === 'robot' && e.buttons === 1) {
        const wPos = screenToWorld(m.x, m.y);
        const angleRad = Math.atan2(wPos.y - robotStartPose.y, wPos.x - robotStartPose.x);
        robotStartPose.yaw_deg = angleRad * (180.0 / Math.PI);
        updateRobotPoseInputs();
        render();
        return;
    }

    if (drawingItem) {
        const wPos = screenToWorld(m.x, m.y);
        if (drawingItem.type === 'rect') {
            const dx = wPos.x - drawingItem.x1, dy = wPos.y - drawingItem.y1;
            const [w, h] = limitRect(Math.abs(dx), Math.abs(dy));
            drawingItem.x2 = drawingItem.x1 + Math.sign(dx) * w;
            drawingItem.y2 = drawingItem.y1 + Math.sign(dy) * h;
        } else if (drawingItem.type === 'circle') {
            drawingItem.radius = Math.min(Math.hypot(wPos.x - drawingItem.cx, wPos.y - drawingItem.cy), PILLAR_MAX_DIAMETER / 2);
        }
        render();
    }
}

function onMouseUp(e) {
    if (movingObstacle) {
        movingObstacle = null;
        canvas.style.cursor = (activeTool === 'move') ? 'grab' : 'crosshair';
        showToast('Moved obstacle', 'success');
        render();
        return;
    }

    if (isDragging) {
        isDragging = false;
        canvas.style.cursor = (activeTool === 'select') ? 'grab' : ((activeTool === 'move') ? 'default' : 'crosshair');
    }

    if (drawingItem) {
        if (drawingItem.type === 'rect') {
            if (drawingItem.x2 !== drawingItem.x1 && drawingItem.y2 !== drawingItem.y1) { // a click alone has no size
                obstacles.push(drawingItem);
                showToast('Rectangle added (Right-click to edit size)', 'success');
            }
        } else if (drawingItem.type === 'circle') {
            if (drawingItem.radius > 0) {
                obstacles.push(drawingItem);
                showToast('Circle pillar added (Right-click to edit size)', 'success');
            }
        }
        drawingItem = null;
        render();
    }
}

function onContextMenu(e) {
    e.preventDefault();
    const m = getCanvasMousePos(e);
    const wPos = screenToWorld(m.x, m.y);

    const idx = findObstacleAt(wPos.x, wPos.y);
    if (idx !== -1) {
        selectedObstacleIndex = idx;
        render();
        openObstacleDimensionModal(idx);
    }
}

function openObstacleDimensionModal(idx) {
    currentEditIndex = idx;
    const obs = obstacles[idx];
    const modal = document.getElementById('obstacle-modal');
    const modalBody = document.getElementById('modal-body');
    const modalTitle = document.getElementById('modal-title');

    if (obs.type === 'rect') {
        const curW = Math.round(Math.abs(obs.x2 - obs.x1) * 1000);
        const curH = Math.round(Math.abs(obs.y2 - obs.y1) * 1000);
        const curCx = ((obs.x1 + obs.x2) / 2.0).toFixed(3);
        const curCy = ((obs.y1 + obs.y2) / 2.0).toFixed(3);

        modalTitle.innerHTML = '<span>⬛</span> Rectangle Dimensions';
        modalBody.innerHTML = `
            <div class="modal-row">
                <div class="modal-field">
                    <label>Width (mm)</label>
                    <input type="number" id="dim-rect-w" value="${curW}" step="any" min="1" max="${RECT_MAX_LONG * 1000}" autofocus>
                </div>
                <div class="modal-field">
                    <label>Height (mm)</label>
                    <input type="number" id="dim-rect-h" value="${curH}" step="any" min="1" max="${RECT_MAX_LONG * 1000}">
                </div>
            </div>
            <div class="modal-row">
                <div class="modal-field">
                    <label>Center X (m)</label>
                    <input type="number" id="dim-cx" value="${curCx}" step="0.05">
                </div>
                <div class="modal-field">
                    <label>Center Y (m)</label>
                    <input type="number" id="dim-cy" value="${curCy}" step="0.05">
                </div>
            </div>
        `;
    } else if (obs.type === 'circle') {
        const curDiam = Math.round(obs.radius * 2 * 1000);
        const curCx = obs.cx.toFixed(3);
        const curCy = obs.cy.toFixed(3);

        modalTitle.innerHTML = '<span>⚪</span> Circle Pillar Dimensions';
        modalBody.innerHTML = `
            <div class="modal-field">
                <label>Diameter (mm)</label>
                <input type="number" id="dim-circle-d" value="${curDiam}" step="any" min="1" max="${PILLAR_MAX_DIAMETER * 1000}" autofocus>
            </div>
            <div class="modal-row">
                <div class="modal-field">
                    <label>Center X (m)</label>
                    <input type="number" id="dim-cx" value="${curCx}" step="0.05">
                </div>
                <div class="modal-field">
                    <label>Center Y (m)</label>
                    <input type="number" id="dim-cy" value="${curCy}" step="0.05">
                </div>
            </div>
        `;
    }

    modal.style.display = 'flex';
    setTimeout(() => {
        const firstInput = modalBody.querySelector('input');
        if (firstInput) {
            firstInput.focus();
            firstInput.select();
        }
    }, 50);
}

function closeObstacleDimensionModal() {
    document.getElementById('obstacle-modal').style.display = 'none';
    currentEditIndex = -1;
    render();
}

// A size typed in mm, in metres. Anything that is no size leaves it as it was
function typedSize(id, before) {
    const mm = parseFloat(document.getElementById(id).value);
    return mm > 0 ? mm / 1000.0 : before;
}

function saveObstacleDimensions() {
    if (currentEditIndex < 0 || currentEditIndex >= obstacles.length) {
        closeObstacleDimensionModal();
        return;
    }

    const obs = obstacles[currentEditIndex];
    const cx = parseFloat(document.getElementById('dim-cx').value) || 0.0;
    const cy = parseFloat(document.getElementById('dim-cy').value) || 0.0;

    if (obs.type === 'rect') {
        const w = typedSize('dim-rect-w', Math.abs(obs.x2 - obs.x1));
        const h = typedSize('dim-rect-h', Math.abs(obs.y2 - obs.y1));
        obs.x1 = cx - w / 2.0;
        obs.x2 = cx + w / 2.0;
        obs.y1 = cy - h / 2.0;
        obs.y2 = cy + h / 2.0;
    } else if (obs.type === 'circle') {
        obs.cx = cx;
        obs.cy = cy;
        obs.radius = typedSize('dim-circle-d', obs.radius * 2) / 2.0;
    }
    const tooBig = limitObstacle(obs);

    closeObstacleDimensionModal();
    render();
    if (tooBig) showToast('Too big, cut down to the largest size', 'error');
    else showToast('Updated obstacle dimensions', 'success');
}

function deleteObstacleFromModal() {
    if (currentEditIndex >= 0 && currentEditIndex < obstacles.length) {
        obstacles.splice(currentEditIndex, 1);
        closeObstacleDimensionModal();
        render();
        showToast('Obstacle deleted', 'success');
    }
}

function onWheel(e) {
    e.preventDefault();
    const m = getCanvasMousePos(e);
    const zoomFactor = e.deltaY < 0 ? 1.15 : 0.85;
    
    // Zoom centered around exact mouse point
    const mouseW = screenToWorld(m.x, m.y);
    scale *= zoomFactor;
    offsetX = m.x - mouseW.x * scale;
    offsetY = m.y + mouseW.y * scale;
    render();
}

function eraseClosestObstacle(wx, wy) {
    let bestIdx = -1;
    let bestDist = 0.5;

    for (let i = 0; i < obstacles.length; i++) {
        const obs = obstacles[i];
        let d = 999;
        if (obs.type === 'circle') {
            d = Math.hypot(wx - obs.cx, wy - obs.cy);
        } else if (obs.type === 'rect') {
            const cx = (obs.x1 + obs.x2) / 2;
            const cy = (obs.y1 + obs.y2) / 2;
            d = Math.hypot(wx - cx, wy - cy);
        }

        if (d < bestDist) {
            bestDist = d;
            bestIdx = i;
        }
    }

    if (bestIdx !== -1) {
        obstacles.splice(bestIdx, 1);
        showToast('Obstacle erased', 'success');
        render();
    }
}

// -------------------------------------------------------------
// ROS 2 OCCUPANCY GRID GENERATION (2cm / 0.02m Resolution)
// -------------------------------------------------------------

function generateOccupancyGrid() {
    if (trackBlocks.length === 0) {
        alert('Please build a track first before exporting!');
        return null;
    }

    let minX = 0, maxX = 0, minY = 0, maxY = 0;
    for (const b of trackBlocks) {
        minX = Math.min(minX, b.startX, b.endX);
        maxX = Math.max(maxX, b.startX, b.endX);
        minY = Math.min(minY, b.startY, b.endY);
        maxY = Math.max(maxY, b.startY, b.endY);
    }
    for (const obs of obstacles) {
        if (obs.type === 'rect') {
            minX = Math.min(minX, obs.x1, obs.x2);
            maxX = Math.max(maxX, obs.x1, obs.x2);
            minY = Math.min(minY, obs.y1, obs.y2);
            maxY = Math.max(maxY, obs.y1, obs.y2);
        } else if (obs.type === 'circle') {
            minX = Math.min(minX, obs.cx - obs.radius);
            maxX = Math.max(maxX, obs.cx + obs.radius);
            minY = Math.min(minY, obs.cy - obs.radius);
            maxY = Math.max(maxY, obs.cy + obs.radius);
        }
    }

    const PADDING = 1.0;
    minX -= PADDING;
    maxX += PADDING;
    minY -= PADDING;
    maxY += PADDING;

    const RESOLUTION = 0.02; // 2cm
    const gridWidth = Math.ceil((maxX - minX) / RESOLUTION);
    const gridHeight = Math.ceil((maxY - minY) / RESOLUTION);

    const offscreen = document.createElement('canvas');
    offscreen.width = gridWidth;
    offscreen.height = gridHeight;
    const octx = offscreen.getContext('2d');

    // Fill entire grid with Unknown space (Gray 205)
    octx.fillStyle = '#cdcdcd';
    octx.fillRect(0, 0, gridWidth, gridHeight);

    function mapWorldToGrid(wx, wy) {
        return {
            gx: (wx - minX) / RESOLUTION,
            gy: gridHeight - (wy - minY) / RESOLUTION
        };
    }

    const wallOffset = (TILE_SIZE + TRACK_WIDTH) / 4.0;
    const rCenter = TILE_SIZE / 2.0;
    const rInnerWall = (TILE_SIZE - TRACK_WIDTH) / 4.0;
    const rOuterWall = TILE_SIZE - (TILE_SIZE - TRACK_WIDTH) / 4.0;

    // Step A: Rasterize Free Space (Drivable corridor)
    octx.fillStyle = '#ffffff';
    octx.strokeStyle = '#ffffff';
    octx.lineCap = 'round';
    octx.lineWidth = TRACK_WIDTH / RESOLUTION;

    for (const b of trackBlocks) {
        if (b.type !== 'turn_left' && b.type !== 'turn_right') {
            const p1 = mapWorldToGrid(b.startX, b.startY);
            const p2 = mapWorldToGrid(b.endX, b.endY);
            octx.beginPath();
            octx.moveTo(p1.gx, p1.gy);
            octx.lineTo(p2.gx, p2.gy);
            octx.stroke();
        } else {
            const c = mapWorldToGrid(b.center.x, b.center.y);
            const isLeft = b.type === 'turn_left';
            const sAngle = Math.atan2(-(b.startY - b.center.y), b.startX - b.center.x);
            const eAngle = Math.atan2(-(b.endY - b.center.y), b.endX - b.center.x);
            octx.beginPath();
            octx.arc(c.gx, c.gy, rCenter / RESOLUTION, sAngle, eAngle, isLeft);
            octx.stroke();
        }
    }

    // Step B: Rasterize Solid Barrier Walls (Black 0)
    octx.fillStyle = '#000000';
    octx.strokeStyle = '#000000';
    octx.lineWidth = WALL_MARGIN / RESOLUTION;

    const bridged = new Set(analyzeLayout().crossings.map(c => c.deck));
    for (const b of trackBlocks) {
        if (bridged.has(b)) continue;
        const left = LEFT_VECTORS[b.startHeading];
        if (b.type !== 'turn_left' && b.type !== 'turn_right') {
            // Left Wall
            const l1 = mapWorldToGrid(b.startX + left.x * wallOffset, b.startY + left.y * wallOffset);
            const l2 = mapWorldToGrid(b.endX + left.x * wallOffset, b.endY + left.y * wallOffset);
            octx.beginPath();
            octx.moveTo(l1.gx, l1.gy);
            octx.lineTo(l2.gx, l2.gy);
            octx.stroke();

            // Right Wall
            const r1 = mapWorldToGrid(b.startX - left.x * wallOffset, b.startY - left.y * wallOffset);
            const r2 = mapWorldToGrid(b.endX - left.x * wallOffset, b.endY - left.y * wallOffset);
            octx.beginPath();
            octx.moveTo(r1.gx, r1.gy);
            octx.lineTo(r2.gx, r2.gy);
            octx.stroke();
        } else {
            const c = mapWorldToGrid(b.center.x, b.center.y);
            const isLeft = b.type === 'turn_left';
            const sAngle = Math.atan2(-(b.startY - b.center.y), b.startX - b.center.x);
            const eAngle = Math.atan2(-(b.endY - b.center.y), b.endX - b.center.x);

            // Inner Wall
            octx.beginPath();
            octx.arc(c.gx, c.gy, rInnerWall / RESOLUTION, sAngle, eAngle, isLeft);
            octx.stroke();

            // Outer Wall
            octx.beginPath();
            octx.arc(c.gx, c.gy, rOuterWall / RESOLUTION, sAngle, eAngle, isLeft);
            octx.stroke();
        }
    }

    // Step C: Rasterize Custom Obstacles (Black 0)
    for (const obs of obstacles) {
        if (obs.type === 'rect') {
            const p1 = mapWorldToGrid(Math.min(obs.x1, obs.x2), Math.max(obs.y1, obs.y2));
            const w = Math.abs(obs.x2 - obs.x1) / RESOLUTION;
            const h = Math.abs(obs.y2 - obs.y1) / RESOLUTION;
            octx.fillRect(p1.gx, p1.gy, w, h);
        } else if (obs.type === 'circle') {
            const c = mapWorldToGrid(obs.cx, obs.cy);
            octx.beginPath();
            octx.arc(c.gx, c.gy, obs.radius / RESOLUTION, 0, Math.PI * 2);
            octx.fill();
        }
    }

    return {
        canvas: offscreen,
        width: gridWidth,
        height: gridHeight,
        resolution: RESOLUTION,
        originX: minX,
        originY: minY
    };
}

// -------------------------------------------------------------
// EXPORTERS & 1-CLICK PI 5 DEPLOYMENT (WITH INITIAL POSE)
// -------------------------------------------------------------

function exportMapPNG() {
    const grid = generateOccupancyGrid();
    if (!grid) return;

    const link = document.createElement('a');
    link.download = `track_map_${Date.now()}.png`;
    link.href = grid.canvas.toDataURL('image/png');
    link.click();
    showToast('Exported Map PNG', 'success');
}

function exportMapYAML() {
    const grid = generateOccupancyGrid();
    if (!grid) return;

    const yawRad = (robotStartPose.yaw_deg * Math.PI / 180.0).toFixed(4);
    const yamlContent = `image: track_map.png
resolution: ${grid.resolution}
origin: [${grid.originX.toFixed(3)}, ${grid.originY.toFixed(3)}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
# Initial Robot Spawn Pose (ROS 2 / Cartographer / Nav2 standard)
initial_pose:
  x: ${robotStartPose.x.toFixed(3)}
  y: ${robotStartPose.y.toFixed(3)}
  z: 0.0
  yaw: ${yawRad}
`;

    const blob = new Blob([yamlContent], { type: 'text/yaml' });
    const link = document.createElement('a');
    link.download = `track_map.yaml`;
    link.href = URL.createObjectURL(blob);
    link.click();
    showToast('Exported ROS map.yaml (with Initial Pose)', 'success');
}

function layoutData() {
    return {
        parameters: {
            tileSize: TILE_SIZE,
            trackWidth: TRACK_WIDTH,
            wallMargin: WALL_MARGIN,
            wallHeight: WALL_HEIGHT,
            bridgeHeight: BRIDGE_HEIGHT
        },
        initial_pose: {
            x: robotStartPose.x,
            y: robotStartPose.y,
            yaw_deg: robotStartPose.yaw_deg,
            yaw_rad: robotStartPose.yaw_deg * Math.PI / 180.0
        },
        blocks: trackBlocks,
        obstacles: obstacles,
        startLine: startLine
    };
}

function exportTrackJSON() {
    const data = { ...layoutData(), timestamp: Date.now() };

    const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' });
    const link = document.createElement('a');
    link.download = `track_layout_${Date.now()}.json`;
    link.href = URL.createObjectURL(blob);
    link.click();
    showToast('Saved Track JSON (with Initial Pose)', 'success');
}

// -------------------------------------------------------------
// TRACK JSON IMPORTER (LOAD SAVED TRACK)
// -------------------------------------------------------------

function onJsonFileSelected(e) {
    const file = e.target.files[0];
    if (!file) return;

    const reader = new FileReader();
    reader.onload = (event) => {
        try {
            const data = JSON.parse(event.target.result);
            const cut = loadTrackJSONData(data);
            if (cut) showToast(`Loaded. ${cut} obstacle(s) were too big and cut down`, 'error');
            else showToast('Track layout loaded successfully!', 'success');
        } catch (err) {
            alert('Failed to parse JSON track layout file: ' + err.message);
            showToast('Invalid JSON file', 'error');
        }
        // Reset file input so same file can be reloaded if needed
        e.target.value = '';
    };
    reader.readAsText(file);
}

function loadTrackJSONData(data) {
    if (!data) return 0;

    // 1. Restore Parameters if present
    if (data.parameters) {
        if (data.parameters.tileSize) {
            TILE_SIZE = parseFloat(data.parameters.tileSize) || 1.2;
            const inputTile = document.getElementById('input-tile-size');
            if (inputTile) inputTile.value = Math.round(TILE_SIZE * 1000);
        }
        if (data.parameters.trackWidth) {
            TRACK_WIDTH = parseFloat(data.parameters.trackWidth) || 1.0;
            const inputWidth = document.getElementById('input-track-width');
            if (inputWidth) inputWidth.value = Math.round(TRACK_WIDTH * 1000);
        }
        if (data.parameters.wallHeight) {
            WALL_HEIGHT = parseFloat(data.parameters.wallHeight) || 0.12;
            const inputWallH = document.getElementById('input-wall-height');
            if (inputWallH) inputWallH.value = Math.round(WALL_HEIGHT * 1000);
        }
        if (data.parameters.bridgeHeight) {
            BRIDGE_HEIGHT = parseFloat(data.parameters.bridgeHeight) || 0.32;
            document.getElementById('input-bridge-height').value = Math.round(BRIDGE_HEIGHT * 1000);
        }
        WALL_MARGIN = (TILE_SIZE - TRACK_WIDTH) / 2.0;
    }

    // 2. Restore Blocks
    if (Array.isArray(data.blocks)) {
        trackBlocks = JSON.parse(JSON.stringify(data.blocks));
    } else {
        trackBlocks = [];
    }

    // 3. Restore Obstacles
    if (Array.isArray(data.obstacles)) {
        obstacles = JSON.parse(JSON.stringify(data.obstacles));
    } else {
        obstacles = [];
    }

    // 4. Restore Start Line
    if (data.startLine) {
        startLine = JSON.parse(JSON.stringify(data.startLine));
    } else {
        startLine = null;
    }

    // 5. Restore Initial Robot Pose
    if (data.initial_pose) {
        robotStartPose.x = parseFloat(data.initial_pose.x ?? 0.60);
        robotStartPose.y = parseFloat(data.initial_pose.y) || 0.00;
        robotStartPose.yaw_deg = parseFloat(data.initial_pose.yaw_deg) || 0.0;
    }

    const cut = obstacles.filter(limitObstacle).length;
    updateParametersFromInputs();
    updateRobotPoseInputs();
    rebuildTrackBlocksGeometry();
    recenterView();
    updateStats();
    render();
    return cut;
}

// -------------------------------------------------------------
// WEBOTS 3D WORLD EXPORTER (STANDARD ENU COORDINATE SYSTEM: Z IS UP)
// -------------------------------------------------------------

// Point at fraction t (0..1) along a block, `lat` metres left of its centerline
function pointOnBlock(b, t, lat) {
    if (b.type === 'turn_left' || b.type === 'turn_right') {
        const side = b.type === 'turn_left' ? 1 : -1;
        const r = TILE_SIZE / 2.0 - side * lat;
        const angle = Math.atan2(b.startY - b.center.y, b.startX - b.center.x) + side * (Math.PI / 2.0) * t;
        return { x: b.center.x + r * Math.cos(angle), y: b.center.y + r * Math.sin(angle) };
    }
    const fwd = DIR_VECTORS[b.startHeading];
    const left = LEFT_VECTORS[b.startHeading];
    return {
        x: b.startX + fwd.x * TILE_SIZE * t + left.x * lat,
        y: b.startY + fwd.y * TILE_SIZE * t + left.y * lat
    };
}

// Road height: flat incline with a rounded foot and crest, u metres up from the foot
function rampHeight(u) {
    const slope = BRIDGE_HEIGHT / (TILE_SIZE - RAMP_BLEND);
    if (u < RAMP_BLEND) return slope * u * u / (2.0 * RAMP_BLEND);
    if (u > TILE_SIZE - RAMP_BLEND) return BRIDGE_HEIGHT - slope * (TILE_SIZE - u) ** 2 / (2.0 * RAMP_BLEND);
    return slope * (u - RAMP_BLEND / 2.0);
}

function roadHeight(b, t) {
    if (b.type === 'deck') return BRIDGE_HEIGHT;
    if (b.type === 'ramp_up') return rampHeight(t * TILE_SIZE);
    if (b.type === 'ramp_down') return rampHeight((1 - t) * TILE_SIZE);
    return 0.0;
}

// A wall strip is a list of {x, y, zb, zt} columns along one side of a block
function wallStrip(b, lat, t0, t1) {
    const length = (b.type === 'turn_left' || b.type === 'turn_right') ? Math.PI * TILE_SIZE / 4.0 : TILE_SIZE;
    const steps = Math.max(2, Math.ceil(length * (t1 - t0) / 0.04));
    const strip = [];
    for (let i = 0; i <= steps; i++) {
        const t = t0 + (t1 - t0) * (i / steps);
        const z = roadHeight(b, t);
        // The deck is open underneath; ramps are solid down to the floor
        strip.push({ ...pointOnBlock(b, t, lat), zb: b.type === 'deck' ? z - DECK_THICK : 0.0, zt: z + WALL_HEIGHT });
    }
    return strip;
}

// Wall strips of the whole track. The stretch of a wall under a deck goes into `under`,
// which the simulator hides from the ToFs while the robot is up on the bridge.
function buildWalls(crossings) {
    const walls = { left: [], right: [], underLeft: [], underRight: [] };
    const passesUnder = new Set(crossings.map(c => c.under));
    const half = TRACK_WIDTH / 2.0;
    const edge = (TILE_SIZE - TRACK_WIDTH) / 2.0 / TILE_SIZE;

    for (const b of trackBlocks) {
        for (const [lat, side, under] of [[half, walls.left, walls.underLeft], [-half, walls.right, walls.underRight]]) {
            if (passesUnder.has(b)) {
                side.push(wallStrip(b, lat, 0, edge), wallStrip(b, lat, 1 - edge, 1));
                under.push(wallStrip(b, lat, edge, 1 - edge));
            } else {
                side.push(wallStrip(b, lat, 0, 1));
            }
        }
    }
    return walls;
}

// The simulator expects the crossing at the origin with the deck running along X,
// so the whole world is moved and turned to put the first underpass there.
function worldFrame(crossings) {
    if (crossings.length === 0) return { x: 0, y: 0, h: 0 };
    return { ...blockCell(crossings[0].deck), h: crossings[0].deck.startHeading };
}

function toWorld(frame, x, y) {
    const dx = x - frame.x;
    const dy = y - frame.y;
    const [wx, wy] = [[dx, dy], [dy, -dx], [-dx, -dy], [-dy, dx]][frame.h];
    return { x: wx, y: wy };
}

// Back from the Webots world to the drawing
function fromWorld(frame, x, y) {
    const [dx, dy] = [[x, y], [-y, x], [-x, -y], [y, -x]][frame.h];
    return { x: dx + frame.x, y: dy + frame.y };
}

function faceSet(coords, indices) {
    return `IndexedFaceSet {
        coord Coordinate {
          point [ ${coords.join(', ')} ]
        }
        coordIndex [ ${indices.join(', ')} ]
      }`;
}

// Two-sided quads for a set of open wall strips
function wallFaceSet(strips, frame) {
    const bottom = [];
    const top = [];
    for (const p of strips.flat()) {
        const w = toWorld(frame, p.x, p.y);
        bottom.push(`${w.x.toFixed(4)} ${w.y.toFixed(4)} ${p.zb.toFixed(4)}`);
        top.push(`${w.x.toFixed(4)} ${w.y.toFixed(4)} ${p.zt.toFixed(4)}`);
    }
    const n = bottom.length;
    const indices = [];
    let off = 0;
    for (const strip of strips) {
        for (let i = off; i < off + strip.length - 1; i++) {
            indices.push(`${i}, ${i + 1}, ${i + 1 + n}, ${i + n}, -1`);
            indices.push(`${i}, ${i + n}, ${i + 1 + n}, ${i + 1}, -1`);
        }
        off += strip.length;
    }
    return faceSet(bottom.concat(top), indices);
}

function wallShape(strips, colorStr, frame) {
    return `    Shape {
      appearance PBRAppearance {
        baseColor ${colorStr}
        roughness 0.5
        metalness 0.1
      }
      geometry ${wallFaceSet(strips, frame)}
    }`;
}

// parts: [[strips, colour], ...]
function wallSolid(parts, name, frame, def = '') {
    return `${def ? `DEF ${def} ` : ''}Solid {
  name "${name}"
  contactMaterial "wall"
  children [
${parts.map(([strips, color]) => wallShape(strips, color, frame)).join('\n')}
  ]
  boundingObject ${wallFaceSet(parts.flatMap(([strips]) => strips), frame)}
}`;
}

// Collision: a heightfield per ramp and a box per deck tile (a triangle mesh makes the wheels
// bounce). The visible road is a separate node without collision that the ToFs do not see.
function bridgeSolids(frame) {
    const elevated = trackBlocks.filter(b => b.type === 'deck' || b.type.startsWith('ramp'));
    if (elevated.length === 0) return [];

    const width = TRACK_WIDTH + 0.03;
    const slices = Math.round(TILE_SIZE / 0.04);
    const physics = [];
    const coords = [];
    const indices = [];

    for (const b of elevated) {
        const yaw = ((b.startHeading - frame.h + 4) % 4) * (Math.PI / 2.0);
        if (b.type === 'deck') {
            const c = blockCell(b);
            const w = toWorld(frame, c.x, c.y);
            physics.push(`Pose { translation ${w.x.toFixed(4)} ${w.y.toFixed(4)} ${(BRIDGE_HEIGHT - DECK_THICK / 2.0).toFixed(4)} rotation 0 0 1 ${yaw.toFixed(6)} children [ Box { size ${TILE_SIZE.toFixed(4)} ${width.toFixed(4)} ${DECK_THICK.toFixed(4)} } ] }`);
        } else {
            const corner = pointOnBlock(b, 0, -width / 2.0);
            const w = toWorld(frame, corner.x, corner.y);
            const row = [];
            for (let i = 0; i <= slices; i++) row.push(roadHeight(b, i / slices).toFixed(5));
            physics.push(`Pose { translation ${w.x.toFixed(4)} ${w.y.toFixed(4)} 0 rotation 0 0 1 ${yaw.toFixed(6)} children [ ElevationGrid { xDimension ${slices + 1} xSpacing ${(TILE_SIZE / slices).toFixed(6)} yDimension 2 ySpacing ${width.toFixed(4)} height [ ${row.join(' ')} ${row.join(' ')} ] } ] }`);
        }

        const first = coords.length;
        for (let i = 0; i <= slices; i++) {
            const t = i / slices;
            const z = roadHeight(b, t);
            for (const zz of [z, z - DECK_THICK]) {
                for (const lat of [-width / 2.0, width / 2.0]) {
                    const p = pointOnBlock(b, t, lat);
                    const w = toWorld(frame, p.x, p.y);
                    coords.push(`${w.x.toFixed(4)} ${w.y.toFixed(4)} ${zz.toFixed(4)}`);
                }
            }
        }
        for (let i = 0; i < slices; i++) {
            // Per slice: 0 top right, 1 top left, 2 bottom right, 3 bottom left
            const a = first + 4 * i;
            const c = a + 4;
            indices.push(`${a}, ${c}, ${c + 1}, ${a + 1}, -1`);
            indices.push(`${a + 2}, ${a + 3}, ${c + 3}, ${c + 2}, -1`);
            indices.push(`${a + 2}, ${c + 2}, ${c}, ${a}, -1`);
            indices.push(`${a + 1}, ${c + 1}, ${c + 3}, ${a + 3}, -1`);
        }
    }

    return [`DEF BRIDGE_DECK_PHYSICS Solid {
  name "bridge_deck_physics"
  contactMaterial "default"
  boundingObject Group {
    children [
      ${physics.join('\n      ')}
    ]
  }
}`, `DEF BRIDGE_DECK_VISUAL Solid {
  name "bridge_deck_visual"
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 0.14 0.18 0.26
        roughness 0.75
        metalness 0.15
      }
      geometry ${faceSet(coords, indices)}
    }
  ]
}`];
}

// Initial camera: looks down at the middle of the track, from far enough to see all of it,
// with the longer side of the track across the screen
function viewpointFor(points) {
    const xs = points.map(p => p.x);
    const ys = points.map(p => p.y);
    const midX = (Math.min(...xs) + Math.max(...xs)) / 2.0;
    const midY = (Math.min(...ys) + Math.max(...ys)) / 2.0;
    const spanX = Math.max(...xs) - Math.min(...xs);
    const spanY = Math.max(...ys) - Math.min(...ys);
    const yaw = spanY > spanX ? 0.0 : Math.PI / 2.0; // look east or north
    const across = Math.max(spanX, spanY);
    const depth = Math.min(spanX, spanY);
    const pitch = 55.0 * Math.PI / 180.0;
    // Half angles of the default Webots view: horizontal, and vertical on a wide window
    const tanH = Math.tan(0.785398 / 2.0);
    const tanV = tanH / 1.6;
    const dist = 1.15 * Math.max(across / 2.0 / tanH, depth * Math.sin(pitch) / 2.0 / tanV) + depth * Math.cos(pitch) / 2.0;

    // Axis-angle of "turn by yaw, then tilt down by pitch"
    const w = Math.cos(yaw / 2) * Math.cos(pitch / 2);
    const x = -Math.sin(yaw / 2) * Math.sin(pitch / 2);
    const y = Math.cos(yaw / 2) * Math.sin(pitch / 2);
    const z = Math.sin(yaw / 2) * Math.cos(pitch / 2);
    const angle = 2.0 * Math.acos(w);
    const s = Math.sin(angle / 2.0);
    const back = dist * Math.cos(pitch);

    return {
        orientation: [x / s, y / s, z / s, angle].map(v => v.toFixed(4)).join(' '),
        position: [midX - back * Math.cos(yaw), midY - back * Math.sin(yaw), dist * Math.sin(pitch)].map(v => v.toFixed(2)).join(' ')
    };
}

function generateWebotsWBT() {
    if (trackBlocks.length === 0) {
        alert('Please build a track first before exporting to Webots!');
        return null;
    }

    const wallHeight = WALL_HEIGHT;
    const { crossings, overlaps } = analyzeLayout();
    if (overlaps > 0) {
        alert('Some tiles overlap. Only a straight passing sideways under a bridge deck may share a tile.');
        return null;
    }
    if (cursor.level === 1) {
        alert('The track ends up on the bridge. Add a ramp down (R) first.');
        return null;
    }

    const frame = worldFrame(crossings);
    const walls = buildWalls(crossings);
    const items = obstacles.map(obs => {
        if (obs.type === 'circle') {
            const c = toWorld(frame, obs.cx, obs.cy);
            return { type: 'circle', cx: c.x, cy: c.y, radius: obs.radius };
        }
        const a = toWorld(frame, obs.x1, obs.y1);
        const b = toWorld(frame, obs.x2, obs.y2);
        return { type: 'rect', x1: a.x, y1: a.y, x2: b.x, y2: b.y };
    });
    const start = toWorld(frame, robotStartPose.x, robotStartPose.y);

    // Compute bounding box for floor arena and camera viewpoint
    const points = [{ x: start.x - 2.0, y: start.y - 2.0 }, { x: start.x + 2.0, y: start.y + 2.0 }];
    for (const strip of [...walls.left, ...walls.right]) {
        for (const p of strip) points.push(toWorld(frame, p.x, p.y));
    }
    for (const obs of items) {
        if (obs.type === 'rect') {
            points.push({ x: obs.x1, y: obs.y1 }, { x: obs.x2, y: obs.y2 });
        } else {
            points.push({ x: obs.cx - obs.radius, y: obs.cy - obs.radius }, { x: obs.cx + obs.radius, y: obs.cy + obs.radius });
        }
    }
    const minX = Math.min(...points.map(p => p.x));
    const maxX = Math.max(...points.map(p => p.x));
    const minY = Math.min(...points.map(p => p.y));
    const maxY = Math.max(...points.map(p => p.y));

    const spanX = Math.max(5.0, (maxX - minX));
    const spanY = Math.max(5.0, (maxY - minY));
    const midX = (minX + maxX) / 2.0;
    const midY = (minY + maxY) / 2.0;

    const arenaW = Math.max(16, Math.ceil(spanX + 8));
    const arenaH = Math.max(16, Math.ceil(spanY + 8));
    const trackPoints = [...walls.left, ...walls.right].flat().map(p => toWorld(frame, p.x, p.y));
    const view = viewpointFor(trackPoints.concat(points.slice(2)));

    const yawRad = (robotStartPose.yaw_deg - frame.h * 90) * (Math.PI / 180.0);
    const robotRotZ = yawRad - (Math.PI / 2.0);

    const lines = [
        '#VRML_SIM R2025a utf8',
        'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"',
        'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"',
        'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"',
        'EXTERNPROTO "../protos/only_front_tofs.proto"',
        '',
        'WorldInfo {',
        '  info [',
        '    "Folkrace Modular Race Track Studio World"',
        '    "Coordinate System: ENU (East-North-Up Standard, Z is Elevation)"',
        '  ]',
        '  title "Folkrace Track World"',
        '  basicTimeStep 8.333333',
        '  optimalThreadCount 4',
        '  contactProperties [',
        '    ContactProperties {',
        '      material1 "tire"',
        '      coulombFriction [',
        '        0.8',
        '      ]',
        '      bounce 0',
        '      softERP 0.35',
        '    }',
        '    ContactProperties {',
        '      material1 "tire"',
        '      material2 "wall"',
        '      coulombFriction [',
        '        0.6',
        '      ]',
        '      bounce 0',
        '      softERP 0.3',
        '      softCFM 0.0005',
        '    }',
        '    ContactProperties {',
        '      material1 "chassis"',
        '      material2 "wall"',
        '      coulombFriction [',
        '        0.25',
        '      ]',
        '      bounce 0',
        '    }',
        '    ContactProperties {',
        '      material1 "chassis"',
        '      coulombFriction [',
        '        0.25',
        '      ]',
        '      bounce 0',
        '    }',
        '    ContactProperties {',
        '      material1 "chassis"',
        '      material2 "chassis"',
        '      coulombFriction [',
        '        0.15',
        '      ]',
        '      bounce 0.05',
        '    }',
        '    ContactProperties {',
        '      material1 "tire"',
        '      material2 "chassis"',
        '      coulombFriction [',
        '        0.25',
        '      ]',
        '      bounce 0.02',
        '    }',
        '  ]',
        '}',
        'Viewpoint {',
        `  orientation ${view.orientation}`,
        `  position ${view.position}`,
        '}',
        'TexturedBackground {',
        '  texture "dusk"',
        '}',
        'TexturedBackgroundLight {',
        '  luminosity 1.2',
        '  castShadows FALSE',
        '}',
        'DEF TRACK_FLOOR RectangleArena {',
        `  translation ${midX.toFixed(2)} ${midY.toFixed(2)} 0`,
        `  floorSize ${arenaW} ${arenaH}`,
        '  floorTileSize 1 1',
        '  floorAppearance PBRAppearance {',
        '    baseColor 0.08 0.10 0.15',
        '    roughness 0.8',
        '  }',
        '}',
        ''
    ];

    // Bridge road, then the left & right boundary walls
    lines.push(...bridgeSolids(frame));
    const red = "0.95 0.15 0.35";
    const blue = "0.20 0.60 0.95";
    lines.push(wallSolid([[walls.left, red]], "track_left_wall", frame));
    lines.push(wallSolid([[walls.right, blue]], "track_right_wall", frame));
    if (crossings.length > 0) {
        lines.push(wallSolid([[walls.underLeft, red], [walls.underRight, blue]], "underpass_crossing_walls", frame, "UNDERPASS_CROSSING_WALLS"));
    }

    // Custom Obstacles (Pillars & Boxes)
    for (let idx = 0; idx < items.length; idx++) {
        const obs = items[idx];
        if (obs.type === 'circle') {
            lines.push(`Solid {
  name "slalom_pillar_${idx}"
  contactMaterial "wall"
  translation ${obs.cx.toFixed(4)} ${obs.cy.toFixed(4)} ${(wallHeight / 2.0).toFixed(4)}
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 1.0 0.75 0.0
        roughness 0.25
        metalness 0.1
      }
      geometry Cylinder {
        height ${wallHeight.toFixed(4)}
        radius ${obs.radius.toFixed(4)}
      }
    }
  ]
  boundingObject Cylinder {
    height ${wallHeight.toFixed(4)}
    radius ${obs.radius.toFixed(4)}
  }
}`);
        } else if (obs.type === 'rect') {
            const cx = (obs.x1 + obs.x2) / 2.0;
            const cy = (obs.y1 + obs.y2) / 2.0;
            const w = Math.abs(obs.x2 - obs.x1);
            const h = Math.abs(obs.y2 - obs.y1);
            lines.push(`Solid {
  name "obstacle_box_${idx}"
  contactMaterial "wall"
  translation ${cx.toFixed(4)} ${cy.toFixed(4)} ${(wallHeight / 2.0).toFixed(4)}
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 1.0 0.45 0.0
        roughness 0.35
      }
      geometry Box {
        size ${w.toFixed(4)} ${h.toFixed(4)} ${wallHeight.toFixed(4)}
      }
    }
  ]
  boundingObject Box {
    size ${w.toFixed(4)} ${h.toFixed(4)} ${wallHeight.toFixed(4)}
  }
}`);
        }
    }

    // Start / Finish Line Floor Visual
    if (startLine || trackBlocks.length > 0) {
        const sX = startLine ? startLine.x : trackBlocks[0].startX;
        const sY = startLine ? startLine.y : trackBlocks[0].startY;
        const sH = startLine ? startLine.heading : trackBlocks[0].startHeading;
        const sYaw = (sH - frame.h) * (Math.PI / 2.0);
        const line = toWorld(frame, sX, sY);

        lines.push(`DEF START_FINISH_LINE Pose {
  translation ${line.x.toFixed(4)} ${line.y.toFixed(4)} 0.002
  rotation 0 0 1 ${sYaw.toFixed(4)}
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 0.0 1.0 0.55
        roughness 0.4
      }
      geometry Box {
        size 0.08 ${TRACK_WIDTH.toFixed(4)} 0.003
      }
    }
  ]
}`);
    }

    // Autonomous Folkrace Robot (only_front_tofs proto, front is local +Y so yaw=0 -> -pi/2)
    lines.push(`only_front_tofs {
  translation ${start.x.toFixed(4)} ${start.y.toFixed(4)} 0.0275
  rotation 0 0 1 ${robotRotZ.toFixed(4)}
  name "Folkrace"
  controller "tof_path_planner"
  supervisor TRUE
}`);

    return lines.join('\n');
}

function exportWebotsWorld() {
    const wbtContent = generateWebotsWBT();
    if (!wbtContent) return;

    const blob = new Blob([wbtContent], { type: 'text/plain' });
    const link = document.createElement('a');
    link.download = `track_world_${Date.now()}.wbt`;
    link.href = URL.createObjectURL(blob);
    link.click();
    showToast('Exported Webots .wbt World (ENU Standard)', 'success');
}

async function saveLocalBundle() {
    const grid = generateOccupancyGrid();
    if (!grid) return;

    const pngBase64 = grid.canvas.toDataURL('image/png').split(',')[1];
    const yawRad = (robotStartPose.yaw_deg * Math.PI / 180.0).toFixed(4);
    const yamlContent = `image: track_map.png
resolution: ${grid.resolution}
origin: [${grid.originX.toFixed(3)}, ${grid.originY.toFixed(3)}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
# Initial Robot Spawn Pose (ROS 2 / Nav2 standard)
initial_pose:
  x: ${robotStartPose.x.toFixed(3)}
  y: ${robotStartPose.y.toFixed(3)}
  z: 0.0
  yaw: ${yawRad}
`;

    const wbtContent = generateWebotsWBT();
    const payload = {
        png_b64: pngBase64,
        yaml: yamlContent,
        wbt: wbtContent || '',
        track_json: JSON.stringify(layoutData(), null, 2)
    };

    showToast('Saving track bundle to data/maps/...', 'success');

    try {
        const resp = await fetch('/api/save_local', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(payload)
        });

        const res = await resp.json();
        if (res.status === 'ok') {
            showToast('✓ ' + res.message, 'success');
        } else {
            showToast('Error: ' + res.message, 'error');
        }
    } catch (err) {
        showToast('Save error: ' + err.message, 'error');
    }
}

// -------------------------------------------------------------
// RACING LINE, WEBOTS TEST AND UPLOAD (done by 10_track_studio.py)
// -------------------------------------------------------------

function showJob(text, state, detail = '') {
    const status = document.getElementById('run-status');
    status.textContent = text;
    status.className = `run-status ${state}`;
    document.getElementById('run-detail').textContent = detail;
    for (const id of ['btn-test-track', 'btn-upload-map', 'btn-remove-map']) {
        document.getElementById(id).disabled = state === 'busy';
    }
}

async function startJob(endpoint) {
    let body = {};
    let frame = null;
    if (endpoint !== '/api/remove_map') {
        if (!isClosedLoop()) {
            showJob('The track has to be a closed loop first', 'failed');
            return;
        }
        const wbt = generateWebotsWBT();
        if (!wbt) return;
        body = { wbt, track_json: JSON.stringify(layoutData(), null, 2) };
        frame = worldFrame(analyzeLayout().crossings);
    }
    const layout = JSON.stringify(layoutData());

    showJob('Starting', 'busy');
    try {
        const resp = await fetch(endpoint, {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body)
        });
        const res = await resp.json();
        if (res.status !== 'ok') throw new Error(res.message);

        for (;;) {
            await new Promise(done => setTimeout(done, 500));
            const job = await (await fetch('/api/job')).json();
            if (job.line && frame) showRacingLine(job.line, frame, layout);
            if (!job.running) {
                showJob(job.step, job.ok ? 'ok' : 'failed');
                return;
            }
            showJob(`${job.step}… ${job.seconds} s`, 'busy', job.detail);
        }
    } catch (err) {
        const lost = err instanceof TypeError;
        showJob(lost ? 'The Track Studio program does not answer. Is it still running?' : err.message, 'failed');
    }
}

function showRacingLine(line, frame, layout) {
    const points = line.points.map(([x, y, v]) => {
        const p = fromWorld(frame, x, y);
        return [p.x, p.y, v];
    });
    racingLine = { layout, points };
    const speeds = points.map(p => p[2]);
    document.getElementById('speed-min').textContent = `${Math.min(...speeds).toFixed(1)} m/s`;
    document.getElementById('speed-max').textContent = `${Math.max(...speeds).toFixed(1)} m/s`;
    document.getElementById('run-speeds').style.display = 'flex';
    render();
}

function showToast(msg, type = 'success') {
    const toast = document.getElementById('toast');
    const toastMsg = document.getElementById('toast-message');
    const toastIcon = document.getElementById('toast-icon');

    toast.className = `toast show ${type}`;
    toastMsg.textContent = msg;
    toastIcon.textContent = type === 'success' ? '✓' : '⚠️';

    setTimeout(() => {
        toast.className = 'toast';
    }, 2800);
}

// Launch on DOM Load
window.addEventListener('DOMContentLoaded', init);
