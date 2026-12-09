// map.js - satellite map, route planner and boat commands for gs_web.py
//
// The map is Web Mercator (the tiles' projection) drawn on a canvas. Tiles come from /tiles/z/x/y,
// which gs_web.py serves from its cache. Missing tiles fall back to coarser cached ones, then to a grid.
//
// A route is a list of waypoints, each with a margin: the corridor half-width LTP keeps the boat in on the
// leg that ends at that waypoint. The first leg starts wherever the boat is when AUTO picks the route up.
(() => {
  const $ = id => document.getElementById(id);
  const T = 256, TILE_MAX_Z = 19, MAX_Z = 21, MIN_Z = 2;
  const R = 6378137, M_PER_DEG = 111320;
  // drawn over satellite imagery (dark water and land), so these stay tuned for a dark background, not the page palette
  const COL = {
    // the boat is ALANv orange, lifted from --brand so it reads over dark imagery (with a dark outline)
    boat: '#ff7a1a', desired: '#bc8cff', track: 'rgba(255,122,26,.85)',
    draft: 'rgba(188,140,255,.28)', draftLine: '#bc8cff',
    active: 'rgba(63,185,80,.22)', activeLine: '#3fb950', activeLeg: 'rgba(63,185,80,.38)',
    warn: 'rgba(210,153,34,.14)', warnLine: 'rgba(210,153,34,.6)', text: '#e6edf3',
  };

  const FONT = '"Saira", system-ui, sans-serif';
  // the route is edited only on the Plan tab; Boat shows the same map read-only
  const editing = () => document.body.dataset.tab === 'plan';

  const store = {
    get(k, d) { try { const v = localStorage.getItem(k); return v ? JSON.parse(v) : d; } catch (e) { return d; } },
    set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch (e) { /* private window */ } },
  };

  const canvas = $('map');
  const ctx = canvas.getContext('2d');
  let W = 0, H = 0;
  let view = store.get('alanv.view', { lat: 0, lon: 0, z: 3 });
  let follow = store.get('alanv.follow', true);
  let draft = store.get('alanv.draft', { wps: [], margin: 20, arrive: 8, warning: 10 });
  let telem = null, history = [], cmds = null, modes = {}, headingModes = [], maxWps = 32;
  let selected = -1, centeredOnce = false;
  const tiles = new Map();

  // ── projection ──────────────────────────────────────────────────────────
  const world = (lat, lon, z) => {
    const n = T * 2 ** z, s = Math.sin(lat * Math.PI / 180);
    return [(lon + 180) / 360 * n, (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * n];
  };
  const unworld = (x, y, z) => {
    const n = T * 2 ** z;
    return { lat: Math.atan(Math.sinh(Math.PI * (1 - 2 * y / n))) * 180 / Math.PI, lon: x / n * 360 - 180 };
  };
  const toScreen = (lat, lon) => {
    const [x, y] = world(lat, lon, view.z), [cx, cy] = world(view.lat, view.lon, view.z);
    return [W / 2 + x - cx, H / 2 + y - cy];
  };
  const fromScreen = (sx, sy) => {
    const [cx, cy] = world(view.lat, view.lon, view.z);
    return unworld(cx + sx - W / 2, cy + sy - H / 2, view.z);
  };
  const mpp = () => 2 * Math.PI * R * Math.cos(view.lat * Math.PI / 180) / (T * 2 ** view.z);   // metres per pixel
  const distM = (a, b) => {
    const dn = (b.lat - a.lat) * M_PER_DEG, de = (b.lon - a.lon) * M_PER_DEG * Math.cos(a.lat * Math.PI / 180);
    return Math.hypot(dn, de);
  };
  const bearing = (a, b) => {
    const dn = (b.lat - a.lat) * M_PER_DEG, de = (b.lon - a.lon) * M_PER_DEG * Math.cos(a.lat * Math.PI / 180);
    return (Math.atan2(de, dn) * 180 / Math.PI + 360) % 360;
  };

  // ── tiles ───────────────────────────────────────────────────────────────
  // Decoded tiles kept in memory (~256 KB each). Above the most one frame can draw (4 layers x 120), or tiles
  // evicted mid-frame would reload forever.
  const TILE_CACHE = 500;
  const ICON_X = '<svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.75" stroke-linecap="round"><path d="M4 4l8 8M12 4l-8 8"/></svg>';
  function tile(z, x, y) {
    const key = `${z}/${x}/${y}`;
    let t = tiles.get(key);
    if (t) { tiles.delete(key); tiles.set(key, t); return t; }   // most recently drawn go to the end
    t = { img: new Image(), ok: false, failed: false };
    t.img.onload = () => { t.ok = true; draw(); if (onTile) onTile(); };
    t.img.onerror = () => { t.failed = true; };
    t.img.src = '/tiles/' + key;
    tiles.set(key, t);
    if (tiles.size > TILE_CACHE) tiles.delete(tiles.keys().next().value);   // drop the least recently drawn
    return t;
  }

  // Draws the cached tiles for view v ({lat, lon, z}) on canvas context c of w x h; true if any tile was there.
  // The main map and the System tab's GPS track (index.html) both use it.
  let onTile = null;   // the GPS track's redraw, called as its tiles arrive
  function paintTiles(c, w, h, v) {
    const tz = Math.max(0, Math.min(TILE_MAX_Z, Math.round(v.z)));
    let any = false;
    // coarse layers first, so a gap in the cache still shows something
    for (const z of [tz - 3, tz - 2, tz - 1, tz]) {
      if (z < 0) continue;
      const scale = 2 ** (v.z - z), size = T * scale, n = 2 ** z;
      const [cx, cy] = world(v.lat, v.lon, z);
      const x0 = Math.floor((cx - w / 2 / scale) / T), x1 = Math.floor((cx + w / 2 / scale) / T);
      const y0 = Math.max(0, Math.floor((cy - h / 2 / scale) / T)), y1 = Math.min(n - 1, Math.floor((cy + h / 2 / scale) / T));
      if ((x1 - x0 + 1) * (y1 - y0 + 1) > 120) continue;
      for (let x = x0; x <= x1; x++) {
        for (let y = y0; y <= y1; y++) {
          const t = tile(z, ((x % n) + n) % n, y);
          if (!t.ok) continue;
          any = true;
          c.drawImage(t.img, Math.floor(w / 2 + (x * T - cx) * scale), Math.floor(h / 2 + (y * T - cy) * scale),
                      Math.ceil(size) + 1, Math.ceil(size) + 1);
        }
      }
    }
    return any;
  }

  function drawTiles() {
    ctx.fillStyle = '#0f2a3f';
    ctx.fillRect(0, 0, W, H);
    if (!paintTiles(ctx, W, H, view)) drawGrid();
  }

  function drawGrid() {
    const m = mpp();
    const step = [5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 50000, 100000].find(s => s / m > 70) || 100000;
    const p = step / m;
    const [ox, oy] = toScreen(Math.round(view.lat * 1000) / 1000, Math.round(view.lon * 1000) / 1000);
    ctx.strokeStyle = 'rgba(139,148,158,.13)';
    ctx.lineWidth = 1;
    for (let x = ((ox % p) + p) % p; x < W; x += p) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke(); }
    for (let y = ((oy % p) + p) % p; y < H; y += p) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke(); }
    ctx.fillStyle = 'rgba(139,148,158,.6)';
    ctx.font = `13px ${FONT}`; ctx.textAlign = 'center';
    ctx.fillText('no map tiles cached here (python3 gs_web.py --prefetch LAT,LON)', W / 2, H / 2);
    ctx.textAlign = 'start';
  }

  // ── route drawing ───────────────────────────────────────────────────────
  function routePoints(wps, start) {
    return (start ? [start] : []).concat(wps);
  }

  function band(a, b, halfWidthM, style) {
    const [ax, ay] = toScreen(a.lat, a.lon), [bx, by] = toScreen(b.lat, b.lon);
    ctx.strokeStyle = style;
    ctx.lineWidth = Math.max(2, 2 * halfWidthM / mpp());
    ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
  }

  function drawRoute(r, kind, currentLeg) {
    if (!r || !r.wps.length) return;
    const start = r.start;
    const pts = routePoints(r.wps, start);
    const off = start ? 1 : 0;
    // warning zone, then corridor, then centre line
    for (let i = 1; i < pts.length; i++) {
      const wp = r.wps[i - off];
      if (r.warning > 0) band(pts[i - 1], pts[i], wp.margin + r.warning, COL.warn);
    }
    for (let i = 1; i < pts.length; i++) {
      const wp = r.wps[i - off];
      const cur = kind === 'active' && i - off === currentLeg;
      band(pts[i - 1], pts[i], wp.margin, kind === 'active' ? (cur ? COL.activeLeg : COL.active) : COL.draft);
    }
    ctx.lineWidth = 2;
    ctx.lineCap = 'butt';
    ctx.strokeStyle = kind === 'active' ? COL.activeLine : COL.draftLine;
    for (let i = 1; i < pts.length; i++) {
      const [ax, ay] = toScreen(pts[i - 1].lat, pts[i - 1].lon), [bx, by] = toScreen(pts[i].lat, pts[i].lon);
      ctx.setLineDash(i === 1 && start ? [6, 5] : []);
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
    }
    ctx.setLineDash([]);
    // waypoints: arrival circle and number
    r.wps.forEach((w, i) => {
      const [x, y] = toScreen(w.lat, w.lon);
      const rad = Math.max(7, (r.arrive || 8) / mpp());
      ctx.lineWidth = 2;
      ctx.strokeStyle = kind === 'active' ? COL.activeLine : COL.draftLine;
      ctx.fillStyle = kind === 'draft' && i === selected ? 'rgba(188,140,255,.55)' : 'rgba(13,17,23,.55)';
      ctx.beginPath(); ctx.arc(x, y, rad, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
      windHoles.push([x, y, rad + 3]);
      ctx.fillStyle = COL.text;
      ctx.font = `bold 12px ${FONT}`;
      ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText(String(i + 1), x, y);
      ctx.textAlign = 'start'; ctx.textBaseline = 'alphabetic';
    });
  }

  function drawBoat() {
    const pts = history.filter(p => p.gps_ok);
    if (pts.length > 1) {
      ctx.strokeStyle = COL.track; ctx.lineWidth = 2; ctx.beginPath();
      pts.forEach((p, i) => { const [x, y] = toScreen(p.latitude, p.longitude); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke();
    }
    const b = boatPos();
    if (!b) return;
    const [x, y] = toScreen(b.lat, b.lon);
    windHoles.push([x, y, 18]);
    const stale = document.body.classList.contains('stale');   // set by index.html when the link is not live
    if (!stale && telem.desired_heading !== 0xFFFF) {
      const a = telem.desired_heading * Math.PI / 180;
      ctx.strokeStyle = COL.desired; ctx.lineWidth = 2; ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + Math.sin(a) * 60, y - Math.cos(a) * 60); ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(telem.heading * Math.PI / 180);
    ctx.fillStyle = COL.boat; ctx.strokeStyle = '#0d1117'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(0, -14); ctx.lineTo(8, 10); ctx.lineTo(0, 5); ctx.lineTo(-8, 10); ctx.closePath();
    if (stale) { ctx.strokeStyle = COL.boat; ctx.lineWidth = 2; ctx.setLineDash([3, 2]); ctx.stroke(); }   // hollow: last known
    else { ctx.fill(); ctx.stroke(); }
    ctx.restore();
  }

  // Chart neatline: the border of a paper chart, alternating bars one interval of latitude (sides) or longitude
  // (top and bottom) long. The interval is the smallest step whose bars stay at least 24 px.
  const NEAT_W = 6, NEAT_INK = '#0d1117';
  const NEAT_STEPS = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 30, 60, 120, 300, 600];   // arc-minutes
  const neatStep = pxPerMin => NEAT_STEPS.find(s => s * pxPerMin >= 24) || NEAT_STEPS[NEAT_STEPS.length - 1];
  const fmtMin = m => m < 60 ? m + '′' : m / 60 + '°';

  function drawNeatline() {
    // a minute of longitude is the shorter of the two on screen (Mercator), so it sets the step
    const step = neatStep(T * 2 ** view.z / 21600), d = step / 60;
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(0, 0, W, NEAT_W); ctx.fillRect(0, H - NEAT_W, W, NEAT_W);
    ctx.fillRect(0, 0, NEAT_W, H); ctx.fillRect(W - NEAT_W, 0, NEAT_W, H);
    ctx.fillStyle = NEAT_INK;
    const lon0 = fromScreen(0, 0).lon, lon1 = fromScreen(W, 0).lon;
    for (let k = Math.floor(lon0 / d); k * d < lon1; k++) {
      if (k % 2) continue;
      const x0 = toScreen(view.lat, k * d)[0], x1 = toScreen(view.lat, (k + 1) * d)[0];
      ctx.fillRect(x0, 0, x1 - x0, NEAT_W); ctx.fillRect(x0, H - NEAT_W, x1 - x0, NEAT_W);
    }
    const lat0 = fromScreen(0, H).lat, lat1 = fromScreen(0, 0).lat;
    for (let k = Math.floor(lat0 / d); k * d < lat1; k++) {
      if (k % 2) continue;
      const y0 = toScreen(k * d, view.lon)[1], y1 = toScreen((k + 1) * d, view.lon)[1];
      ctx.fillRect(0, y1, NEAT_W, y0 - y1); ctx.fillRect(W - NEAT_W, y1, NEAT_W, y0 - y1);
    }
    ctx.strokeStyle = NEAT_INK; ctx.lineWidth = 1;
    ctx.strokeRect(.5, .5, W - 1, H - 1);
    ctx.strokeRect(NEAT_W + .5, NEAT_W + .5, W - 2 * NEAT_W - 1, H - 2 * NEAT_W - 1);
    return step;
  }

  function drawOverlay() {
    const bars = drawNeatline();
    const m = mpp(), x = NEAT_W + 8, y = H - NEAT_W - 8;
    const step = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000].find(s => s / m > 70) || 100000;
    const len = step / m;
    const label = `${step >= 1000 ? step / 1000 + ' km' : step + ' m'}  ·  bars ${fmtMin(bars)}`;
    ctx.font = `12px ${FONT}`;
    ctx.fillStyle = 'rgba(13,17,23,.75)';
    const plateW = Math.max(len, ctx.measureText(label).width) + 20;
    ctx.fillRect(x, y - 28, plateW, 28);
    windHoles.push([x, y - 28, plateW, 28], [W - NEAT_W - 30, H - NEAT_W - 44, 22, 22], [W - NEAT_W - 80, H - NEAT_W - 16, 76, 14]);
    ctx.strokeStyle = COL.text; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(x + 10, y - 7); ctx.lineTo(x + 10 + len, y - 7); ctx.stroke();
    ctx.fillStyle = COL.text;
    ctx.fillText(label, x + 10, y - 13);
    ctx.fillStyle = 'rgba(13,17,23,.75)';
    // north mark bottom right, above the credit: the command list covers the top right
    ctx.fillRect(W - NEAT_W - 30, H - NEAT_W - 44, 22, 22);
    ctx.fillStyle = COL.text; ctx.font = `bold 12px ${FONT}`; ctx.textAlign = 'center';
    ctx.fillText('N', W - NEAT_W - 19, H - NEAT_W - 28);
    ctx.textAlign = 'end';
    ctx.fillStyle = 'rgba(230,237,243,.7)'; ctx.font = `10px ${FONT}`;
    ctx.fillText('Imagery © Esri', W - NEAT_W - 6, H - NEAT_W - 5);
    ctx.textAlign = 'start';
  }

  // ── wind ────────────────────────────────────────────────────────────────
  // The telemetry has the vane's angle off the bow (the boat's own 4 s mean) and the heading, so the wind comes
  // from heading + ang_wind. That is apparent wind: the boat's own motion skews it toward the bow. Readings are
  // averaged as unit vectors (350° and 10° make 0°, not 180°) over the last minute. The streaks show only when
  // that minute is trustworthy; otherwise a label says why.
  const WIND_WINDOW_S = 60, WIND_MIN_READINGS = 30, WIND_MIN_R = 0.8;   // R: 1 = steady, 0.8 is a spread of about ±38°
  const VANE_AVG_S = 4, TURN_DEG = 15;   // ang_wind trails a turn by the vane's 4 s mean: skip readings that close to one
  const wrap180 = a => ((a % 360) + 540) % 360 - 180;

  // {from: deg true} or {why: text}, from history samples (gs_web.py) ending at the newest
  function windEstimate(hist) {
    const end = hist.length ? hist[hist.length - 1].t : 0;
    let i = hist.length;
    while (i > 0 && end - hist[i - 1].t < WIND_WINDOW_S) i--;
    if (hist.length - i < WIND_MIN_READINGS) {
      return { why: `${hist.length - i} readings in the last minute, needs ${WIND_MIN_READINGS}` };
    }
    const bad = { 'vane not reporting': 0, 'heading not valid': 0, 'boat turning': 0 };
    let s = 0, c = 0, n = 0;
    for (let j = i; j < hist.length; j++) {
      const p = hist[j];
      let turning = false;
      for (let k = j - 1; k >= 0 && p.t - hist[k].t <= VANE_AVG_S; k--) turning ||= Math.abs(wrap180(p.heading - hist[k].heading)) > TURN_DEG;
      if (p.wind_valid !== 3) bad['vane not reporting']++;
      else if (p.orientation_valid !== 3) bad['heading not valid']++;
      else if (turning) bad['boat turning']++;
      else { const a = (p.heading + p.ang_wind) * Math.PI / 180; s += Math.sin(a); c += Math.cos(a); n++; }
    }
    if (n < WIND_MIN_READINGS) return { why: Object.keys(bad).reduce((x, y) => bad[y] > bad[x] ? y : x) };
    const r = Math.hypot(s, c) / n;
    if (r < WIND_MIN_R) return { why: `shifting ±${Math.round(Math.sqrt(-2 * Math.log(r)) * 180 / Math.PI)}° over the last minute` };
    return { from: (Math.atan2(s, c) * 180 / Math.PI + 360) % 360 };
  }

  // Windmap streaks on their own canvas over the map, so the map isn't repainted every frame. The field is uniform
  // (one vane), so each streak is a straight run downwind: it grows out of its birth point, travels, stops, and its
  // tail catches up. A streak keeps the direction it was born with, so a shift turns the field over gradually.
  // The speed is fixed: the boat has no anemometer, so it shows direction only.
  const wcanvas = $('map-wind'), wctx = wcanvas.getContext('2d'), windMsg = $('map-wind-msg');
  const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)');
  const STREAK_SPEED = 45, STREAK_LEN = 34, STREAK_PARTS = 6, STREAK_AREA = 2600;   // px/s, px, alpha steps, px² each
  let windFrom = null, streakFrom = null, streaks = [], ww = 0, wh = 0, windRaf = 0, windLast = 0;
  // what streaks must not cross, in map pixels, set by the last paint(): [x, y, r] circles (boat, waypoints) and
  // [x, y, w, h] rects (scale bar, north mark, imagery credit)
  let windHoles = [];

  function spawn(p) {
    const a = (windFrom + 180) * Math.PI / 180;   // the way it blows
    p.x = Math.random() * ww; p.y = Math.random() * wh;
    p.dx = Math.sin(a); p.dy = -Math.cos(a);
    p.life = 80 + Math.random() * 200;   // px the head travels before it stops
    p.s = 0;
    return p;
  }

  // Reduced motion: whole streaks, still, redrawn when the direction moves
  function seed() {
    streakFrom = windFrom;
    streaks = Array.from({ length: Math.min(700, Math.round(ww * wh / STREAK_AREA)) }, () => {
      const p = spawn({});
      p.s = reduceMotion.matches ? STREAK_LEN + Math.random() * (p.life - STREAK_LEN) : Math.random() * (p.life + STREAK_LEN);
      return p;
    });
    renderStreaks();
  }

  function renderStreaks() {
    wctx.clearRect(0, 0, ww, wh);
    // a streak brightens toward its head: draw it in parts, one path per brightness for every streak at once,
    // each over a faint dark line so it still reads on pale roofs and sand, like the boat's outline
    for (let k = 0; k < STREAK_PARTS; k++) {
      wctx.beginPath();
      for (const p of streaks) {
        const head = Math.min(p.s, p.life), tail = Math.max(0, p.s - STREAK_LEN);
        const d0 = tail + (head - tail) * k / STREAK_PARTS, d1 = tail + (head - tail) * (k + 1) / STREAK_PARTS;
        if (d1 <= d0) continue;
        wctx.moveTo(p.x + p.dx * d0, p.y + p.dy * d0);
        wctx.lineTo(p.x + p.dx * d1, p.y + p.dy * d1);
      }
      const a = (k + 1) / STREAK_PARTS;
      wctx.lineWidth = 3.5; wctx.strokeStyle = `rgba(13,17,23,${(0.3 * a).toFixed(3)})`; wctx.stroke();
      wctx.lineWidth = 1.5; wctx.strokeStyle = `rgba(222,244,255,${(0.9 * a).toFixed(3)})`; wctx.stroke();
    }
    // erase the holes (a fill, not a clip, so overlapping holes stay holes); this canvas sits NEAT_W inside the map
    wctx.globalCompositeOperation = 'destination-out';
    wctx.beginPath();
    for (const [x, y, r, h] of windHoles) {
      if (h === undefined) { wctx.moveTo(x - NEAT_W + r, y - NEAT_W); wctx.arc(x - NEAT_W, y - NEAT_W, r, 0, 2 * Math.PI); }
      else wctx.rect(x - NEAT_W, y - NEAT_W, r, h);
    }
    wctx.fill();
    wctx.globalCompositeOperation = 'source-over';
  }

  // Reduced motion: still streaks turn about their own middles when the mean moves, rather than jumping to new places
  function turnStreaks() {
    const a = (windFrom + 180) * Math.PI / 180, dx = Math.sin(a), dy = -Math.cos(a);
    for (const p of streaks) {
      const mid = (Math.min(p.s, p.life) + Math.max(0, p.s - STREAK_LEN)) / 2;
      p.x += (p.dx - dx) * mid; p.y += (p.dy - dy) * mid;
      p.dx = dx; p.dy = dy;
    }
    streakFrom = windFrom;
  }

  function windFrame(now) {
    windRaf = 0;
    if (windFrom === null || !ww || reduceMotion.matches) return;
    const dt = Math.min(0.1, (now - windLast) / 1000);
    windLast = now;
    for (const p of streaks) { p.s += STREAK_SPEED * dt; if (p.s - STREAK_LEN >= p.life) spawn(p); }
    renderStreaks();
    windRaf = requestAnimationFrame(windFrame);
  }

  // rAF pauses itself in a hidden window; the System tab hides the map, which leaves the canvas 0 wide
  function windKick() {
    if (windFrom === null || !ww || reduceMotion.matches || windRaf) return;
    windLast = performance.now();
    windRaf = requestAnimationFrame(windFrame);
  }

  function windShow(est) {
    const msg = est.why ? 'Wind not shown: ' + est.why : '';
    if (windMsg.textContent !== msg) windMsg.textContent = msg;
    const was = windFrom;
    windFrom = est.why ? null : est.from;
    wcanvas.classList.toggle('on', windFrom !== null);   // fades out on the last frame drawn
    if (windFrom === null) return;
    if (was === null) seed();
    else if (reduceMotion.matches) {
      if (windFrom !== streakFrom) turnStreaks();
      renderStreaks();   // still streaks: the boat or the view may have moved the holes
    }
    windKick();
  }

  function windResize() {
    const r = wcanvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    ww = r.width; wh = r.height;
    wcanvas.width = Math.round(ww * dpr); wcanvas.height = Math.round(wh * dpr);
    wctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (windFrom !== null) { seed(); windKick(); }
  }
  new ResizeObserver(windResize).observe(wcanvas);
  reduceMotion.addEventListener('change', () => { if (windFrom !== null) { seed(); windKick(); } });

  // At most one repaint per 16 ms: tiles arrive in bursts, and each used to repaint the whole map. A timer, not
  // requestAnimationFrame, because rAF can stop firing (headless, some background states) and the map must not freeze.
  let drawQueued = false;
  function draw() {
    if (drawQueued) return;
    drawQueued = true;
    setTimeout(() => { drawQueued = false; paint(); }, 16);
  }

  function paint() {
    if (!W) return;
    windHoles = [];
    drawTiles();
    const act = activeRoute();
    drawRoute(act, 'active', telem ? telem.route_segment : -1);
    if (!sameAsActive()) drawRoute(draftRoute(), 'draft');
    drawBoat();
    drawOverlay();
    // index.html redraws the map when the link goes stale, so the wind hides with it
    windShow(!telem ? { why: 'no telemetry yet' }
      : document.body.classList.contains('stale') ? { why: 'no signal from the boat' } : windEstimate(history));
  }

  // ── data ────────────────────────────────────────────────────────────────
  function boatPos() {
    if (!telem || !(0x01 <= telem.gps_valid && telem.gps_valid < 0x10) || !(telem.latitude || telem.longitude)) return null;
    return { lat: telem.latitude, lon: telem.longitude };
  }

  function activeRoute() {
    const a = cmds && cmds.route && cmds.route.active;
    if (!a) return null;
    return { wps: a.waypoints, arrive: a.arrive_m, warning: a.warning_m, start: a.start || null };
  }

  function draftRoute() {
    return { wps: draft.wps, arrive: draft.arrive, warning: draft.warning, start: boatPos() };
  }

  function sameAsActive() {
    const a = activeRoute();
    if (!a || a.wps.length !== draft.wps.length || a.arrive !== draft.arrive || a.warning !== draft.warning) return false;
    return a.wps.every((w, i) => Math.abs(w.lat - draft.wps[i].lat) < 1e-7 && Math.abs(w.lon - draft.wps[i].lon) < 1e-7
                                  && w.margin === draft.wps[i].margin);
  }

  function saveDraft() { store.set('alanv.draft', draft); renderRoute(); draw(); }
  function saveView() { store.set('alanv.view', view); }

  // ── interaction ─────────────────────────────────────────────────────────
  let drag = null;
  const hitWaypoint = (sx, sy) => {
    for (let i = draft.wps.length - 1; i >= 0; i--) {
      const [x, y] = toScreen(draft.wps[i].lat, draft.wps[i].lon);
      if (Math.hypot(sx - x, sy - y) <= Math.max(12, (draft.arrive || 8) / mpp())) return i;
    }
    return -1;
  };
  const pos = ev => { const r = canvas.getBoundingClientRect(); return [ev.clientX - r.left, ev.clientY - r.top]; };

  canvas.addEventListener('pointerdown', ev => {
    if (ev.button !== 0) return;
    const [x, y] = pos(ev);
    const i = editing() ? hitWaypoint(x, y) : -1;
    drag = { x, y, moved: false, wp: i, start: { ...view } };
    try { canvas.setPointerCapture(ev.pointerId); } catch (e) { /* synthetic event */ }
    canvas.focus();
  });
  canvas.addEventListener('pointermove', ev => {
    if (!drag) {
      const [x, y] = pos(ev);
      canvas.style.cursor = !editing() ? 'move' : hitWaypoint(x, y) >= 0 ? 'grab' : 'crosshair';
      return;
    }
    const [x, y] = pos(ev);
    if (Math.hypot(x - drag.x, y - drag.y) > 4) drag.moved = true;
    if (!drag.moved) return;
    if (drag.wp >= 0) {
      const p = fromScreen(x, y);
      draft.wps[drag.wp].lat = p.lat; draft.wps[drag.wp].lon = p.lon;
      selected = drag.wp;
      renderRoute(); draw();
    } else {
      const [cx, cy] = world(drag.start.lat, drag.start.lon, view.z);
      const c = unworld(cx - (x - drag.x), cy - (y - drag.y), view.z);
      view.lat = c.lat; view.lon = c.lon;
      setFollow(false);
      draw();
    }
  });
  canvas.addEventListener('pointerup', ev => {
    if (!drag) return;
    const [x, y] = pos(ev);
    if (drag.wp >= 0) {
      selected = drag.wp;
      if (drag.moved) saveDraft(); else { renderRoute(); draw(); }
    } else if (!drag.moved && editing()) {
      if (draft.wps.length >= maxWps) { status(`at most ${maxWps} waypoints`, true); }
      else {
        const p = fromScreen(x, y);
        draft.wps.push({ lat: p.lat, lon: p.lon, margin: draft.margin });
        selected = draft.wps.length - 1;
        saveDraft();
      }
    } else if (drag.moved) {
      saveView();
    }
    drag = null;
  });
  // the browser took the gesture, capture was lost, or the window lost focus: end the drag where it is
  const cancelDrag = () => {
    if (!drag) return;
    if (drag.moved) { if (drag.wp >= 0) saveDraft(); else saveView(); }
    drag = null;
  };
  canvas.addEventListener('pointercancel', cancelDrag);
  canvas.addEventListener('lostpointercapture', cancelDrag);
  window.addEventListener('blur', cancelDrag);
  canvas.addEventListener('contextmenu', ev => {
    const [x, y] = pos(ev);
    const i = editing() ? hitWaypoint(x, y) : -1;
    if (i < 0) return;
    ev.preventDefault();
    removeWp(i);
  });
  canvas.addEventListener('keydown', ev => {
    if ((ev.key === 'Delete' || ev.key === 'Backspace') && selected >= 0 && editing()) { ev.preventDefault(); removeWp(selected); }
  });
  canvas.addEventListener('wheel', ev => {
    ev.preventDefault();
    const [x, y] = pos(ev);
    const before = fromScreen(x, y);
    view.z = Math.max(MIN_Z, Math.min(MAX_Z, view.z - Math.sign(ev.deltaY) * 0.5));
    // keep the point under the cursor where it is
    const [px, py] = world(before.lat, before.lon, view.z);
    const c = unworld(px - (x - W / 2), py - (y - H / 2), view.z);
    view.lat = c.lat; view.lon = c.lon;
    if (follow && boatPos()) setFollow(false);
    saveView(); draw();
  }, { passive: false });

  function removeWp(i) {
    draft.wps.splice(i, 1);
    selected = Math.min(selected, draft.wps.length - 1);
    saveDraft();
  }

  function setFollow(on) {
    follow = on;
    $('map-follow').checked = on;
    store.set('alanv.follow', on);
  }

  function centerOn(lat, lon, z) {
    view.lat = lat; view.lon = lon;
    if (z) view.z = z;
    saveView(); draw();
  }

  function fit() {
    const pts = draft.wps.slice();
    const b = boatPos();
    if (b) pts.push(b);
    const a = activeRoute();
    if (a) pts.push(...a.wps);
    if (!pts.length) return;
    const lat0 = Math.min(...pts.map(p => p.lat)), lat1 = Math.max(...pts.map(p => p.lat));
    const lon0 = Math.min(...pts.map(p => p.lon)), lon1 = Math.max(...pts.map(p => p.lon));
    const span = Math.max(distM({ lat: lat0, lon: lon0 }, { lat: lat1, lon: lon0 }),
                          distM({ lat: lat0, lon: lon0 }, { lat: lat0, lon: lon1 }) * H / W, 60);
    const z = Math.log2(2 * Math.PI * R * Math.cos((lat0 + lat1) / 2 * Math.PI / 180) * H / (T * span * 1.5));
    setFollow(false);
    centerOn((lat0 + lat1) / 2, (lon0 + lon1) / 2, Math.max(MIN_Z, Math.min(MAX_Z, z)));
  }

  $('map-follow').checked = follow;
  $('map-follow').onchange = () => { setFollow($('map-follow').checked); const b = boatPos(); if (follow && b) centerOn(b.lat, b.lon); };
  $('map-center').onclick = () => { const b = boatPos(); if (b) { setFollow(true); centerOn(b.lat, b.lon, Math.max(view.z, 17)); } else status('no GPS fix from the boat yet', true, 'map-msg'); };
  $('map-fit').onclick = fit;
  $('map-locate').onclick = () => {
    if (!navigator.geolocation) return status('this browser has no location', true, 'map-msg');
    navigator.geolocation.getCurrentPosition(p => { setFollow(false); centerOn(p.coords.latitude, p.coords.longitude, 17); },
                                             e => status('location: ' + e.message, true, 'map-msg'), { timeout: 8000 });
  };

  // ── route panel ─────────────────────────────────────────────────────────
  const num = (id, lo, hi) => { const v = Math.round(Number($(id).value)); return Number.isFinite(v) ? Math.max(lo, Math.min(hi, v)) : lo; };

  function renderRoute() {
    $('rt-margin').value = draft.margin;
    $('rt-arrive').value = draft.arrive;
    $('rt-warning').value = draft.warning;
    const b = boatPos();
    let prev = b, total = 0;
    $('rt-list').innerHTML = draft.wps.map((w, i) => {
      const d = prev ? distM(prev, w) : null;
      const brg = prev ? bearing(prev, w) : null;
      if (d !== null) total += d;
      prev = w;
      return `<div class="wp${i === selected ? ' sel' : ''}" data-i="${i}">
        <span class="n">${i + 1}</span>
        <span class="dim">${d === null ? '–' : Math.round(d) + ' m'} ${brg === null ? '' : Math.round(brg) + '°'}</span>
        <label>± <input type="number" min="1" max="255" value="${w.margin}" data-margin="${i}"> m</label>
        <button class="icon" data-del="${i}" title="Remove waypoint ${i + 1}" aria-label="Remove waypoint ${i + 1}">${ICON_X}</button></div>`;
    }).join('') || '<div class="dim">Click the map to add waypoints. Drag to move one, right-click to remove.</div>';
    const n = draft.wps.length;
    $('rt-total').textContent = n ? `${n} waypoint${n === 1 ? '' : 's'}, ${Math.round(total)} m${b ? ' from the boat' : ''}` : '';
    $('rt-list').querySelectorAll('[data-margin]').forEach(inp => inp.onchange = () => {
      draft.wps[+inp.dataset.margin].margin = Math.max(1, Math.min(255, Math.round(+inp.value) || 1));
      saveDraft();
    });
    $('rt-list').querySelectorAll('[data-del]').forEach(btn => btn.onclick = () => removeWp(+btn.dataset.del));
    // route status: depends only on the boat's route and this plan, so it follows edits even with the boat quiet
    const a = activeRoute(), an = a ? a.wps.length : 0;
    put('rs-route', !a ? 'none' : `${an} waypoint${an === 1 ? '' : 's'}, ${sameAsActive() ? 'this plan' : 'not this plan'}`);
    markProgress();
    $('rt-list').querySelectorAll('.wp').forEach(row => row.onclick = ev => {
      if (ev.target.tagName === 'INPUT' || ev.target.tagName === 'BUTTON') return;
      selected = +row.dataset.i; renderRoute(); draw();
    });
    const same = sameAsActive();
    $('rt-state').textContent = !draft.wps.length ? '' : same ? 'this is the route the boat has' : 'not sent yet';
    $('rt-state').className = 'state ' + (same ? 'ok' : 'warn');
  }

  $('rt-margin').onchange = () => { draft.margin = num('rt-margin', 1, 255); saveDraft(); };
  $('rt-arrive').onchange = () => { draft.arrive = num('rt-arrive', 1, 255); saveDraft(); };
  $('rt-warning').onchange = () => { draft.warning = num('rt-warning', 0, 255); saveDraft(); };
  $('rt-margin-all').onclick = () => { draft.margin = num('rt-margin', 1, 255); draft.wps.forEach(w => w.margin = draft.margin); saveDraft(); };
  $('rt-clear').onclick = () => { if (!draft.wps.length || confirm('Remove every waypoint from the plan?')) { draft.wps = []; selected = -1; saveDraft(); } };
  $('rt-load').onclick = () => {
    const a = cmds && cmds.route && cmds.route.active;
    if (!a) return status('the boat has no route from this session', true);
    draft = { wps: a.waypoints.map(w => ({ ...w })), margin: draft.margin, arrive: a.arrive_m, warning: a.warning_m };
    saveDraft();
  };
  $('rt-send').onclick = () => sendRoute(false);
  $('rt-send-auto').onclick = () => sendRoute(true);

  async function post(path, body) {
    try {
      const r = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
      const d = await r.json();
      if (!d.ok) status(d.error || 'failed', true);
      return d;
    } catch (e) { status('ground station not reachable', true); return { ok: false }; }
  }

  async function sendRoute(auto) {
    if (!draft.wps.length) return status('add waypoints first', true);
    if (auto && !confirm(`Send ${draft.wps.length} waypoints and switch the boat to AUTO?\nLeg 1 starts where the boat is now.`)) return;
    const d = await post('/route', { waypoints: draft.wps, arrive_m: draft.arrive, warning_m: draft.warning, auto });
    if (d.ok) status(`sending route: ${d.commands} commands, CRC ${d.crc.toString(16).toUpperCase().padStart(4, '0')}`);
  }

  // route messages sit in the Plan panel; map-tool messages (map-msg) on the map, gone after a few seconds
  function status(text, bad, id = 'rt-msg') {
    const el = $(id);
    el.textContent = text; el.className = bad ? 'bad' : 'dim';
    if (id === 'map-msg') setTimeout(() => { if (el.textContent === text) el.textContent = ''; }, 4000);
  }

  // ── modes and heading ───────────────────────────────────────────────────
  // SAFE lives in the header (and Esc), away from AUTO
  const MODE_BUTTONS = [['STANDBY', 'Standby'], ['AUTO', 'Auto (route)'], ['FULL_MAN', 'Manual'],
                        ['SEMI_RUDDER_AUTO_SAIL', 'Hold heading']];
  $('md-btns').innerHTML = MODE_BUTTONS.map(([m, l]) => `<button data-mode="${m}">${l}</button>`).join('');
  $('md-btns').querySelectorAll('[data-mode]').forEach(b => b.onclick = () => {
    const m = b.dataset.mode;
    if (m === 'AUTO' && !(cmds && cmds.route && cmds.route.active) && !confirm('The boat has no route from this session. AUTO without a route holds the current heading. Switch anyway?')) return;
    post('/mode', { mode: m });
  });
  $('hd-send').onclick = () => {
    const v = Number($('hd-input').value);
    if (!Number.isFinite(v) || v < 0 || v > 359) return status('heading must be 0 to 359', true);
    if (telem && !headingModes.includes(telem.mode)) status('the boat only takes a heading in a semi rudder mode (Hold heading)', true);
    post('/heading', { deg: Math.round(v) });
  };
  $('q-cancel').onclick = () => post('/cancel');
  $('q-hb').onchange = () => post('/heartbeat', { on: $('q-hb').checked });

  // ── status panel ────────────────────────────────────────────────────────
  let lastNav = null;
  // LTP's NavState_e in words; gs_web.py keeps the firmware's names for logs and plots
  const NAV_SHOWN = { 0: 'off', 1: 'straight to the waypoint', 2: 'upwind, port tack', 3: 'upwind, starboard tack',
                      4: 'tacking', 5: 'arrived', 6: 'fault, not steering', 0x0F: 'not running on the boat' };
  const navText = t => NAV_SHOWN[t.nav_state] ?? t.nav_state_name;
  function renderBoat() {
    const t = telem;
    if (!t) return;
    const active = activeRoute(), n = active ? active.wps.length : 0;
    // break chances after the underscores, so a long mode name (SEMI_RUDDER_AUTO_SAIL) wraps instead of overflowing
    put('bt-mode', t.mode_name.replace(/_/g, '_\u200b'), 'mode-' + t.mode_name.toLowerCase());
    const inRoute = active && t.mode_name === 'AUTO';
    put('bt-leg', active ? `${Math.min(t.route_segment + 1, n)} of ${n}` : 'no route');
    if (inRoute) {
      const wp = active.wps[Math.min(t.route_segment, n - 1)];
      const lim = wp.margin, d = t.drift_distance;
      put('bt-drift', `${d > 0 ? '+' : ''}${d} m ${d > 0 ? 'stbd' : d < 0 ? 'port' : ''}`,
          Math.abs(d) > lim ? 'bad' : Math.abs(d) > 0.8 * lim ? 'warn' : '');
      const b = boatPos();
      put('bt-dist', b ? `${Math.round(distM(b, wp))} m, ${Math.round(bearing(b, wp))}°` : '–');
    } else {
      put('bt-drift', '–', '');
      put('bt-dist', '–');
    }
    put('bt-dhdg', t.desired_heading === 0xFFFF ? 'none' : t.desired_heading + '°');
    if (t.nav_state_name !== undefined) {
      // LTP goes IDLE once the boat leaves AUTO, so keep the last state it had in AUTO: that is why it stopped
      if (t.mode_name === 'AUTO' && t.nav_state !== 0) lastNav = navText(t);
      let s = navText(t);
      if (t.nav_corridor) s += ', left the corridor';
      if (t.nav_tack_slow) s += ', slow tack';
      if (t.mode_name !== 'AUTO' && lastNav) s += ` (last in AUTO: ${lastNav})`;
      else if (t.nav_state === 0) s += ' (not in AUTO, or no route)';
      put('bt-nav', s, (t.nav_corridor || t.nav_state === 6) ? 'bad' : t.nav_tack_slow ? 'warn' : '');
    }
    put('bt-hdg', t.heading + '°');
    // the live mode's button is marked, so you can see what you would be leaving before pressing another
    $('md-btns').querySelectorAll('[data-mode]').forEach(b => b.setAttribute('aria-pressed', b.dataset.mode === t.mode_name));
    // Plan tab: where the boat is on its route. A finished route sends the boat to SAFE, so that reads "not in AUTO".
    const up = cmds && cmds.route && cmds.route.upload;
    const [st, cls] = up ? [`UPLOADING ${up.done}/${up.total}`, 'warn']
      : !active ? ['NO ROUTE ON THE BOAT', 'idle']
      : inRoute ? [`SAILING LEG ${Math.min(t.route_segment + 1, n)} OF ${n}`, 'ok']
      : ['ROUTE LOADED, NOT IN AUTO', 'warn'];
    put('rs-state', st, 'state ' + cls);
    markProgress();
  }

  // While the plan is the route the boat is sailing, its list fades the waypoints already reached and outlines the next
  function markProgress() {
    const t = telem, on = !!t && t.mode_name === 'AUTO' && sameAsActive();
    $('rt-list').querySelectorAll('.wp').forEach((r, i) => {
      r.classList.toggle('done', on && i < t.route_segment);
      r.classList.toggle('next', on && i === t.route_segment);
      r.title = !on ? '' : i < t.route_segment ? 'reached' : i === t.route_segment ? 'the boat is sailing to this one' : '';
    });
  }

  function renderCmds() {
    if (!cmds) return;
    const up = cmds.route && cmds.route.upload;
    $('rt-upload').innerHTML = up
      ? `<div class="bar"><i style="width:${Math.round(100 * up.done / up.total)}%"></i></div><span>${up.status} (${up.done}/${up.total})</span>`
      : '';
    $('q-list').innerHTML = cmds.log.slice(0, 14).map(c => {
      const cls = c.status === 'ok' ? 'ok' : c.status === 'failed' || c.status === 'gave up' ? 'bad' : c.status === 'cancelled' ? 'dim' : 'warn';
      const time = new Date(c.t * 1000).toLocaleTimeString([], { hour12: false });
      return `<div><span class="dim">${time}</span> ${c.label} <span class="dim">${c.seq === null ? '' : '#' + c.seq}${c.tries > 1 ? ' ×' + c.tries : ''}</span> <b class="${cls}">${c.result && c.status !== 'ok' ? c.result : c.status}</b></div>`;
    }).join('') || '<div class="dim">no commands sent</div>';
    $('q-count').textContent = cmds.queued ? `${cmds.queued} waiting` : '';
    renderRoute();
  }

  // ── hooks for index.html ────────────────────────────────────────────────
  function resize() {
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    W = r.width; H = r.height;
    canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    paint();   // resizing cleared the canvas: repaint now, not next frame
  }
  new ResizeObserver(resize).observe(canvas);

  window.MAP = {
    draw, world, COL, windEstimate,
    tiles(c, w, h, v, redraw) { onTile = redraw; return paintTiles(c, w, h, v); },
    snapshot(d) {
      modes = d.modes || {}; headingModes = d.heading_modes || []; maxWps = (d.limits && d.limits.waypoints) || 32;
      history = d.history || []; cmds = d.cmds || null; telem = d.telem;
      if (d.link) $('q-hb').checked = d.link.heartbeat;
      this.telem(d.telem);
      renderCmds();
    },
    telem(t, sample) {
      telem = t;
      if (sample) { history.push(sample); if (history.length > 600) history.shift(); }
      const b = boatPos();
      if (b && (follow || !centeredOnce)) {
        if (!centeredOnce && !follow && draft.wps.length) { centeredOnce = true; }
        else { centeredOnce = true; view.lat = b.lat; view.lon = b.lon; if (view.z < 15) view.z = 17; saveView(); }
      }
      renderBoat();
      draw();
    },
    cmds(c) { cmds = c; renderCmds(); renderBoat(); draw(); },
  };

  renderRoute();
  resize();
})();
