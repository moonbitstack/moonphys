/* The Laboratory: paints the journal's workbench and wires controls to the
   compiled moonphys module in docs/engine/moonphys.js. No physics lives here. */
(function () {
  "use strict";

  var canvas = document.getElementById("lab-canvas");
  if (!canvas) return;
  var ctx = canvas.getContext("2d");
  var W = canvas.width;
  var H = canvas.height;
  var STEP = 1 / 60;

  var engine = null;
  var mode = "2d";
  var paused = false;
  var shape = "circle";
  var gravity = -9.8;
  var restitution = 0.55;
  var state2 = null;
  var state3 = null;
  var last = 0;
  var acc = 0;
  var lastRead = 0;
  var view2 = { s: 1, cx: W / 2, cy: H / 2, halfW: 8.2, halfH: 4.7 };
  var view3 = { s: 70, cx: W / 2, cy: H * 0.56 };

  function zh() {
    return document.documentElement.lang === "zh";
  }
  function T(en, z) {
    return zh() ? z : en;
  }

  /* Reload palette values whenever the impression changes. */
  var palette = {};
  function loadPalette() {
    var cs = getComputedStyle(document.documentElement);
    function v(name) {
      return cs.getPropertyValue(name).trim();
    }
    palette = {
      ink: v("--ink"),
      soft: v("--ink-soft"),
      faint: v("--ink-faint"),
      accent: v("--accent"),
      accent2: v("--accent-2"),
      paper: v("--paper"),
      paperHi: v("--paper-hi"),
      paperLo: v("--paper-lo"),
      rule: v("--rule")
    };
  }
  if (window.MutationObserver) {
    new MutationObserver(loadPalette).observe(document.documentElement, {
      attributes: true,
      attributeFilter: ["data-theme"]
    });
  }

  var statusEl = document.getElementById("lab-status");
  function setStatus(en, z) {
    statusEl.textContent = T(en, z);
  }
  function setLabel(el, en, z) {
    if (!el) return;
    el.setAttribute("data-en", en);
    el.setAttribute("data-zh", z);
    el.textContent = T(en, z);
  }

  var pauseBtn = document.getElementById("lab-pause");
  function syncPauseButton() {
    setLabel(pauseBtn, paused ? "Resume" : "Pause", paused ? "继续" : "暂停");
  }

  function activePairs(st) {
    return st.pairs.filter(function (p) {
      var a = st.bodies[p[0]];
      var b = st.bodies[p[1]];
      return a && b && !(a.static && b.static);
    });
  }

  function refreshReadout() {
    if (!engine) return;
    var modeOut = document.getElementById("ro-mode");
    var bodiesOut = document.getElementById("ro-bodies");
    var jointsOut = document.getElementById("ro-joints");
    var pairsOut = document.getElementById("ro-pairs");
    var hashOut = document.getElementById("ro-hash");
    var toiOut = document.getElementById("ro-toi");
    var gjkOut = document.getElementById("ro-gjk");
    var rayOut = document.getElementById("ro-ray");
    if (mode === "2d") {
      state2 = JSON.parse(engine.w2_state());
      var st = state2;
      modeOut.textContent = "World2D";
      bodiesOut.textContent = String(st.bodies.length);
      jointsOut.textContent = String(st.joints.length);
      var ap = activePairs(st);
      pairsOut.textContent = ap.length
        ? ap.length + " — " + ap.map(function (p) { return "(" + p[0] + "," + p[1] + ")"; }).join(" ")
        : "0";
      hashOut.textContent = st.hash;
      var circles = st.bodies.filter(function (b) { return !b.static && b.shape === 0; });
      if (circles.length >= 2) {
        var c1 = circles[circles.length - 2];
        var c2 = circles[circles.length - 1];
        var t = engine.w2_toi(c1.x, c1.y, c1.vx, c1.vy, c1.r, c2.x, c2.y, c2.vx, c2.vy, c2.r, 1.0);
        toiOut.textContent = t >= 0 ? "t* = " + t.toFixed(3) : "None (no hit in 1 s)";
      } else {
        toiOut.textContent = "—";
      }
      gjkOut.textContent = "—";
      rayOut.textContent = "—";
    } else {
      state3 = JSON.parse(engine.w3_state());
      var s3 = state3;
      modeOut.textContent = "World3D";
      bodiesOut.textContent = String(s3.bodies.length);
      jointsOut.textContent = "—";
      var ap3 = activePairs(s3);
      pairsOut.textContent = ap3.length
        ? ap3.length + " — " + ap3.map(function (p) { return "(" + p[0] + "," + p[1] + ")"; }).join(" ")
        : "0";
      hashOut.textContent = "— (World3D has no state_hash)";
      toiOut.textContent = "— (2D sweeps only)";
      var spheres = s3.bodies.filter(function (b) { return !b.static && b.shape === 0; });
      var floor = s3.bodies.filter(function (b) { return b.static && b.shape === 1; })[0];
      if (spheres.length && floor) {
        var sp = spheres[spheres.length - 1];
        var hit = engine.w3_probe_gjk(sp.x, sp.y, sp.z, sp.r, floor.x, floor.y, floor.z, floor.hw, floor.hh, floor.hd);
        gjkOut.textContent = hit ? "gjk_sphere_box → overlap" : "gjk_sphere_box → clear";
        var tRay = engine.w3_probe_ray(sp.x, sp.y + 3.0, sp.z, 0.0, -1.0, 0.0, sp.x, sp.y, sp.z, sp.r);
        rayOut.textContent = tRay >= 0 ? "raycast_sphere → t = " + tRay.toFixed(3) : "raycast_sphere → None";
      } else {
        gjkOut.textContent = "—";
        rayOut.textContent = "—";
      }
    }
  }

  function resetBench() {
    if (!engine) return;
    acc = 0;
    if (mode === "2d") {
      engine.w2_reset(gravity);
      var a = engine.w2_add_circle(-2.7, 2.3, 0.6, false, 1.3, restitution);
      var b = engine.w2_add_circle(-0.95, 3.0, 0.44, false, 0.9, restitution);
      engine.w2_set_velocity(b, 0.7, 0.0);
      engine.w2_add_joint(a, b, 1.75, 0.35);
      engine.w2_add_box(1.45, 2.1, 0.62, 0.46, false, 1.5, restitution);
      var c = engine.w2_add_circle(2.9, 3.1, 0.5, false, 1.0, restitution);
      engine.w2_set_velocity(c, -0.9, 0.0);
      engine.w2_add_box(3.1, 0.55, 0.52, 0.5, false, 1.2, restitution);
    } else {
      engine.w3_reset(gravity);
      engine.w3_add_sphere(-2.0, 2.6, 0.5, 0.55, false, 1.2, restitution);
      engine.w3_add_sphere(-0.7, 3.4, -0.4, 0.44, false, 0.9, restitution);
      engine.w3_add_sphere(1.1, 2.2, 0.6, 0.52, false, 1.1, restitution);
      engine.w3_add_sphere(2.3, 3.0, -0.2, 0.46, false, 0.8, restitution);
      engine.w3_add_box(0.0, -0.5, 0.0, 5.0, 0.5, 5.0, true, 0.0, 0.5);
    }
    refreshReadout();
    draw();
  }

  function bodyCount() {
    if (mode === "2d" && state2) return state2.bodies.length;
    if (mode === "3d" && state3) return state3.bodies.length;
    return 0;
  }

  function spawn2d(x, y) {
    if (!engine) return;
    if (bodyCount() >= 34) {
      setStatus("Plate full — reset to start a fresh sheet", "版面已满 —— 重置以换新纸");
      return;
    }
    var wx = Math.max(-6.5, Math.min(6.5, x));
    var wy = Math.max(0.7, Math.min(4.2, y));
    var mass = 0.8 + 0.4 * ((Math.abs(Math.round(wx * 10)) % 5) / 4);
    if (shape === "circle") {
      engine.w2_add_circle(wx, wy, 0.48, false, mass, restitution);
    } else {
      engine.w2_add_box(wx, wy, 0.5, 0.36, false, mass, restitution);
    }
    refreshReadout();
  }

  function spawn3d(x, y) {
    if (!engine) return;
    if (bodyCount() >= 30) {
      setStatus("Plate full — reset to start a fresh sheet", "版面已满 —— 重置以换新纸");
      return;
    }
    var wx = Math.max(-4.2, Math.min(4.2, x));
    var wy = Math.max(0.9, Math.min(4.4, y));
    engine.w3_add_sphere(wx, wy, 0.0, 0.48, false, 1.0, restitution);
    refreshReadout();
  }

  function linkJoint() {
    if (!engine || mode !== "2d") return;
    var st = JSON.parse(engine.w2_state());
    var dyn = st.bodies.filter(function (b) { return !b.static; });
    if (dyn.length < 2) {
      setStatus("Drop two bodies before linking a joint", "请先投放两个刚体，再连接关节");
      return;
    }
    var a = dyn[dyn.length - 2];
    var b = dyn[dyn.length - 1];
    var dx = b.x - a.x;
    var dy = b.y - a.y;
    var rest = Math.max(1.0, Math.min(2.2, Math.sqrt(dx * dx + dy * dy)));
    engine.w2_add_joint(a.id, b.id, rest, 0.4);
    refreshReadout();
    draw();
  }

  /* ---- drawing helpers ---- */

  function drawHatchRect(x, y, w, h, step, color, lw) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(x, y, w, h);
    ctx.clip();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    for (var d = x - h; d < x + w + h; d += step) {
      ctx.beginPath();
      ctx.moveTo(d, y + h);
      ctx.lineTo(d + h, y);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawHatchCircle(cx, cy, r, step, color, lw) {
    ctx.save();
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.clip();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    for (var d = cy - r - r; d < cy + r + r; d += step) {
      ctx.beginPath();
      ctx.moveTo(cx - r, d);
      ctx.lineTo(cx + r, d - r * 2 * 0.62);
      ctx.stroke();
    }
    ctx.restore();
  }

  function arrow(x1, y1, x2, y2, color, lw) {
    var dx = x2 - x1;
    var dy = y2 - y1;
    var len = Math.sqrt(dx * dx + dy * dy);
    if (len < 2) return;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = lw;
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
    var ux = dx / len;
    var uy = dy / len;
    var head = Math.min(10, len * 0.45);
    ctx.beginPath();
    ctx.moveTo(x2, y2);
    ctx.lineTo(x2 - ux * head - uy * head * 0.45, y2 - uy * head + ux * head * 0.45);
    ctx.lineTo(x2 - ux * head + uy * head * 0.45, y2 - uy * head - ux * head * 0.45);
    ctx.closePath();
    ctx.fill();
  }

  function draw2d() {
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = palette.paperHi;
    ctx.fillRect(0, 0, W, H);

    var s = Math.min(W / (view2.halfW * 2), H / (view2.halfH * 2));
    var cx = W / 2;
    var cy = H / 2;
    view2 = { s: s, cx: cx, cy: cy, halfW: view2.halfW, halfH: view2.halfH };
    function X(x) { return cx + x * s; }
    function Y(y) { return cy - y * s; }

    /* engraved grid */
    ctx.strokeStyle = palette.faint;
    ctx.globalAlpha = 0.22;
    ctx.lineWidth = 1;
    for (var gx = -8; gx <= 8; gx++) {
      ctx.beginPath();
      ctx.moveTo(X(gx), 0);
      ctx.lineTo(X(gx), H);
      ctx.stroke();
    }
    for (var gy = -5; gy <= 5; gy++) {
      ctx.beginPath();
      ctx.moveTo(0, Y(gy));
      ctx.lineTo(W, Y(gy));
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
    ctx.strokeStyle = palette.soft;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, Y(0));
    ctx.lineTo(W, Y(0));
    ctx.moveTo(X(0), 0);
    ctx.lineTo(X(0), H);
    ctx.stroke();

    if (!state2) return;
    var bodies = state2.bodies;
    var joints = state2.joints;
    var pairs = activePairs(state2);

    /* broad-phase ties */
    ctx.save();
    ctx.setLineDash([7, 6]);
    ctx.lineWidth = 1.3;
    ctx.strokeStyle = palette.soft;
    pairs.forEach(function (p) {
      var a = bodies[p[0]];
      var b = bodies[p[1]];
      if (!a || !b) return;
      ctx.beginPath();
      ctx.moveTo(X(a.x), Y(a.y));
      ctx.lineTo(X(b.x), Y(b.y));
      ctx.stroke();
    });
    ctx.restore();

    /* joints */
    joints.forEach(function (j) {
      var a = bodies[j.a];
      var b = bodies[j.b];
      if (!a || !b) return;
      ctx.strokeStyle = palette.accent2;
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(X(a.x), Y(a.y));
      ctx.lineTo(X(b.x), Y(b.y));
      ctx.stroke();
      ctx.fillStyle = palette.accent2;
      [a, b].forEach(function (q) {
        ctx.beginPath();
        ctx.arc(X(q.x), Y(q.y), 3.4, 0, Math.PI * 2);
        ctx.fill();
      });
    });

    /* bodies */
    bodies.forEach(function (b, index) {
      var px = X(b.x);
      var py = Y(b.y);
      var border = b.static ? palette.rule : palette.accent;
      ctx.lineWidth = b.static ? 1.7 : 2;
      ctx.strokeStyle = border;

      if (b.shape === 0) {
        var rr = b.r * s;
        if (b.static) {
          drawHatchCircle(px, py, rr, 7, palette.rule, 0.9);
          ctx.beginPath();
          ctx.arc(px, py, rr, 0, Math.PI * 2);
          ctx.stroke();
        } else {
          var grad = ctx.createRadialGradient(px - rr * 0.34, py - rr * 0.38, rr * 0.1, px, py, rr);
          grad.addColorStop(0, palette.paperHi);
          grad.addColorStop(0.32, palette.accent);
          grad.addColorStop(1, palette.soft);
          ctx.fillStyle = grad;
          ctx.beginPath();
          ctx.arc(px, py, rr, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
          drawHatchCircle(px, py, rr, 9, palette.paperHi, 0.55);
        }
      } else {
        var bw = b.hw * 2 * s;
        var bh = b.hh * 2 * s;
        if (b.static) {
          drawHatchRect(px - b.hw * s, py - b.hh * s, bw, bh, 8, palette.rule, 0.8);
          ctx.strokeRect(px - b.hw * s, py - b.hh * s, bw, bh);
        } else {
          ctx.fillStyle = palette.accent;
          ctx.globalAlpha = 0.26;
          ctx.fillRect(px - b.hw * s, py - b.hh * s, bw, bh);
          ctx.globalAlpha = 1;
          drawHatchRect(px - b.hw * s, py - b.hh * s, bw, bh, 9, palette.paperHi, 0.6);
          ctx.strokeRect(px - b.hw * s, py - b.hh * s, bw, bh);
        }
      }

      if (!b.static) {
        var sp = Math.sqrt(b.vx * b.vx + b.vy * b.vy);
        if (sp > 0.05) {
          arrow(px, py, px + b.vx * s * 0.16, py - b.vy * s * 0.16, palette.ink, 1.6);
        }
        ctx.fillStyle = palette.ink;
        ctx.font = "11px 'Courier Prime', monospace";
        ctx.fillText(String(index), px + 8, py - 8);
      }
    });

    /* corner ticks for the engraved plate */
    ctx.strokeStyle = palette.soft;
    ctx.lineWidth = 1.4;
    var m = 26;
    var t = 18;
    [[m, m, 1, 1], [W - m, m, -1, 1], [m, H - m, 1, -1], [W - m, H - m, -1, -1]].forEach(function (c) {
      ctx.beginPath();
      ctx.moveTo(c[0] + c[2] * t, c[1]);
      ctx.lineTo(c[0], c[1]);
      ctx.lineTo(c[0], c[1] + c[3] * t);
      ctx.stroke();
    });
  }

  function proj(x, y, z) {
    var s = view3.s;
    return {
      x: view3.cx + (x - z * 0.55) * s * 0.92,
      y: view3.cy - y * s * 0.9 + (x + z) * 0.2 * s
    };
  }

  function draw3d() {
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = palette.paperHi;
    ctx.fillRect(0, 0, W, H);

    var s = Math.min(W / 12.2, H / 8.2);
    view3 = { s: s, cx: W / 2, cy: H * 0.56 };

    /* floor plate and grid */
    var floorY = 0.0;
    var half = 5.0;
    var corners = [
      proj(-half, floorY, -half),
      proj(half, floorY, -half),
      proj(half, floorY, half),
      proj(-half, floorY, half)
    ];
    ctx.fillStyle = palette.paper;
    ctx.beginPath();
    ctx.moveTo(corners[0].x, corners[0].y);
    for (var ci = 1; ci < 4; ci++) ctx.lineTo(corners[ci].x, corners[ci].y);
    ctx.closePath();
    ctx.fill();

    ctx.strokeStyle = palette.faint;
    ctx.globalAlpha = 0.35;
    ctx.lineWidth = 1;
    for (var g = -half; g <= half; g += 1) {
      var p1 = proj(g, floorY, -half);
      var p2 = proj(g, floorY, half);
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
      var q1 = proj(-half, floorY, g);
      var q2 = proj(half, floorY, g);
      ctx.beginPath();
      ctx.moveTo(q1.x, q1.y);
      ctx.lineTo(q2.x, q2.y);
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
    ctx.strokeStyle = palette.rule;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(corners[0].x, corners[0].y);
    for (var cj = 1; cj < 4; cj++) ctx.lineTo(corners[cj].x, corners[cj].y);
    ctx.closePath();
    ctx.stroke();

    /* floor front skirts */
    ctx.strokeStyle = palette.soft;
    ctx.lineWidth = 1.2;
    var b0 = proj(-half, -1.0, half);
    var b1 = proj(half, -1.0, half);
    ctx.beginPath();
    ctx.moveTo(corners[3].x, corners[3].y);
    ctx.lineTo(b0.x, b0.y);
    ctx.lineTo(b1.x, b1.y);
    ctx.lineTo(corners[2].x, corners[2].y);
    ctx.stroke();
    drawHatchRect(
      Math.min(corners[3].x, corners[2].x),
      Math.max(corners[3].y, corners[2].y),
      Math.abs(corners[2].x - corners[3].x),
      Math.abs(b1.y - corners[2].y),
      8,
      palette.faint,
      0.7
    );

    if (!state3) return;
    var bodies = state3.bodies;
    var pairs = activePairs(state3);

    /* broad-phase ties */
    ctx.save();
    ctx.setLineDash([7, 6]);
    ctx.strokeStyle = palette.soft;
    ctx.lineWidth = 1.3;
    pairs.forEach(function (p) {
      var a = bodies[p[0]];
      var b = bodies[p[1]];
      if (!a || !b) return;
      var pa = proj(a.x, a.y, a.z);
      var pb = proj(b.x, b.y, b.z);
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.stroke();
    });
    ctx.restore();

    /* collection shadows on the floor */
    bodies.forEach(function (b) {
      if (b.static || b.shape !== 0) return;
      var foot = proj(b.x, 0.0, b.z);
      var rr = b.r * s * 0.95;
      ctx.save();
      ctx.globalAlpha = Math.max(0.05, 0.2 - Math.max(0, b.y) * 0.025);
      ctx.fillStyle = palette.ink;
      ctx.beginPath();
      ctx.ellipse(foot.x, foot.y, rr * 1.05, rr * 0.42, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    });

    /* spheres, far to near */
    var spheres = bodies.filter(function (b) { return b.shape === 0; });
    spheres.sort(function (a, b) { return a.z - b.z; });
    spheres.forEach(function (b) {
      var p = proj(b.x, b.y, b.z);
      var rr = b.r * s * 0.95;
      var grad = ctx.createRadialGradient(p.x - rr * 0.35, p.y - rr * 0.4, rr * 0.08, p.x, p.y, rr);
      if (b.static) {
        grad.addColorStop(0, palette.paperHi);
        grad.addColorStop(1, palette.soft);
      } else {
        grad.addColorStop(0, palette.paperHi);
        grad.addColorStop(0.3, palette.accent);
        grad.addColorStop(1, palette.soft);
      }
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(p.x, p.y, rr, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = b.static ? palette.rule : palette.accent;
      ctx.lineWidth = 2;
      ctx.stroke();
      /* engraved latitude and meridian arcs */
      ctx.save();
      ctx.beginPath();
      ctx.arc(p.x, p.y, rr, 0, Math.PI * 2);
      ctx.clip();
      ctx.strokeStyle = palette.paperHi;
      ctx.globalAlpha = 0.5;
      ctx.lineWidth = 0.8;
      ctx.beginPath();
      ctx.ellipse(p.x, p.y, rr, rr * 0.34, 0, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.ellipse(p.x, p.y, rr * 0.38, rr, 0, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
      if (!b.static) {
        var vel = Math.sqrt(b.vx * b.vx + b.vy * b.vy + b.vz * b.vz);
        if (vel > 0.05) {
          var p2 = proj(b.x + b.vx * 0.12, b.y + b.vy * 0.12, b.z + b.vz * 0.12);
          arrow(p.x, p.y, p2.x, p2.y, palette.ink, 1.6);
        }
        ctx.fillStyle = palette.ink;
        ctx.font = "11px 'Courier Prime', monospace";
        ctx.fillText(String(b.id), p.x + rr * 0.75, p.y - rr * 0.75);
      }
    });

    ctx.strokeStyle = palette.soft;
    ctx.lineWidth = 1.4;
    var m = 26;
    var t = 18;
    [[m, m, 1, 1], [W - m, m, -1, 1], [m, H - m, 1, -1], [W - m, H - m, -1, -1]].forEach(function (c) {
      ctx.beginPath();
      ctx.moveTo(c[0] + c[2] * t, c[1]);
      ctx.lineTo(c[0], c[1]);
      ctx.lineTo(c[0], c[1] + c[3] * t);
      ctx.stroke();
    });
  }

  function draw() {
    if (mode === "2d") draw2d();
    else draw3d();
  }

  function frame(now) {
    window.requestAnimationFrame(frame);
    if (!engine) return;
    var delta = Math.min(100, now - last);
    last = now;
    if (!paused) {
      acc += delta / 1000;
      var steps = 0;
      while (acc >= STEP && steps < 4) {
        if (mode === "2d") engine.w2_step(STEP);
        else engine.w3_step(STEP);
        acc -= STEP;
        steps++;
      }
      if (acc > 0.25) acc = 0;
      if (now - lastRead > 90) {
        lastRead = now;
        refreshReadout();
      }
    }
    draw();
  }

  /* ---- controls ---- */

  canvas.addEventListener("pointerdown", function (event) {
    if (!engine) return;
    var rect = canvas.getBoundingClientRect();
    var px = (event.clientX - rect.left) * (W / rect.width);
    var py = (event.clientY - rect.top) * (H / rect.height);
    if (mode === "2d") {
      var wx = (px - view2.cx) / view2.s;
      var wy = (view2.cy - py) / view2.s;
      spawn2d(wx, wy);
    } else {
      var wx3 = (px - view3.cx) / (view3.s * 0.92);
      var wy3 = (view3.cy - py + wx3 * 0.2 * view3.s) / (view3.s * 0.9);
      spawn3d(wx3, wy3);
    }
  });

  document.querySelectorAll("[data-lab-mode]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      var next = btn.getAttribute("data-lab-mode");
      if (next === mode) return;
      mode = next;
      document.querySelectorAll("[data-lab-mode]").forEach(function (b) {
        var on = b.getAttribute("data-lab-mode") === mode;
        b.classList.toggle("is-on", on);
        b.setAttribute("aria-selected", on ? "true" : "false");
      });
      var layout = document.querySelector(".lab-layout");
      if (layout) layout.classList.toggle("is-3d", mode === "3d");
      resetBench();
    });
  });

  document.querySelectorAll("[data-lab-shape]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      shape = btn.getAttribute("data-lab-shape");
      document.querySelectorAll("[data-lab-shape]").forEach(function (b) {
        var on = b.getAttribute("data-lab-shape") === shape;
        b.classList.toggle("is-on", on);
        b.setAttribute("aria-pressed", on ? "true" : "false");
      });
    });
  });

  var gravityInput = document.getElementById("lab-gravity");
  var gravityOut = document.getElementById("lab-gravity-out");
  var restInput = document.getElementById("lab-restitution");
  var restOut = document.getElementById("lab-restitution-out");
  gravityInput.addEventListener("input", function () {
    gravity = parseFloat(gravityInput.value);
    gravityOut.textContent = gravity.toFixed(2);
    resetBench();
  });
  restInput.addEventListener("input", function () {
    restitution = parseFloat(restInput.value);
    restOut.textContent = restitution.toFixed(2);
    resetBench();
  });

  document.getElementById("lab-drop").addEventListener("click", function () {
    if (mode === "2d") spawn2d(0.0, 3.4);
    else spawn3d(0.0, 3.6);
    draw();
  });
  document.getElementById("lab-joint").addEventListener("click", function () {
    linkJoint();
  });
  pauseBtn.addEventListener("click", function () {
    paused = !paused;
    acc = 0;
    syncPauseButton();
    setStatus(
      paused ? "Bench paused — click Resume to step again" : "Engine running at 1/60 s steps",
      paused ? "实验台已暂停 —— 点击继续以恢复推进" : "引擎正以 1/60 秒步长运行"
    );
  });
  document.getElementById("lab-reset").addEventListener("click", function () {
    resetBench();
    setStatus("Fresh sheet — drop a body from the plate", "新纸已铺 —— 点击图版投放刚体");
  });

  /* the translated status has to follow manual language switches */
  document.addEventListener("click", function (event) {
    if (event.target.closest && event.target.closest("[data-lang]")) {
      syncPauseButton();
      if (engine) setStatus("Engine running at 1/60 s steps", "引擎正以 1/60 秒步长运行");
    }
  });

  /* ---- start ---- */
  loadPalette();
  if (window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches) {
    paused = true;
  }
  syncPauseButton();
  draw();

  import("../engine/moonphys.js").then(function (mod) {
    engine = mod;
    resetBench();
    setStatus(
      paused ? "Bench paused (reduced motion) — click Resume" : "Engine loaded — click the plate to drop a body",
      paused ? "实验台已暂停（减少动态效果）—— 点击继续" : "引擎已载入 —— 点击图版投放刚体"
    );
    last = performance.now();
    window.requestAnimationFrame(frame);
  }).catch(function () {
    setStatus(
      "The laboratory engine is built by the docs workflow: run moon build --target js --release src/examples/browser and copy the output to docs/engine/moonphys.js",
      "实验台引擎由文档工作流现编：在本地运行 moon build --target js --release src/examples/browser 并把产物复制为 docs/engine/moonphys.js"
    );
  });
})();
