/* scenes.js — comportament de cada escena. Xifres: sempre de window.DATA (build_data.py). */
(function () {
  "use strict";
  var E = window.ENGINE, D = window.DATA || {}, M = window.MEDIA || {};
  var root = document.documentElement;
  var LANG = (root.lang || "en").toLowerCase().slice(0, 2);
  var IS_CA = LANG === "ca";
  var BASE = window.ASSET_BASE || "";
  function asset(p) {
    return (BASE && p && !/^(https?:|\/|\.\.\/)/.test(p)) ? BASE + p : p;
  }

  function num(k) {
    var e = D[k];
    if (!e) throw new Error("falta la dada " + k);
    return typeof e.v === "number" ? e.v : parseFloat(String(e.v).replace(/\./g, "").replace(",", "."));
  }

  /* ---------------------------------------------------------------- reproductor de seqüències (canvas) */
  function SeqPlayer(canvas, cfg) {
    this.c = canvas;
    this.ctx = canvas.getContext && canvas.getContext("2d");
    this.layers = (cfg.layers || []).map(function (l) { return { frames: l.frames, imgs: [] }; });
    this.map = parseMap(canvas.getAttribute("data-map") || "0:0 1:0");
    var fm = (canvas.getAttribute("data-fmap") || "0 1").split(/\s+/).map(parseFloat);
    this.fa = fm[0]; this.fb = fm[1];
    this.loaded = false;
    this.last = null;
  }
  function parseMap(s) {
    return s.trim().split(/\s+/).map(function (kv) { var a = kv.split(":"); return [parseFloat(a[0]), parseFloat(a[1])]; });
  }
  function interp(map, p) {
    if (p <= map[0][0]) return map[0][1];
    for (var i = 1; i < map.length; i++) {
      if (p <= map[i][0]) {
        var t = (p - map[i - 1][0]) / (map[i][0] - map[i - 1][0]);
        t = t * t * (3 - 2 * t);
        return map[i - 1][1] + t * (map[i][1] - map[i - 1][1]);
      }
    }
    return map[map.length - 1][1];
  }
  SeqPlayer.prototype.img = function (li, fi) {
    var L = this.layers[li];
    if (!L) return null;
    fi = Math.max(0, Math.min(L.frames.length - 1, fi));
    var im = L.imgs[fi];
    if (!im) {
      var self = this;
      im = L.imgs[fi] = new Image();
      im.decoding = "async";
      im.onerror = function () { if (!self.broken) { self.broken = true; if (self.onbroken) self.onbroken(); } };
      im.src = asset(L.frames[fi]);
    }
    return im.complete && im.naturalWidth ? im : null;
  };
  SeqPlayer.prototype.preload = function () {
    if (this.loaded) return;
    this.loaded = true;
    var self = this;
    this.layers.forEach(function (L, li) { L.frames.forEach(function (_, fi) { self.img(li, fi); }); });
  };
  SeqPlayer.prototype.resize = function () {
    var dpr = Math.min(window.devicePixelRatio || 1, 1.5);
    var w = Math.round(this.c.clientWidth * dpr), h = Math.round(this.c.clientHeight * dpr);
    if (w && h && (this.c.width !== w || this.c.height !== h)) { this.c.width = w; this.c.height = h; this.last = null; }
  };
  SeqPlayer.prototype.drawImg = function (im, alpha) {
    var cw = this.c.width, ch = this.c.height, s = Math.min(cw / im.naturalWidth, ch / im.naturalHeight);
    var w = im.naturalWidth * s, h = im.naturalHeight * s;
    this.ctx.globalAlpha = alpha;
    this.ctx.drawImage(im, (cw - w) / 2, (ch - h) / 2, w, h);
  };
  SeqPlayer.prototype.update = function (p) {
    if (!this.ctx || !this.layers.length) return;
    this.resize();
    var L = Math.max(0, Math.min(this.layers.length - 1, interp(this.map, p)));
    var i = Math.floor(L), t = L - i;
    var fp = E.lin(p, this.fa, this.fb);
    var n = this.layers[i].frames.length;
    var fi = Math.round(fp * (n - 1));
    var key = i + ":" + fi + ":" + t.toFixed(3);
    if (key === this.last) return;
    var a = this.img(i, fi), b = t > 0.001 ? this.img(i + 1, Math.round(fp * (this.layers[Math.min(i + 1, this.layers.length - 1)].frames.length - 1))) : null;
    if (!a) return;                      // encara no carregat: es manté el darrer fotograma
    this.ctx.clearRect(0, 0, this.c.width, this.c.height);
    this.drawImg(a, 1);
    if (b) this.drawImg(b, t);
    this.ctx.globalAlpha = 1;
    this.last = key;
  };

  function seqScene(name) {
    var player = null;
    return {
      init: function (el) {
        var c = el.querySelector("canvas.seq");
        var cfg = M[c.getAttribute("data-seq")];
        if (!cfg || !c.getContext) { root.classList.add("no-canvas"); return; }
        if (cfg.map) c.setAttribute("data-map", cfg.map);      // abans de crear el reproductor (el llegeix al constructor)
        if (cfg.fmap) c.setAttribute("data-fmap", cfg.fmap);
        player = new SeqPlayer(c, cfg);
        // S12e: si falta algun fotograma, imatge fixa de reserva en lloc d'un canvas buit o a mitges
        player.onbroken = function () { c.closest(".fig").classList.add("seq-broken"); };
        if (cfg.bg === "white" || cfg.bg === "paper") {
          var fig = c.closest(".fig");
          fig.classList.remove("fig--render"); fig.classList.add("fig--paper");
        }
        var cap = el.querySelector(".seq__cap");
        if (cap && cfg.cap) cap.hidden = false;                 // diu quina malla es veu a la imatge
        player.preload();
        var tries = 0, kick = function () {           // primer dibuix quan carreguin les imatges
          player.last = null; player.update(E.progress(el));
          if (!player.last && tries++ < 40) setTimeout(kick, 100);
        };
        kick();
      },
      update: function (el, p) {
        if (player) player.update(p);
        if (name === "mec") {
          var bar = el.querySelector("[data-bar]");
          if (bar) bar.style.width = (p >= 0.5 ? num(bar.getAttribute("data-bar")) : 0) + "%";
        }
      },
      visible: function (el, on) { if (on && player) player.preload(); }
    };
  }
  E.scenes.mec = seqScene("mec");
  E.scenes.ansys = seqScene("ansys");

  /* ---------------------------------------------------------------- hero: LIL → BIG + zoom per la «O» */
  E.scenes.hero = (function () {
    var word, w1, mask, oEl, video, origin = null, fitted = false;
    function fit() {
      var st = word.style.fontStretch, txt = w1.textContent;
      word.style.fontStretch = "125%";
      word.style.fontSize = "100px";
      w1.textContent = "BIG";
      var w = word.getBoundingClientRect().width || 1;
      word.style.fontSize = Math.floor((window.innerWidth * 0.9) / w * 100) + "px";
      word.style.fontStretch = st; w1.textContent = txt;
      origin = null; fitted = true;
    }
    function measureOrigin() {
      var prev = mask.style.transform;
      mask.style.transform = "none";
      word.style.fontStretch = "125%";
      var r = oEl.getBoundingClientRect(), m = mask.getBoundingClientRect();
      origin = (r.left - m.left + r.width * 0.12) + "px " + (r.top - m.top + r.height * 0.5) + "px";
      mask.style.transformOrigin = origin;
      mask.style.transform = prev;
    }
    return {
      init: function (el) {
        word = el.querySelector("#heroWord"); w1 = el.querySelector("#heroW1");
        mask = el.querySelector("#heroMask"); oEl = el.querySelector("#heroO"); video = el.querySelector("#heroVideo");
        if (M.hero && M.hero.video && video) {
          video.setAttribute("poster", asset(M.hero.poster));
        }
        if (video) video.addEventListener("error", function () { video.removeAttribute("autoplay"); }, true);
        var go = function () { fit(); E.refresh(); };
        if (document.fonts && document.fonts.ready) document.fonts.ready.then(go); else go();
        window.addEventListener("resize", function () { fitted = false; });
      },
      update: function (el, p) {
        if (!fitted) fit();
        var s = E.smooth(p, 0.03, 0.26);
        word.style.fontStretch = (62 + 63 * s).toFixed(1) + "%";
        w1.textContent = p >= 0.12 ? "BIG" : "LIL";
        var z = E.lin(p, 0.3, 0.62);
        if (z > 0 && !origin) measureOrigin();
        mask.style.transform = z > 0 ? "scale(" + Math.pow(70, z * z).toFixed(3) + ")" : "none";
        var mo = 1 - E.smooth(p, 0.56, 0.64);
        mask.style.opacity = mo.toFixed(3);
        if (video) video.style.filter = mo > 0.01 ? "brightness(" + (1 + 0.9 * mo).toFixed(2) + ") saturate(1.15)" : "";
      },
      visible: function (el, on) {
        if (!video) return;
        if (on && !E.calm) { var pr = video.play(); if (pr && pr.catch) pr.catch(function () {}); }
        else video.pause();
      },
      calm: function (el, on) { if (video) { if (on) video.pause(); else if (E.progress(el) < 1) video.play(); } }
    };
  })();

  /* ---------------------------------------------------------------- clips en bucle (quan arribin) */
  function clipScene(base) {
    var shown = false;
    return {
      init: function (el) {
        [].slice.call(el.querySelectorAll("video[data-clip]")).forEach(function (v) {
          var c = M.clips && M.clips[v.getAttribute("data-clip")];
          if (c) {
            v.src = asset(c.video); if (c.poster) v.poster = asset(c.poster);
            var sib = v.parentNode.querySelector("img.shot");
            if (sib) sib.setAttribute("data-clip-covered", "1");
          }
        });
        if (base && base.init) base.init(el);
      },
      update: base && base.update,
      visible: function (el, on) {
        shown = on;
        [].slice.call(el.querySelectorAll("video[src]")).forEach(function (v) {
          if (on && !E.calm) { var pr = v.play(); if (pr && pr.catch) pr.catch(function () {}); } else v.pause();
        });
      },
      calm: function (el, on) {
        [].slice.call(el.querySelectorAll("video[src]")).forEach(function (v) {
          if (on || !shown) v.pause(); else { var pr = v.play(); if (pr && pr.catch) pr.catch(function () {}); }
        });
      }
    };
  }
  /* ---------------------------------------------------------------- 5a: traça real vs PX4 des del CSV del vol */
  function fmtNum(x, nd) { return IS_CA ? x.toFixed(nd).replace(".", ",") : x.toFixed(nd); }
  /* Traça en planta: verd = real, taronja = estimació; RMS acumulat calculat a resolució completa (build_data.trace).
     opts.u = mida de referència dels símbols en metres; T.map (opcional) = mapa d'ocupació final (lliure / ocupat / inflat). */
  function makeTrace(key, svgId, outId, opts) {
    var T = window.TRACES && window.TRACES[key], svg, gt, est, dot, out, last = -1, NS = "http://www.w3.org/2000/svg";
    var u = (opts && opts.u) || 1;
    function mk(tag, attrs, parent) {
      var n = document.createElementNS(NS, tag);
      for (var k in attrs) n.setAttribute(k, attrs[k]);
      (parent || svg).appendChild(n);
      return n;
    }
    function d(pts, k) {
      var s = "";
      for (var i = 0; i <= k; i++) s += (i ? "L" : "M") + pts[i][0] + " " + (-pts[i][1]);
      return s;
    }
    function mapLayers(vb) {
      var m = T.map, r = m.res / 2, id = svgId + "Clip";
      var cp = mk("clipPath", { id: id }, mk("defs", {}));
      mk("rect", { x: vb[0], y: vb[1], width: vb[2], height: vb[3] }, cp);
      var root = mk("g", { "clip-path": "url(#" + id + ")" });
      mk("path", { d: m.lliure, "class": "map__free", "shape-rendering": "crispEdges" }, root);
      var g = mk("g", { "class": "map__infl" }, root);
      m.ocupat.forEach(function (c) { mk("circle", { cx: c[0] + r, cy: -(c[1] + r), r: T.inflat_m }, g); });
      m.ocupat.forEach(function (c) { mk("rect", { x: c[0], y: -(c[1] + m.res), width: m.res, height: m.res, "class": "map__occ" }, root); });
      (T.balises || []).forEach(function (b) {
        mk("rect", { x: b[0] - 0.6 * u, y: -b[1] - 0.6 * u, width: 1.2 * u, height: 1.2 * u, "class": "map__bal" });
      });
      if (T.objectiu) {
        var o = T.objectiu, s = 0.9 * u;
        mk("path", { d: "M" + (o[0] - s) + " " + (-o[1]) + "h" + 2 * s + "M" + o[0] + " " + (-o[1] - s) + "v" + 2 * s, "class": "map__goal" });
        var t = mk("text", { x: o[0] - 1.3 * u, y: -o[1] + 0.35 * u, "class": "trace__lab", "font-size": 1.1 * u, "text-anchor": "end" });
        t.textContent = IS_CA ? "objectiu" : "goal";
      }
    }
    return {
      init: function (el) {
        svg = el.querySelector("#" + svgId); out = el.querySelector("#" + outId);
        if (!T || !svg) { if (svg) svg.parentNode.hidden = true; return; }
        var xs = [], ys = [];
        T.gt.concat(T.est, T.balises || [], T.objectiu ? [T.objectiu] : []).forEach(function (p) { xs.push(p[0]); ys.push(-p[1]); });
        var x0 = Math.min.apply(null, xs), x1 = Math.max.apply(null, xs), y0 = Math.min.apply(null, ys), y1 = Math.max.apply(null, ys);
        var pad = 0.08 * Math.max(x1 - x0, y1 - y0);
        var vb = [x0 - pad, y0 - pad, x1 - x0 + 2 * pad, y1 - y0 + 2 * pad + T.escala_m * 0.3 + u];
        svg.setAttribute("viewBox", vb.join(" "));
        svg.setAttribute("preserveAspectRatio", "xMidYMid meet");
        if (T.map) mapLayers([vb[0], vb[1], vb[2], vb[3] - T.escala_m * 0.3 - u]);
        // escala gràfica
        var sy = y1 + pad * 0.6 + T.escala_m * 0.15 + 0.5 * u;
        mk("path", { d: "M" + x0 + " " + sy + "h" + T.escala_m, "class": "trace__scale" });
        var lab = mk("text", { x: x0 + T.escala_m + 0.6 * u, y: sy + 0.45 * u, "class": "trace__lab", "font-size": (T.map ? 1.1 : 0.8) * u });
        lab.textContent = T.escala_m + " m";
        mk("circle", { cx: T.gt[0][0], cy: -T.gt[0][1], r: 0.45 * u, "class": "trace__start", "stroke-width": 0.15 * u });
        gt = mk("path", { "class": "trace__gt" });
        est = mk("path", { "class": "trace__est" });
        dot = mk("circle", { r: 0.32 * u, "class": "trace__dot" });
      },
      draw: function (f) {
        if (!gt) return;
        var k = Math.max(0, Math.min(T.gt.length - 1, Math.round(f * (T.gt.length - 1))));
        if (k === last) return;
        last = k;
        gt.setAttribute("d", d(T.gt, k));
        est.setAttribute("d", d(T.est, k));
        dot.setAttribute("cx", T.gt[k][0]); dot.setAttribute("cy", -T.gt[k][1]);
        out.textContent = fmtNum(T.rms[k] * 100, 1) + " cm";
      }
    };
  }
  var trace5a = makeTrace("5a", "trace5a", "trace5aRms", { u: 1 });
  E.scenes.gnc5a = {
    init: function (el) { trace5a.init(el); trace5a.draw(E.calm ? 1 : 0); },
    update: function (el, p) { trace5a.draw(E.calm && p >= 0.45 ? 1 : E.lin(p, 0.47, 0.95)); }
  };
  /* Fita 4: captura (Fita 2) → captura del mapa (Fita 3) → traça del vol de repetició sobre el seu mapa final */
  var traceF4 = makeTrace("f4", "traceF4", "traceF4Rms", { u: 0.45 });
  E.scenes.gnc4 = clipScene({
    init: function (el) { traceF4.init(el); traceF4.draw(E.calm ? 1 : 0); },
    update: function (el, p) { traceF4.draw(E.calm && p >= 0.55 ? 1 : E.lin(p, 0.57, 0.95)); }
  });

  /* ---------------------------------------------------------------- 5c: G1 → G2 */
  E.scenes.gnc3d = clipScene();

  /* ---------------------------------------------------------------- 5d: fum + radar A/B */
  E.scenes.gnc5d = clipScene({
    init: function (el) {
      var f = M.gnc && M.gnc.fum;
      var a = el.querySelector("#fumA"), b = el.querySelector("#fumB");
      if (f && a && b) { a.src = asset(f.a); b.src = asset(f.b); }
      else if (b) b.parentNode.removeAttribute("data-reveal");
    }
  });

  /* ---------------------------------------------------------------- Límits reals */
  E.scenes.limits = {};

  /* ---------------------------------------------------------------- GNC: prototip ↔ RViz2 (G5 | G4, sincronitzats) */
  E.scenes.gnc0 = (function () {
    var va = null, vb = null, shown = false;
    function sync() { if (va && vb && Math.abs(va.currentTime - vb.currentTime) > 0.12) vb.currentTime = va.currentTime; }
    return {
      init: function (el) {
        var g = M.gnc || {};
        var a = el.querySelector("img[data-g5]");
        [].slice.call(el.querySelectorAll("video[data-gv]")).forEach(function (v) {
          var c = g[v.getAttribute("data-gv")];
          if (!c) return;
          v.poster = asset(c.poster); v.src = asset(c.video);
          var im = v.parentNode.querySelector("img");
          if (im) im.classList.add("is-covered");
          if (v.getAttribute("data-gv") === "g5") va = v; else vb = v;
        });
        if (va) va.addEventListener("timeupdate", sync);
        if (!va && a) {
          a.style.visibility = "hidden";
          a.parentNode.querySelector(".wipe__label").textContent = IS_CA ? "Prototip en Python (matplotlib): vídeo pendent" : "Python prototype (matplotlib): video pending";
        }
      },
      visible: function (el, on) {
        shown = on;
        [va, vb].forEach(function (v) {
          if (!v) return;
          if (on && !E.calm) { var pr = v.play(); if (pr && pr.catch) pr.catch(function () {}); } else v.pause();
        });
        if (on && va && vb) { va.currentTime = 0; vb.currentTime = 0; }
      },
      calm: function (el, on) { [va, vb].forEach(function (v) { if (v) { if (on || !shown) v.pause(); else v.play(); } }); }
    };
  })();

  /* ---------------------------------------------------------------- FDIR: atac al GPS amb temps reals */
  E.scenes.fdir = (function () {
    var el, states, cursor, marks, raf = 0, played = false;
    function T() {
      var alarm = num("gnc.f5b_salt_alarma_ms"), lidar = num("gnc.f5b_salt_lidar_ms");
      var ack = Math.max.apply(null, String(D["gnc.f5b_ack_ms"].v).split(/[–-]/).map(parseFloat));
      var gate = num("gnc.f5b_gate_ms");
      return { alarm: alarm, isolat: alarm + ack + gate, lidar: lidar, end: lidar * 1.2, slow: num("ui.alentiment") };
    }
    function setState(name, cls) {
      states.forEach(function (li) {
        li.classList.toggle("on", li.getAttribute("data-st") === name);
        li.classList.toggle("alarm", cls === "alarm");
        li.classList.toggle("ok", cls === "ok");
      });
    }
    function render(ms) {
      var t = T();
      cursor.style.left = (Math.min(ms, t.end) / t.end * 100).toFixed(2) + "%";
      marks.forEach(function (m) { m.classList.toggle("on", ms >= num(m.getAttribute("data-ms-k"))); });
      if (ms <= 0) setState("NOMINAL");
      else if (ms < t.alarm) setState("SOSPITA");
      else if (ms < t.isolat) setState("ALARMA_GPS", "alarm");
      else if (ms < t.lidar) setState("ISOLAT", "alarm");
      else setState("RECUPERAT", "ok");
    }
    function place() {
      var t = T();
      marks.forEach(function (m) {
        var x = num(m.getAttribute("data-ms-k")) / t.end * 100;
        m.style.left = x.toFixed(2) + "%";
        m.classList.toggle("fdir__mark--r", x > 60);      // etiqueta a l'esquerra de la marca: no surt de la pantalla
      });
    }
    function play() {
      cancelAnimationFrame(raf);
      var t = T();
      if (E.calm) { render(t.end); return; }
      var stage = el.querySelector(".stage");
      stage.classList.remove("glitch"); void stage.offsetWidth; stage.classList.add("glitch");
      var t0 = performance.now();
      (function step(now) {
        var ms = (now - t0) / t.slow;
        render(ms);
        if (ms < t.end) raf = requestAnimationFrame(step);
      })(t0);
    }
    function reset() { cancelAnimationFrame(raf); el.querySelector(".stage").classList.remove("glitch"); render(0); }
    document.addEventListener("hopper:gps-attack", function () { if (el) { played = true; play(); } });
    function drawChart(container) {
      var F = window.TRACES && window.TRACES.fdir;
      var svg = container.querySelector("#fdirChart");
      if (!F || !svg) return;
      while (svg.firstChild) svg.removeChild(svg.firstChild);
      var NS = "http://www.w3.org/2000/svg";
      function mk(tag, attrs, parent) {
        var n = document.createElementNS(NS, tag);
        for (var k in attrs) n.setAttribute(k, attrs[k]);
        (parent || svg).appendChild(n);
        return n;
      }
      var W = 760, H = 215, ml = 54, mr = 18, mt = 24, mb = 32;
      var pw = W - ml - mr, ph = H - mt - mb;
      var tMin = F.t_min, tMax = F.t_max, yMax = 1.12;
      var sx = function (t) { return ml + (t - tMin) / (tMax - tMin) * pw; };
      var sy = function (y) { return mt + ph - (y / yMax) * ph; };
      svg.setAttribute("viewBox", "0 0 " + W + " " + H);
      svg.setAttribute("preserveAspectRatio", "xMidYMid meet");

      // Reixa horitzontal i eix Y
      [0, 0.5, 1.0].forEach(function (v) {
        var y = sy(v);
        mk("line", { x1: ml, y1: y, x2: W - mr, y2: y, "class": v === 1.0 ? "fdir__lim" : "fdir__grid" });
        var tx = mk("text", { x: ml - 8, y: y + 4, "class": "fdir__ax", "text-anchor": "end" });
        tx.textContent = fmtNum(v, 1) + " m";
      });
      var limLab = mk("text", { x: W - mr, y: sy(1.0) - 6, "class": "fdir__limlab", "text-anchor": "end" });
      limLab.textContent = IS_CA ? "límit vigilant 1,0 m" : "judge limit 1.0 m";

      // Línia t = 0 (inici atac) i eix X
      var x0 = sx(0);
      mk("line", { x1: x0, y1: mt, x2: x0, y2: mt + ph, "class": "fdir__t0" });
      var t0Lab = mk("text", { x: x0 + 5, y: mt + 11, "class": "fdir__ax" });
      t0Lab.textContent = IS_CA ? "atac t = 0" : "attack t = 0";
      [-1, 0, 1, 2, 3, 4].forEach(function (s) {
        var x = sx(s);
        var tx = mk("text", { x: x, y: H - 10, "class": "fdir__ax", "text-anchor": "middle" });
        tx.textContent = (s > 0 ? "+" : "") + s + " s";
      });

      // Les 4 corbes reals + marca exacta de commutació EKF2 en LiDAR
      var styles = {
        jamming:  { cls: "fdir__c-jam",  leg: "Jamming" },
        salt10:   { cls: "fdir__c-salt", leg: IS_CA ? "Salt +10 m" : "Step +10 m" },
        subporta: { cls: "fdir__c-sub",  leg: IS_CA ? "Sub-porta +3,5 m" : "Sub-gate +3.5 m" },
        rana:     { cls: "fdir__c-rana", leg: IS_CA ? "Deriva 0,40 m/s" : "Drift 0.40 m/s" }
      };
      var order = ["jamming", "salt10", "subporta", "rana"];
      var legX = ml + 8;
      order.forEach(function (key) {
        var a = F.atacs[key];
        if (!a) return;
        var st = styles[key];
        var d = "";
        a.pts.forEach(function (pt, idx) {
          d += (idx ? "L" : "M") + sx(pt[0]).toFixed(1) + " " + sy(Math.min(pt[1], yMax)).toFixed(1);
        });
        mk("path", { d: d, "class": "fdir__curve " + st.cls });
        // punt de commutació EKF2 en LiDAR (interpolat al punt més proper)
        var best = a.pts[0], bd = 1e9;
        a.pts.forEach(function (pt) { var dd = Math.abs(pt[0] - a.lidar_s); if (dd < bd) { bd = dd; best = pt; } });
        mk("circle", { cx: sx(a.lidar_s).toFixed(1), cy: sy(best[1]).toFixed(1), r: 4, "class": "fdir__sw " + st.cls });
        // llegenda compacta a dalt
        mk("line", { x1: legX, y1: 10, x2: legX + 16, y2: 10, "class": "fdir__curve " + st.cls });
        var lt = mk("text", { x: legX + 21, y: 14, "class": "fdir__leg" });
        lt.textContent = st.leg;
        legX += 148;
      });
    }
    return {
      init: function (e) {
        el = e;
        states = [].slice.call(el.querySelectorAll("#fdirStates li"));
        cursor = el.querySelector("#fdirCursor");
        marks = [].slice.call(el.querySelectorAll(".fdir__mark"));
        place(); render(0); drawChart(e);
      },
      update: function (e, p) {
        if (p >= 0.3 && !played) { played = true; play(); }
        if (p < 0.25 && played) { played = false; reset(); }
      },
      calm: function () { if (played) render(T().end); }
    };
  })();

  /* ---------------------------------------------------------------- tancament */
  E.scenes.final = {
    init: function (el) {
      var img = el.querySelector("#finalImg");
      if (M.gnc && M.gnc.fum && M.gnc.fum.b && img) img.src = asset(M.gnc.fum.b);
    }
  };

  E.start();
})();
