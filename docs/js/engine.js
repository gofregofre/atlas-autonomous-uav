/* engine.js — motor d'escenes amb scroll (sense dependències, funciona des de file://).
   Cada <section class="scene" data-scene="nom" data-len="N"> té un escenari sticky de 100vh.
   Progrés p ∈ [0,1] dins l'escena → --p, atributs genèrics i ENGINE.scenes[nom].update(el, p).
   Atributs genèrics dins d'una escena:
     data-from="a" data-to="b"   classe .on si a ≤ p < b (text que s'escaneja)
     data-on="a b"               classe .on si a ≤ p < b (elements que s'il·luminen)
     data-show="a b"             classe .on si a ≤ p < b (imatges que es mostren)
     data-reveal="a b"           clip-path d'esquerra a dreta entre a i b (escombrat lligat al scroll)
     data-cls="c1 a b; c2 c d"   classe c1 si a ≤ p < b, c2 si c ≤ p < d (estats per fase, p. ex. la tira EKF·Mapa·A*)
*/
(function () {
  "use strict";
  var ENGINE = (window.ENGINE = { scenes: {}, calm: false, errors: [] });
  var root = document.documentElement;
  var reduce = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)");
  ENGINE.calm = !!(reduce && reduce.matches);
  if (ENGINE.calm) root.classList.add("calm");

  function clamp(x, a, b) { return x < a ? a : x > b ? b : x; }
  function range(attr) {
    var v = (attr || "").trim().split(/\s+/).map(parseFloat);
    return [v[0] || 0, v.length > 1 ? v[1] : 2];
  }
  ENGINE.clamp = clamp;
  ENGINE.smooth = function (p, a, b) {
    var t = clamp((p - a) / (b - a), 0, 1);
    return t * t * (3 - 2 * t);
  };
  ENGINE.lin = function (p, a, b) { return clamp((p - a) / (b - a), 0, 1); };

  var scenes = [].slice.call(document.querySelectorAll(".scene[data-scene]"));
  var info = scenes.map(function (el) {
    el.style.setProperty("--len", el.getAttribute("data-len") || "3");
    var q = function (s) { return [].slice.call(el.querySelectorAll(s)); };
    return {
      el: el,
      name: el.getAttribute("data-scene"),
      p: -1,
      from: q("[data-from]").map(function (n) { return { n: n, a: parseFloat(n.getAttribute("data-from")), b: parseFloat(n.getAttribute("data-to") || "2") }; }),
      on: q("[data-on]").map(function (n) { var r = range(n.getAttribute("data-on")); return { n: n, a: r[0], b: r[1] }; }),
      show: q("[data-show]").map(function (n) { var r = range(n.getAttribute("data-show")); return { n: n, a: r[0], b: r[1] }; }),
      cls: q("[data-cls]").map(function (n) {
        return { n: n, st: n.getAttribute("data-cls").split(";").map(function (t) {
          var w = t.trim().split(/\s+/); return { c: w[0], a: parseFloat(w[1]), b: w.length > 2 ? parseFloat(w[2]) : 2 };
        }) };
      }),
      reveal: q("[data-reveal]").map(function (n) { var r = range(n.getAttribute("data-reveal")); return { n: n, a: r[0], b: r[1] }; })
    };
  });
  ENGINE.info = info;

  ENGINE.progress = function (el) {
    var r = el.getBoundingClientRect();
    var total = el.offsetHeight - window.innerHeight;
    if (total <= 0) return r.top <= 0 ? 1 : 0;
    return clamp(-r.top / total, 0, 1);
  };

  /* posicions absolutes (scrollY) dels punts d'ancoratge, per al mode presentació i el regle */
  ENGINE.stops = function () {
    var out = [];
    info.forEach(function (s) {
      var top = s.el.offsetTop, total = s.el.offsetHeight - window.innerHeight;
      var st = (s.el.getAttribute("data-stops") || "0").trim().split(/\s+/).map(parseFloat);
      st.forEach(function (f, i) {
        out.push({ y: Math.round(top + f * Math.max(total, 0)), scene: s, chapter: i === 0 && s.el.hasAttribute("data-chapter") && (!s.prevSameChapter) });
      });
    });
    out.sort(function (a, b) { return a.y - b.y; });
    var dedup = [];
    out.forEach(function (o) { if (!dedup.length || o.y - dedup[dedup.length - 1].y > 4) dedup.push(o); });
    return dedup;
  };
  info.forEach(function (s, i) {
    s.prevSameChapter = i > 0 && info[i - 1].el.getAttribute("data-chapter") === s.el.getAttribute("data-chapter");
  });

  var visible = new Set();
  if ("IntersectionObserver" in window) {
    var io = new IntersectionObserver(function (entries) {
      entries.forEach(function (e) {
        var s = info[scenes.indexOf(e.target)];
        if (e.isIntersecting) visible.add(s); else visible.delete(s);
        var api = ENGINE.scenes[s.name];
        if (api && api.visible) safe(function () { api.visible(s.el, e.isIntersecting); }, s.name);
      });
    }, { rootMargin: "50% 0px 50% 0px" });
    scenes.forEach(function (el) { io.observe(el); });
  } else {
    info.forEach(function (s) { visible.add(s); });
  }

  function safe(fn, name) {
    try { fn(); } catch (err) {
      if (ENGINE.errors.length < 20) ENGINE.errors.push(name + ": " + err.message);
      if (window.console) console.error("[escena " + name + "]", err);
    }
  }

  function apply(s, p) {
    s.el.style.setProperty("--p", p.toFixed(4));
    s.from.forEach(function (o) { o.n.classList.toggle("on", p >= o.a && p < o.b); });
    s.on.forEach(function (o) { o.n.classList.toggle("on", p >= o.a && p < o.b); });
    s.show.forEach(function (o) { o.n.classList.toggle("on", p >= o.a && p < o.b); });
    s.cls.forEach(function (o) { o.st.forEach(function (t) { o.n.classList.toggle(t.c, p >= t.a && p < t.b); }); });
    s.reveal.forEach(function (o) {
      var t = ENGINE.lin(p, o.a, o.b);
      o.n.classList.toggle("is-mid", t > 0.005 && t < 0.995);
      o.n.style.clipPath = t >= 1 ? "" : "inset(0 " + ((1 - t) * 100).toFixed(2) + "% 0 0)";
    });
    var api = ENGINE.scenes[s.name];
    if (api && api.update) safe(function () { api.update(s.el, p); }, s.name);
  }

  var lastY = -1, lastW = -1, listeners = [];
  ENGINE.onFrame = function (fn) { listeners.push(fn); };
  function frame() {
    var y = window.scrollY, w = window.innerWidth;
    if (y !== lastY || w !== lastW) {
      lastY = y; lastW = w;
      visible.forEach(function (s) {
        var p = ENGINE.progress(s.el);
        if (Math.abs(p - s.p) > 1e-4) { s.p = p; apply(s, p); }
      });
      listeners.forEach(function (fn) { safe(function () { fn(y); }, "frame"); });
    }
    window.requestAnimationFrame(frame);
  }
  ENGINE.refresh = function () { lastY = -1; info.forEach(function (s) { s.p = -1; }); };

  ENGINE.start = function () {
    info.forEach(function (s) {
      var api = ENGINE.scenes[s.name];
      if (api && api.init) safe(function () { api.init(s.el); }, s.name);
      s.p = ENGINE.progress(s.el);
      apply(s, s.p);
    });
    window.addEventListener("resize", ENGINE.refresh);
    window.requestAnimationFrame(frame);
  };

  ENGINE.setCalm = function (on) {
    ENGINE.calm = on;
    root.classList.toggle("calm", on);
    info.forEach(function (s) {
      var api = ENGINE.scenes[s.name];
      if (api && api.calm) safe(function () { api.calm(s.el, on); }, s.name);
    });
    ENGINE.refresh();
  };
})();
