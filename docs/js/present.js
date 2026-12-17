/* present.js — mode presentació: passador/teclat, menú, pantalla negra, mode calma, cronòmetre,
   regle de progrés, to de la barra i escombrada LiDAR als canvis de capítol. */
(function () {
  "use strict";
  var E = window.ENGINE;
  var stops = [], tween = 0, curStop = -1, menuOpen = false;
  var bar = document.getElementById("bar"), menu = document.getElementById("menu"), burger = document.getElementById("burger");
  var blackout = document.getElementById("blackout"), timer = document.getElementById("timer");
  var ruler = document.getElementById("ruler"), cur = ruler.querySelector(".ruler__cur"), sweep = document.getElementById("sweep");
  var BUDGET_S = 13 * 60;

  function docH() { return document.documentElement.scrollHeight - window.innerHeight; }

  /* ---------------- punts d'ancoratge i regle */
  function build() {
    stops = E.stops();
    [].slice.call(ruler.querySelectorAll("b")).forEach(function (b) { b.remove(); });
    var H = Math.max(docH(), 1);
    stops.forEach(function (s) {
      var b = document.createElement("b");
      if (s.chapter) b.className = "ch";
      b.style.top = (s.y / H * 100).toFixed(2) + "%";
      ruler.appendChild(b);
    });
  }

  /* ---------------- tween fins a un punt */
  function ease(t) { return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2; }
  function go(y, stopIdx) {
    cancelAnimationFrame(tween);
    tween = 0;
    curStop = typeof stopIdx === "number" ? stopIdx : -1;
    var y0 = window.scrollY, dy = y - y0;
    if (E.calm || Math.abs(dy) < 2) { window.scrollTo(0, y); curStop = -1; return; }
    var dur = Math.max(700, Math.min(2400, Math.abs(dy) / window.innerHeight * 900));
    var t0 = performance.now();
    (function step(now) {
      var t = Math.min(1, (now - t0) / dur);
      window.scrollTo(0, Math.round(y0 + dy * ease(t)));
      if (t < 1) tween = requestAnimationFrame(step);
      else { tween = 0; curStop = -1; }
    })(t0);
  }
  function next(dir) {
    var i;
    if (tween && curStop >= 0) {
      var ni = Math.max(0, Math.min(stops.length - 1, curStop + (dir > 0 ? 1 : -1)));
      return go(stops[ni].y, ni);
    }
    var y = window.scrollY;
    if (dir > 0) { for (i = 0; i < stops.length; i++) if (stops[i].y > y + 4) return go(stops[i].y, i); go(docH()); }
    else { for (i = stops.length - 1; i >= 0; i--) if (stops[i].y < y - 4) return go(stops[i].y, i); go(0); }
  }
  function jump(id) {
    var el = document.getElementById(id);
    if (el) go(el.offsetTop);
  }

  /* ---------------- menú */
  var IS_CA = (document.documentElement.lang || "en").toLowerCase().slice(0, 2) === "ca";
  function openMenu(on) {
    menuOpen = on;
    menu.hidden = !on;
    burger.setAttribute("aria-expanded", String(on));
    burger.setAttribute("aria-label", IS_CA ? (on ? "Tanca el menú" : "Obre el menú") : (on ? "Close menu" : "Open menu"));
    if (on) { var f = menu.querySelector("a"); if (f) f.focus(); } else burger.focus();
  }
  burger.addEventListener("click", function () { openMenu(!menuOpen); });
  document.addEventListener("click", function (e) {
    var a = e.target.closest && e.target.closest('a[href^="#"]');
    if (!a) return;
    e.preventDefault();
    if (menuOpen) openMenu(false);
    jump(a.getAttribute("href").slice(1));
  });

  /* ---------------- cronòmetre (només per al presentador) */
  var tStart = 0, tShow = false;
  function tick() {
    if (!tShow) return;
    var s = tStart ? Math.floor((Date.now() - tStart) / 1000) : 0;
    timer.textContent = Math.floor(s / 60) + ":" + ("0" + (s % 60)).slice(-2);
    timer.classList.toggle("late", s > BUDGET_S);
    setTimeout(tick, 500);
  }

  /* ---------------- teclat / passador */
  document.addEventListener("keydown", function (e) {
    if (e.ctrlKey || e.altKey || e.metaKey) return;
    var k = e.key;
    if (!tStart && /^(PageDown|ArrowRight|ArrowDown| )$/.test(k)) tStart = Date.now();
    if (menuOpen) { if (k === "Escape" || k === "m" || k === "M") { e.preventDefault(); openMenu(false); } return; }
    if (!blackout.hidden && k !== "b" && k !== "B" && k !== ".") { blackout.hidden = true; e.preventDefault(); return; }
    switch (k) {
      case "PageDown": case "ArrowRight": case "ArrowDown": case " ": e.preventDefault(); next(1); break;
      case "PageUp": case "ArrowLeft": case "ArrowUp": e.preventDefault(); next(-1); break;
      case "Home": e.preventDefault(); go(0); break;
      case "End": e.preventDefault(); go(docH()); break;
      case "f": case "F":
        if (!document.fullscreenElement) { var r = document.documentElement.requestFullscreen && document.documentElement.requestFullscreen(); if (r && r.catch) r.catch(function () {}); }
        else document.exitFullscreen();
        break;
      case "b": case "B": case ".": blackout.hidden = !blackout.hidden; break;
      case "p": case "P": E.setCalm(!E.calm); break;
      case "t": case "T": tShow = !tShow; timer.hidden = !tShow; tick(); break;
      case "g": case "G": jumpIfNeeded("gnc-fdir"); document.dispatchEvent(new CustomEvent("hopper:gps-attack")); break;
      case "m": case "M": openMenu(true); break;
      case "0": jump("inici"); break;
      case "1": jump("gnc"); break;
      case "2": jump("gnc-fdir"); break;
      case "3": jump("mecanica"); break;
      case "4": jump("limits"); break;
      case "5": jump("final"); break;
    }
  });
  function jumpIfNeeded(id) {
    var el = document.getElementById(id), r = el.getBoundingClientRect();
    if (r.bottom < 0 || r.top > window.innerHeight) window.scrollTo(0, el.offsetTop + (el.offsetHeight - window.innerHeight) * 0.3);
  }

  /* ---------------- to de la barra, regle, capítol actual, escombrada */
  var scenes = [].slice.call(document.querySelectorAll(".scene"));
  var navLinks = [].slice.call(document.querySelectorAll(".bar__nav a"));
  var chapter = null;
  E.onFrame(function (y) {
    var H = Math.max(docH(), 1);
    cur.style.top = (y / H * 100).toFixed(2) + "%";
    var probe = y + (bar.offsetHeight || 60) * 0.5, sc = scenes[0];
    for (var i = 0; i < scenes.length; i++) if (scenes[i].offsetTop <= probe) sc = scenes[i];
    document.body.setAttribute("data-tone", sc.getAttribute("data-tone") || "dark");
    var ch = sc.getAttribute("data-chapter");
    if (ch !== chapter) {
      if (chapter !== null && !E.calm) { sweep.classList.remove("go"); void sweep.offsetWidth; sweep.classList.add("go"); }
      chapter = ch;
      navLinks.forEach(function (a) { a.setAttribute("aria-current", String(a.getAttribute("href") === "#" + ch)); });
    }
  });

  window.addEventListener("resize", function () { setTimeout(build, 50); });
  if (document.fonts && document.fonts.ready) document.fonts.ready.then(build);
  build();
  window.PRESENT = { next: next, go: go, stops: function () { return stops; } };
})();
