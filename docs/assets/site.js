/* Moonphys journal: edition language, impression (theme) selector, dateline
   and the small conveniences shared by every page. */
(function () {
  "use strict";

  var root = document.documentElement;
  var store = {
    get: function (key, fallback) {
      try {
        var v = sessionStorage.getItem("moonphys." + key);
        return v === null ? fallback : v;
      } catch (e) {
        return fallback;
      }
    },
    set: function (key, value) {
      try {
        sessionStorage.setItem("moonphys." + key, value);
      } catch (e) {
        /* private mode: the choice still holds for this page */
      }
    }
  };

  /* ---- language: zh* picks zh, en* picks en, everything else en ---- */
  var detected = (function () {
    var langs = (navigator.languages && navigator.languages.length)
      ? navigator.languages
      : [navigator.language || "en"];
    for (var i = 0; i < langs.length; i++) {
      if (/^zh\b/i.test(langs[i]) || /^zh[-_]/i.test(langs[i])) return "zh";
      if (/^en\b/i.test(langs[i]) || /^en[-_]/i.test(langs[i])) return "en";
    }
    return "en";
  })();
  var lang = store.get("lang", detected);
  if (lang !== "zh" && lang !== "en") lang = "en";

  function applyLang(next) {
    lang = next === "zh" ? "zh" : "en";
    store.set("lang", lang);
    root.lang = lang;
    var nodes = document.querySelectorAll("[data-zh]");
    for (var i = 0; i < nodes.length; i++) {
      var el = nodes[i];
      if (!el.hasAttribute("data-en")) {
        el.setAttribute("data-en", el.textContent);
      }
      el.textContent = lang === "zh"
        ? el.getAttribute("data-zh")
        : el.getAttribute("data-en");
    }
    var buttons = document.querySelectorAll("[data-lang]");
    for (var j = 0; j < buttons.length; j++) {
      var on = buttons[j].getAttribute("data-lang") === lang;
      buttons[j].classList.toggle("is-on", on);
      buttons[j].setAttribute("aria-pressed", on ? "true" : "false");
    }
    renderDateline();
  }

  /* ---- impression (theme): system / light / dark / scheduled 07-19 ---- */
  var media = window.matchMedia("(prefers-color-scheme: dark)");
  var impression = store.get("impression", "system");
  if (["system", "light", "dark", "scheduled"].indexOf(impression) < 0) {
    impression = "system";
  }
  var localZone = "UTC";
  try {
    localZone = Intl.DateTimeFormat().resolvedOptions().timeZone || "UTC";
  } catch (e) {
    localZone = "UTC";
  }
  var timeZone = store.get("timezone", localZone);
  try {
    new Intl.DateTimeFormat("en-GB", { timeZone: timeZone }).format(new Date());
  } catch (e) {
    timeZone = "UTC";
  }

  function zoneHour(zone) {
    try {
      var parts = new Intl.DateTimeFormat("en-GB", {
        timeZone: zone,
        hour: "numeric",
        hourCycle: "h23"
      }).formatToParts(new Date());
      for (var i = 0; i < parts.length; i++) {
        if (parts[i].type === "hour") return parseInt(parts[i].value, 10) % 24;
      }
    } catch (e) {
      /* fall through to local clock */
    }
    return new Date().getHours();
  }

  function effectiveTheme() {
    if (impression === "light" || impression === "dark") return impression;
    if (impression === "scheduled") {
      var h = zoneHour(timeZone);
      return h >= 7 && h < 19 ? "light" : "dark";
    }
    return media.matches ? "dark" : "light";
  }

  function applyImpression() {
    var theme = effectiveTheme();
    root.setAttribute("data-theme", theme);
    root.style.colorScheme = theme;
    var buttons = document.querySelectorAll("[data-impression]");
    for (var i = 0; i < buttons.length; i++) {
      var on = buttons[i].getAttribute("data-impression") === impression;
      buttons[i].classList.toggle("is-on", on);
      buttons[i].setAttribute("aria-pressed", on ? "true" : "false");
    }
    var summary = document.getElementById("tz-current");
    if (summary) summary.textContent = timeZone.replace(/_/g, " ");
    var hint = document.getElementById("tz-hint");
    if (hint) {
      var h = zoneHour(timeZone);
      var pad = h < 10 ? "0" + h : String(h);
      hint.textContent = (lang === "zh" ? "当地时刻 " : "Local clock ") + pad + ":00";
    }
    renderDateline();
  }

  function renderDateline() {
    var node = document.getElementById("dateline");
    if (!node) return;
    var date;
    try {
      date = new Intl.DateTimeFormat(lang === "zh" ? "zh-CN" : "en-GB", {
        weekday: "long",
        day: "numeric",
        month: "long",
        year: "numeric",
        timeZone: timeZone
      }).format(new Date());
    } catch (e) {
      date = new Date().toDateString();
    }
    node.textContent = date;
  }

  /* timezone ledger */
  function fillZones() {
    var panel = document.getElementById("tz-list");
    if (!panel) return;
    var zones = [];
    try {
      if (Intl.supportedValuesOf) zones = Intl.supportedValuesOf("timeZone");
    } catch (e) {
      zones = [];
    }
    if (!zones.length) {
      zones = [
        "UTC", "Europe/London", "Europe/Paris", "Europe/Berlin", "Europe/Moscow",
        "Asia/Dubai", "Asia/Kolkata", "Asia/Shanghai", "Asia/Tokyo",
        "Australia/Sydney", "America/Sao_Paulo", "America/New_York",
        "America/Chicago", "America/Denver", "America/Los_Angeles",
        "Pacific/Auckland", "Pacific/Honolulu"
      ];
    }
    if (zones.indexOf(timeZone) < 0) zones.push(timeZone);
    if (zones.indexOf("UTC") < 0) zones.unshift("UTC");
    zones.sort(function (a, b) {
      if (a === "UTC") return -1;
      if (b === "UTC") return 1;
      return a < b ? -1 : a > b ? 1 : 0;
    });
    var frag = document.createDocumentFragment();
    zones.forEach(function (zone) {
      var b = document.createElement("button");
      b.type = "button";
      b.textContent = zone.replace(/_/g, " ");
      if (zone === timeZone) b.classList.add("is-on");
      b.addEventListener("click", function () {
        timeZone = zone;
        store.set("timezone", timeZone);
        var old = panel.querySelector("button.is-on");
        if (old) old.classList.remove("is-on");
        b.classList.add("is-on");
        var menu = document.getElementById("tz-menu");
        if (menu) menu.removeAttribute("open");
        applyImpression();
      });
      frag.appendChild(b);
    });
    panel.appendChild(frag);
  }

  document.addEventListener("click", function (event) {
    var langBtn = event.target.closest("[data-lang]");
    if (langBtn) {
      applyLang(langBtn.getAttribute("data-lang"));
      return;
    }
    var impBtn = event.target.closest("[data-impression]");
    if (impBtn) {
      impression = impBtn.getAttribute("data-impression");
      store.set("impression", impression);
      applyImpression();
    }
  });

  if (media.addEventListener) {
    media.addEventListener("change", function () {
      if (impression === "system") applyImpression();
    });
  }
  setInterval(function () {
    if (impression === "scheduled") applyImpression();
  }, 30000);

  /* ---- custom page scrollbar: hidden at the very top, shown on scroll ---- */
  function markTop() {
    root.classList.toggle("at-top", (window.scrollY || window.pageYOffset || 0) <= 0);
  }
  window.addEventListener("scroll", markTop, { passive: true });

  /* ---- no ghost dragging of images, svg, canvas or links ---- */
  document.addEventListener("dragstart", function (event) {
    var t = event.target;
    if (t && t.closest && t.closest("img, svg, canvas, a")) {
      event.preventDefault();
    }
  });

  /* ---- non-interactive text cannot be selected or Ctrl+A'd ---- */
  document.addEventListener("keydown", function (event) {
    if (!(event.ctrlKey || event.metaKey) || event.altKey) return;
    if ((event.key || "").toLowerCase() !== "a") return;
    var t = event.target;
    if (t && (t.tagName === "INPUT" || t.tagName === "TEXTAREA")) return;
    var sel = window.getSelection();
    var anchor = sel && sel.anchorNode;
    var host = anchor && (anchor.nodeType === 1 ? anchor : anchor.parentElement);
    var pre = host && host.closest ? host.closest("pre") : null;
    if (pre) {
      event.preventDefault();
      var range = document.createRange();
      range.selectNodeContents(pre);
      sel.removeAllRanges();
      sel.addRange(range);
      return;
    }
    event.preventDefault();
  });

  /* ---- API reference filter ---- */
  function wireApiFilter() {
    var input = document.getElementById("api-filter");
    var body = document.getElementById("api-body");
    if (!input || !body) return;
    var entries = body.querySelectorAll(".entry");
    input.addEventListener("input", function () {
      var q = input.value.trim().toLowerCase();
      var shown = 0;
      for (var i = 0; i < entries.length; i++) {
        var text = entries[i].textContent.toLowerCase();
        var hit = !q || text.indexOf(q) >= 0;
        entries[i].classList.toggle("is-hidden", !hit);
        if (hit) shown++;
      }
      body.classList.toggle("is-filtered", shown === 0);
    });
  }

  applyLang(lang);
  applyImpression();
  fillZones();
  markTop();
  wireApiFilter();
})();
