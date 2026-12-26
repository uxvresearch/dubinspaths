// Client-side search box and dropdown for the Dubins Paths Explorer.
// Inserts a search box into .site-nav so that only one script tag is needed per page.
(function () {
  if (/[?&](embed|reach)\b/.test(location.search)) return;

  var currentScript = document.currentScript;
  var indexUrl = 'js/search-index.js';
  if (currentScript && currentScript.src) {
    try {
      var u = new URL(currentScript.src, location.href);
      u.pathname = u.pathname.replace(/[^/]+$/, 'search-index.js');
      indexUrl = u.href;
    } catch (e) {
      indexUrl = 'js/search-index.js';
    }
  }

  var MAX_RESULTS = 10;
  var CSS_TEXT = [
    '.site-search{position:relative;flex:0 1 200px;min-width:160px;}',
    '.site-search-box{position:relative;display:flex;align-items:center;}',
    '.site-search-input{width:100%;padding:4px 28px 4px 10px;border:1px solid var(--panel-border);border-radius:var(--radius);background:var(--panel);color:var(--ink);font-family:var(--font-body);line-height:1.3;appearance:none;-webkit-appearance:none;}',
    '.site-search-input::-webkit-search-cancel-button{display:none;}',
    '.site-search-input::placeholder{color:var(--ink-faint);opacity:1;}',
    '.site-search-input:focus{outline:2px solid var(--accent2);outline-offset:1px;border-color:var(--accent2);background:#fff;}',
    '.site-search-clear{position:absolute;right:4px;top:50%;transform:translateY(-50%);background:none;border:none;color:var(--ink-faint);cursor:pointer;padding:0 6px;line-height:1;}',
    '.site-search-clear:hover{color:var(--ink);}',
    '.site-search-results{position:absolute;top:calc(100% + 4px);right:0;width:460px;max-width:calc(100vw - 24px);max-height:70vh;overflow-y:auto;z-index:90;background:var(--panel);border:1px solid var(--panel-border);border-radius:var(--radius);box-shadow:0 6px 18px rgba(0,0,0,.14);}',
    '.site-search-status{padding:6px 12px;color:var(--ink-faint);border-bottom:1px solid var(--panel-border);background:var(--bg);}',
    '.site-search-list{list-style:none;margin:0;padding:0;}',
    '.site-search-item{border-bottom:1px solid var(--panel-border);}',
    '.site-search-item:last-child{border-bottom:none;}',
    '.site-search-link{display:block;padding:8px 12px;text-decoration:none;color:var(--ink);}',
    '.site-search-link:hover,.site-search-item.active .site-search-link{background:var(--accent-dim);}',
    '.site-search-title{display:block;font-weight:600;color:var(--accent2);}',
    '.site-search-snippet{display:block;color:var(--ink-dim);margin-top:2px;line-height:1.35;}',
    '.site-search-meta{display:block;color:var(--ink-faint);margin-top:2px;line-height:1.3;}',
    '.site-search-results mark{background:#f3d7b3;color:var(--ink);padding:0 2px;border-radius:2px;}',
    '@media (max-width:760px){',
    '  .site-search{flex:1 0 100%;width:100%;min-width:0;}',
    '  .site-search-results{left:0;right:0;width:auto;max-width:none;}',
    '}'
  ].join('\n');

  function injectStyles() {
    if (document.getElementById('site-search-css')) return;
    var style = document.createElement('style');
    style.id = 'site-search-css';
    style.textContent = CSS_TEXT;
    document.head.appendChild(style);
  }

  function normalize(str) {
    if (!str) return '';
    return String(str)
      .normalize('NFD')
      .replace(/[\u0300-\u036f]/g, '')
      .toLowerCase()
      .replace(/[\u2010-\u2015\-_/]+/g, ' ')
      .replace(/[^a-z0-9*+\s]/g, ' ')
      .replace(/\s+/g, ' ')
      .trim();
  }

  function tokenize(str) {
    var n = normalize(str);
    return n ? n.split(' ') : [];
  }

  function escapeHtml(str) {
    return String(str)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;');
  }

  function escapeRegex(str) {
    return str.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
  }

  var preparedIndex = null;
  var loadingPromise = null;

  function prepareIndex(raw) {
    return raw.map(function (item) {
      var slug = (item.u || '').replace(/\.html$/i, '');
      var fields = {
        t: normalize(item.t),
        u: normalize(slug),
        a: normalize(item.a),
        k: normalize(item.k),
        h: normalize(item.h),
        d: normalize(item.d),
        s: normalize(item.s)
      };
      fields.all = [fields.t, fields.u, fields.a, fields.k, fields.h, fields.d, fields.s].join(' ');
      return { raw: item, norm: fields };
    });
  }

  function ensureIndex() {
    if (preparedIndex) return Promise.resolve(preparedIndex);
    if (Array.isArray(window.SITE_SEARCH_INDEX)) {
      preparedIndex = prepareIndex(window.SITE_SEARCH_INDEX);
      return Promise.resolve(preparedIndex);
    }
    if (loadingPromise) return loadingPromise;
    loadingPromise = new Promise(function (resolve, reject) {
      var s = document.createElement('script');
      s.src = indexUrl;
      s.async = true;
      s.onload = function () {
        if (Array.isArray(window.SITE_SEARCH_INDEX)) {
          preparedIndex = prepareIndex(window.SITE_SEARCH_INDEX);
          resolve(preparedIndex);
        } else {
          reject(new Error('Search index did not initialize.'));
        }
      };
      s.onerror = function () {
        loadingPromise = null;
        reject(new Error('Failed to load search index.'));
      };
      document.head.appendChild(s);
    });
    return loadingPromise;
  }

  function fieldMatchScore(fieldText, token, exactW, prefixW, subW) {
    if (!fieldText) return 0;
    var padded = ' ' + fieldText + ' ';
    if (padded.indexOf(' ' + token + ' ') !== -1) return exactW;
    if (padded.indexOf(' ' + token) !== -1) return prefixW;
    if (fieldText.indexOf(token) !== -1) return subW;
    return 0;
  }

  function search(index, query) {
    var normQuery = normalize(query);
    var tokens = tokenize(query);
    if (!tokens.length) return [];

    var matches = [];
    for (var i = 0; i < index.length; i++) {
      var entry = index[i];
      var f = entry.norm;
      var ok = true;
      var score = 0;
      var authorHit = false;
      var snippetHit = false;

      for (var j = 0; j < tokens.length; j++) {
        var tok = tokens[j];
        if (f.all.indexOf(tok) === -1) {
          ok = false;
          break;
        }
        var ts = fieldMatchScore(f.t, tok, 24, 16, 9);
        var us = fieldMatchScore(f.u, tok, 16, 12, 6);
        var as = fieldMatchScore(f.a, tok, 20, 14, 7);
        var ks = fieldMatchScore(f.k, tok, 14, 10, 5);
        var hs = fieldMatchScore(f.h, tok, 10, 7, 4);
        var ds = fieldMatchScore(f.d, tok, 9, 6, 3);
        var ss = fieldMatchScore(f.s, tok, 4, 3, 1.5);
        if (as > 0) authorHit = true;
        if (ss > 0 && ds === 0) snippetHit = true;
        score += ts + us + as + ks + hs + ds + ss;
      }

      if (!ok) continue;

      if (tokens.length > 1) {
        if (f.t.indexOf(normQuery) !== -1) score += 32;
        else if (f.d.indexOf(normQuery) !== -1 || f.k.indexOf(normQuery) !== -1) score += 16;
        else if (f.s.indexOf(normQuery) !== -1) score += 8;
      } else if (f.t === normQuery) {
        score += 30;
      }

      matches.push({
        item: entry.raw,
        score: score,
        authorHit: authorHit,
        snippetHit: snippetHit
      });
    }

    matches.sort(function (a, b) {
      if (b.score !== a.score) return b.score - a.score;
      return a.item.t.localeCompare(b.item.t);
    });

    return matches;
  }

  function highlightText(text, tokens) {
    if (!text) return '';
    if (!tokens.length) return escapeHtml(text);

    // Map each character index in the original string to its normalized position
    // so that diacritics (e.g., Bézier, Váňa) highlight correctly for ASCII queries.
    var cleanTokens = tokens.filter(function (t) { return t.length > 0; });
    if (!cleanTokens.length) return escapeHtml(text);

    var normChars = [];
    var origMap = [];
    for (var i = 0; i < text.length; i++) {
      var ch = text[i].normalize('NFD').replace(/[\u0300-\u036f]/g, '').toLowerCase();
      for (var k = 0; k < ch.length; k++) {
        normChars.push(ch[k]);
        origMap.push(i);
      }
    }
    var normStr = normChars.join('');

    var ranges = [];
    var pat = new RegExp(cleanTokens.map(escapeRegex).join('|'), 'g');
    var m;
    while ((m = pat.exec(normStr)) !== null) {
      if (!m[0].length) break;
      var startOrig = origMap[m.index];
      var endOrig = origMap[m.index + m[0].length - 1] + 1;
      ranges.push([startOrig, endOrig]);
    }
    if (!ranges.length) return escapeHtml(text);

    ranges.sort(function (a, b) { return a[0] - b[0]; });
    var merged = [ranges[0]];
    for (var r = 1; r < ranges.length; r++) {
      var prev = merged[merged.length - 1];
      if (ranges[r][0] <= prev[1]) {
        if (ranges[r][1] > prev[1]) prev[1] = ranges[r][1];
      } else {
        merged.push(ranges[r]);
      }
    }

    var out = '';
    var pos = 0;
    for (var idx = 0; idx < merged.length; idx++) {
      out += escapeHtml(text.slice(pos, merged[idx][0]));
      out += '<mark>' + escapeHtml(text.slice(merged[idx][0], merged[idx][1])) + '</mark>';
      pos = merged[idx][1];
    }
    out += escapeHtml(text.slice(pos));
    return out;
  }

  function buildSnippet(match, tokens) {
    var item = match.item;
    var text = item.d || item.s || '';
    if (match.snippetHit && item.s) {
      var normS = normalize(item.s);
      var hitPos = -1;
      for (var i = 0; i < tokens.length; i++) {
        var idx = normS.indexOf(tokens[i]);
        if (idx !== -1 && (hitPos === -1 || idx < hitPos)) hitPos = idx;
      }
      if (hitPos !== -1) {
        var start = Math.max(0, hitPos - 55);
        if (start > 0) {
          var sp = item.s.indexOf(' ', start);
          if (sp !== -1 && sp < start + 25) start = sp + 1;
        }
        var end = Math.min(item.s.length, start + 150);
        if (end < item.s.length) {
          var sp2 = item.s.lastIndexOf(' ', end);
          if (sp2 > start + 80) end = sp2;
        }
        text = (start > 0 ? '\u2026' : '') + item.s.slice(start, end).trim() + (end < item.s.length ? '\u2026' : '');
      }
    } else if (text.length > 155) {
      var cut = text.lastIndexOf(' ', 155);
      text = text.slice(0, cut > 90 ? cut : 155).trim() + '\u2026';
    }
    return text;
  }

  function mount() {
    var headerNav = document.querySelector('header.site .site-nav');
    if (!headerNav || headerNav.querySelector('.site-search')) return;

    injectStyles();

    var wrap = document.createElement('div');
    wrap.className = 'site-search';
    wrap.setAttribute('role', 'search');

    var box = document.createElement('div');
    box.className = 'site-search-box';

    var input = document.createElement('input');
    input.type = 'search';
    input.className = 'site-search-input';
    input.id = 'site-search-input';
    input.placeholder = 'Search site (/)';
    input.autocomplete = 'off';
    input.spellcheck = false;
    input.setAttribute('aria-label', 'Search site');
    input.setAttribute('role', 'combobox');
    input.setAttribute('aria-expanded', 'false');
    input.setAttribute('aria-controls', 'site-search-results');
    input.setAttribute('aria-autocomplete', 'list');

    var clearBtn = document.createElement('button');
    clearBtn.type = 'button';
    clearBtn.className = 'site-search-clear';
    clearBtn.setAttribute('aria-label', 'Clear search');
    clearBtn.textContent = '\u00d7';
    clearBtn.hidden = true;

    var panel = document.createElement('div');
    panel.className = 'site-search-results';
    panel.id = 'site-search-results';
    panel.setAttribute('role', 'listbox');
    panel.hidden = true;

    box.appendChild(input);
    box.appendChild(clearBtn);
    wrap.appendChild(box);
    wrap.appendChild(panel);
    headerNav.appendChild(wrap);

    var activeIdx = -1;
    var currentLinks = [];
    var renderSeq = 0;

    function closePanel() {
      panel.hidden = true;
      input.setAttribute('aria-expanded', 'false');
      input.removeAttribute('aria-activedescendant');
      activeIdx = -1;
    }

    function openPanel() {
      panel.hidden = false;
      input.setAttribute('aria-expanded', 'true');
    }

    function setActive(idx) {
      var items = panel.querySelectorAll('.site-search-item');
      for (var i = 0; i < items.length; i++) {
        items[i].classList.toggle('active', i === idx);
        items[i].setAttribute('aria-selected', i === idx ? 'true' : 'false');
      }
      activeIdx = idx;
      if (idx >= 0 && items[idx]) {
        input.setAttribute('aria-activedescendant', items[idx].id);
        if (items[idx].scrollIntoView) {
          items[idx].scrollIntoView({ block: 'nearest' });
        }
      } else {
        input.removeAttribute('aria-activedescendant');
      }
    }

    function renderResults(query) {
      var trimmed = query.trim();
      clearBtn.hidden = !trimmed;
      if (!trimmed) {
        closePanel();
        panel.innerHTML = '';
        currentLinks = [];
        return;
      }

      var seq = ++renderSeq;
      ensureIndex().then(function (index) {
        if (seq !== renderSeq) return;
        var tokens = tokenize(trimmed);
        var results = search(index, trimmed);
        var shown = results.slice(0, MAX_RESULTS);
        currentLinks = [];
        activeIdx = -1;

        var statusText;
        if (results.length === 0) {
          statusText = 'No matching pages';
        } else if (results.length > MAX_RESULTS) {
          statusText = 'Showing ' + MAX_RESULTS + ' of ' + results.length + ' matches';
        } else {
          statusText = results.length + (results.length === 1 ? ' match' : ' matches');
        }

        var html = '<div class="site-search-status">' + escapeHtml(statusText) + '</div>';
        if (shown.length > 0) {
          html += '<ul class="site-search-list">';
          for (var i = 0; i < shown.length; i++) {
            var m = shown[i];
            var it = m.item;
            var snip = buildSnippet(m, tokens);
            var itemId = 'site-search-opt-' + i;
            html += '<li class="site-search-item" id="' + itemId + '" role="option" aria-selected="false">';
            html += '<a class="site-search-link" href="' + escapeHtml(it.u) + '">';
            html += '<span class="site-search-title">' + highlightText(it.t, tokens) + '</span>';
            if (snip) {
              html += '<span class="site-search-snippet">' + highlightText(snip, tokens) + '</span>';
            }
            if (m.authorHit && it.a) {
              html += '<span class="site-search-meta">Cited: ' + highlightText(it.a, tokens) + '</span>';
            }
            html += '</a></li>';
          }
          html += '</ul>';
        }

        panel.innerHTML = html;
        currentLinks = Array.prototype.slice.call(panel.querySelectorAll('.site-search-link'));
        openPanel();
      }).catch(function () {
        if (seq !== renderSeq) return;
        panel.innerHTML = '<div class="site-search-status">Search index unavailable</div>';
        currentLinks = [];
        openPanel();
      });
    }

    input.addEventListener('focus', function () {
      ensureIndex().catch(function () {});
      if (input.value.trim()) renderResults(input.value);
    });

    input.addEventListener('input', function () {
      renderResults(input.value);
    });

    input.addEventListener('keydown', function (e) {
      if (e.key === 'ArrowDown') {
        if (!currentLinks.length) return;
        e.preventDefault();
        if (panel.hidden) openPanel();
        setActive((activeIdx + 1) % currentLinks.length);
      } else if (e.key === 'ArrowUp') {
        if (!currentLinks.length) return;
        e.preventDefault();
        if (panel.hidden) openPanel();
        setActive(activeIdx <= 0 ? currentLinks.length - 1 : activeIdx - 1);
      } else if (e.key === 'Enter') {
        if (!panel.hidden && currentLinks.length > 0) {
          e.preventDefault();
          var target = activeIdx >= 0 ? currentLinks[activeIdx] : currentLinks[0];
          if (target) location.href = target.getAttribute('href');
        }
      } else if (e.key === 'Escape') {
        if (!panel.hidden) {
          e.preventDefault();
          closePanel();
        } else if (input.value) {
          e.preventDefault();
          input.value = '';
          clearBtn.hidden = true;
          panel.innerHTML = '';
        } else {
          input.blur();
        }
      }
    });

    clearBtn.addEventListener('click', function () {
      input.value = '';
      clearBtn.hidden = true;
      closePanel();
      panel.innerHTML = '';
      currentLinks = [];
      input.focus();
    });

    document.addEventListener('click', function (e) {
      if (!wrap.contains(e.target)) closePanel();
    });

    document.addEventListener('keydown', function (e) {
      if (e.key !== '/' || e.ctrlKey || e.metaKey || e.altKey) return;
      var t = e.target;
      if (t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable)) {
        return;
      }
      e.preventDefault();
      input.focus();
      input.select();
    });
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', mount);
  } else {
    mount();
  }
})();
