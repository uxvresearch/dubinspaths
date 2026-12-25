// Renders LaTeX written as \( ... \) or $$ ... $$ with KaTeX, including text
// that other scripts add to the page later.
(function () {
  const base = 'https://cdnjs.cloudflare.com/ajax/libs/KaTeX/0.16.9/';
  const css = document.createElement('link');
  css.rel = 'stylesheet';
  css.href = base + 'katex.min.css';
  document.head.append(css);

  const load = src => new Promise((resolve, reject) => {
    const s = document.createElement('script');
    s.src = base + src;
    s.onload = resolve;
    s.onerror = reject;
    document.head.append(s);
  });
  const options = {
    delimiters: [{ left: '$$', right: '$$', display: true }, { left: '\\(', right: '\\)', display: false }],
    throwOnError: false,
  };
  const hasMath = e => /\\\(|\$\$/.test(e.textContent);

  (window.katex ? Promise.resolve() : load('katex.min.js'))
    .then(() => window.renderMathInElement || load('contrib/auto-render.min.js'))
    .then(() => {
      const render = e => { if (e.isConnected && hasMath(e)) window.renderMathInElement(e, options); };
      render(document.body);
      new MutationObserver(records => records.forEach(r => {
        const e = r.target.nodeType === 1 ? r.target : r.target.parentElement;
        if (e && !e.closest('.katex, script, style, textarea, svg')) render(e);
      })).observe(document.body, { childList: true, characterData: true, subtree: true });
    });
})();
