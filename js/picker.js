// Makes a drop-down menu easy to see: an instruction, a marked menu, and a row
// with a few of the other choices.
window.decoratePicker = function (select, instruction) {
  const control = select.closest('.control') || select.parentNode;
  const label = control.querySelector('label') || document.querySelector('label[for="' + select.id + '"]');
  if (label) label.textContent = instruction;
  control.classList.add('picker');
  const row = document.createElement('div');
  row.className = 'picker-more';
  select.after(row);
  const chip = (text, act) => {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = text;
    b.addEventListener('click', act);
    row.append(b);
    return b;
  };
  function draw() {
    const others = [...select.options].filter(o => !o.selected), n = others.length;
    row.textContent = '';
    if (!n) return;
    row.append('Also: ');
    // The choices that follow the selected one in the menu.
    const after = others.findIndex(o => o.index > select.selectedIndex);
    const start = after < 0 ? 0 : after, shown = Math.min(3, n);
    for (let i = 0; i < shown; i++) {
      const o = others[(start + i) % n];
      chip(o.text, () => { select.value = o.value; select.dispatchEvent(new Event('change')); });
    }
    if (n > shown) chip('\u2026 ' + (n - shown) + ' more \u25BE', () => {
      select.focus();
      try { select.showPicker(); } catch (e) { select.click(); }
    }).className = 'picker-all';
  }
  select.addEventListener('change', draw);
  new MutationObserver(draw).observe(select, { childList: true });
  draw();
  return draw;
};
