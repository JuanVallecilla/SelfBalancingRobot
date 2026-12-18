// Read-only view of the sketch that is running, with C++ syntax colours, the
// tuning lines tagged with their live values and known bugs marked.

const KEYWORDS = new Set(
  (
    'if else for while do return break continue switch case default const static volatile ' +
    'unsigned signed void bool char int long short float double uint8_t uint16_t uint32_t ' +
    'int8_t int16_t int32_t true false NULL struct class public private sizeof'
  ).split(' '),
);

const TOKEN =
  /(\/\/[^\n]*|\/\*[\s\S]*?\*\/)|("(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*')|(^[ \t]*#[^\n]*)|(\b0x[0-9a-fA-F]+\b|\b\d+(?:\.\d+)?(?:[eE][-+]?\d+)?[fFuUlL]*\b)|([A-Za-z_]\w*)/gm;

const escape = (text) => text.replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[c]);

// Splits the source into lines of HTML. Comments that span lines are closed and
// reopened on each line so every line stands alone.
export function highlightLines(raw) {
  const source = raw.replace(/\r\n?/g, '\n');
  const lines = [''];
  const add = (text, cls) => {
    text.split('\n').forEach((part, i) => {
      if (i) lines.push('');
      if (part) lines[lines.length - 1] += cls ? `<span class="${cls}">${escape(part)}</span>` : escape(part);
    });
  };
  let at = 0;
  for (const m of source.matchAll(TOKEN)) {
    add(source.slice(at, m.index));
    const [text, comment, string, preprocessor, number, word] = m;
    if (comment) add(text, 'c');
    else if (string) add(text, 's');
    else if (preprocessor) add(text, 'p');
    else if (number) add(text, 'n');
    else if (word) add(text, KEYWORDS.has(word) ? 'k' : '');
    at = m.index + text.length;
  }
  add(source.slice(at));
  return lines;
}

// Line numbers (1-based) of `type name = value;` declarations for the given names.
export function findDeclarations(source, names) {
  const found = {};
  source.split(/\r?\n/).forEach((line, i) => {
    const m = line.match(/^\s*(?:float|double|int)\s+(\w+)\s*=\s*([-\d.]+)\s*;/);
    if (m && names.includes(m[1]) && !(m[1] in found)) found[m[1]] = { line: i + 1, value: Number(m[2]) };
  });
  return found;
}

// Renders `source` into `el`. marks: { [line]: { kind: 'bug' | 'warn', note } }.
// Returns setTag(line, text) to put a short live note at the end of a line.
export function renderCode(el, source, marks = {}) {
  const lines = highlightLines(source);
  el.innerHTML = lines
    .map((html, i) => {
      const n = i + 1;
      const mark = marks[n];
      const cls = mark ? ` line-${mark.kind}` : '';
      const note = mark?.note ? `<span class="tag">${escape(mark.note)}</span>` : '';
      return `<span class="line${cls}" data-line="${n}">${html}${note}<span class="tag live-tag" hidden></span></span>`;
    })
    .join('\n');
  const lineEl = (n) => el.querySelector(`[data-line="${n}"]`);
  return {
    setTag(n, text) {
      const line = lineEl(n);
      if (!line) return;
      const tag = line.querySelector('.live-tag');
      tag.hidden = !text;
      tag.textContent = text || '';
      line.classList.toggle('line-live', Boolean(text));
    },
    // Brings line n into view. Without `page`, only scrolls the panel the code
    // sits in (desktop), never the page itself.
    scrollTo(n, { page = false } = {}) {
      const line = lineEl(n);
      if (!line) return;
      if (page) {
        line.scrollIntoView({ block: 'center', inline: 'nearest', behavior: 'smooth' });
        return;
      }
      const box = el.closest('.tab');
      if (!box || box.scrollHeight <= box.clientHeight) return;
      const top = line.getBoundingClientRect().top - box.getBoundingClientRect().top + box.scrollTop;
      box.scrollTop = Math.max(0, top - box.clientHeight / 3);
    },
  };
}
