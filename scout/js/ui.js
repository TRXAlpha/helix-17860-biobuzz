// Small building blocks: safe HTML, formats and the few charts.
class Raw extends String {}
const show = v => v instanceof Raw ? v : Array.isArray(v) ? v.map(show).join('') : v === false || v === null || v === undefined ? '' : String(v).replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);
export const html = (s, ...v) => new Raw(s.reduce((a, x, i) => a + x + (i < v.length ? show(v[i]) : ''), ''));   // every value is escaped, except other html`...`

export const pc = x => x > 0 && x < .01 ? '<1%' : x < 1 && x > .99 ? '>99%' : Math.round(100 * x) + '%';
export const nth = n => n + (n % 100 > 10 && n % 100 < 14 ? 'th' : ['th', 'st', 'nd', 'rd'][n % 10] || 'th');
export const sign = (x, d = 1) => (x < 0 ? '−' : '+') + Math.abs(x).toFixed(d);
export const clock = (ms, zone) => new Date(ms).toLocaleTimeString('en-GB', { hour: '2-digit', minute: '2-digit', timeZone: zone });
export const date = (d, long) => new Date(d * 864e5).toLocaleDateString('en-GB', { day: 'numeric', month: 'short', ...(long && { weekday: 'short' }), timeZone: 'UTC' });

const HEX = 'M8 0 15 4V12L8 16 1 12V4Z';
export const logo = html`<svg viewBox="0 0 32 32" aria-hidden="true"><path d="M16 1 29 8.5v15L16 31 3 23.5v-15Z" fill="var(--honey)"/><path d="M9.5 13.5c4-5 9 5 13 0M9.5 19c4-5 9 5 13 0" fill="none" stroke="var(--on-honey)" stroke-width="2.6" stroke-linecap="round"/></svg>`;

// chance to win as a comb: 20 cells, 5 % each
export function comb(p) {
  const n = Math.min(19, Math.max(1, Math.round(p * 20)));
  return html`<svg class="comb" viewBox="0 0 320 16" role="img" aria-label="Red ${pc(p)}, blue ${pc(1 - p)}">${Array.from({ length: 20 }, (_, i) => html`<path transform="translate(${i * 16})" d="${HEX}" class="${i < n ? 'r' : 'b'}"/>`)}</svg>`;
}

// where this team can finish: one column for each rank
export function ranks(fc) {
  const runs = fc.ranks.reduce((a, b) => a + b, 0), N = fc.ranks.length, top = Math.max(...fc.ranks), W = 320, w = W / N, h = 64;
  return html`<svg class="chart" viewBox="0 0 ${W} ${h + 16}" role="img" aria-label="Final rank: most likely ${nth(fc.mid)}, between ${nth(fc.low)} and ${nth(fc.high)}">
    ${[...fc.ranks].map((c, i) => { const y = Math.max(c ? 2 : 0, h * c / top); return html`<g data-tip="${nth(i + 1)}: ${pc(c / runs)}"><rect x="${i * w}" y="0" width="${w}" height="${h}" fill="transparent"/><path class="${i + 1 >= fc.low && i + 1 <= fc.high ? 'on' : 'off'}" d="${bar(i * w + 1, h - y, Math.min(24, w - 2), y)}"/></g>`; })}
    <line x1="0" x2="${W}" y1="${h}" y2="${h}" class="axis"/>
    ${[1, Math.ceil(N / 2), N].map(k => html`<text x="${Math.min(W - 12, Math.max(4, (k - .5) * w))}" y="${h + 13}" text-anchor="${k === 1 ? 'start' : k === N ? 'end' : 'middle'}">${nth(k)}</text>`)}</svg>`;
}
const bar = (x, y, w, h) => { const r = Math.min(4, w / 2, h); return h ? `M${x} ${y + h}V${y + r}q0 ${-r} ${r} ${-r}h${w - 2 * r}q${r} 0 ${r} ${r}V${y + h}Z` : ''; };

// points of our practice runs, oldest first: one column each
export function runChart(P) {
  const W = 320, h = 84, L = 26, top = Math.max(20, ...P.map(p => p.y)), w = Math.min(34, (W - L) / P.length), step = [10, 20, 40, 50, 100].find(s => top / s <= 3) || 100, Y = v => h - (h - 8) * v / top;
  return html`<svg class="chart" viewBox="0 0 ${W} ${h + 6}" role="img" aria-label="Points of the last ${P.length} full runs, the newest has ${P.at(-1).y}">${Array.from({ length: Math.floor(top / step) + 1 }, (_, i) => i * step).map(v => html`<line x1="${L}" x2="${W}" y1="${Y(v)}" y2="${Y(v)}" class="grid"/><text x="${L - 4}" y="${Y(v) + 3.5}" text-anchor="end">${v}</text>`)}
    ${P.map((p, i) => html`<g data-tip="${p.tip}"><rect x="${L + i * w}" y="0" width="${w}" height="${h}" fill="transparent"/><path class="on" d="${bar(L + i * w + 2, Y(p.y), w - 4, h - Y(p.y))}"/></g>`)}</svg>`;
}

// likely range of the final rank, on a line from 1 to N
export const range = (fc, N) => html`<span class="range" data-tip="80% chance: ${nth(fc.low)} to ${nth(fc.high)}"><i style="left:${100 * (fc.low - 1) / N}%;width:${100 * (fc.high - fc.low + 1) / N}%"></i><b style="left:${100 * (fc.mid - .5) / N}%"></b></span>`;

// rating after each event, with the band that the model is unsure about
export function history(pts, names) {
  if (pts.length < 2) return '';
  const W = 320, H = 130, L = 26, x0 = pts[0].day, x1 = pts.at(-1).day, hi = Math.max(...pts.map(p => p.y + p.sd)) * 1.08, X = d => L + 6 + (W - L - 40) * (d - x0) / (x1 - x0 || 1), Y = v => H - 18 - (H - 26) * Math.max(0, v) / hi;
  const step = [10, 20, 25, 50, 100].find(s => hi / s <= 4) || 100, ticks = Array.from({ length: Math.floor(hi / step) + 1 }, (_, i) => i * step), line = (f, r) => (r ? [...pts].reverse() : pts).map((p, i) => `${i || r ? 'L' : 'M'}${X(p.day).toFixed(1)} ${Y(f(p)).toFixed(1)}`).join('');
  const last = pts.at(-1);
  return html`<svg class="chart" viewBox="0 0 ${W} ${H}" role="img" aria-label="Rating after each event, now ${Math.round(last.y)} points">
    ${ticks.map(t => html`<line x1="${L}" x2="${W}" y1="${Y(t)}" y2="${Y(t)}" class="grid"/><text x="${L - 4}" y="${Y(t) + 3.5}" text-anchor="end">${t}</text>`)}
    <path class="band" d="${line(p => p.y + p.sd)}${line(p => p.y - p.sd, 1)}Z"/><path class="line" d="${line(p => p.y)}"/>
    ${pts.map(p => html`<g data-tip="${names(p)}: ${Math.round(p.y)} ± ${Math.round(p.sd)} points"><circle cx="${X(p.day)}" cy="${Y(p.y)}" r="16" fill="transparent"/><circle class="dot" cx="${X(p.day)}" cy="${Y(p.y)}" r="4.5"/></g>`)}
    <text class="end" x="${X(last.day) + 9}" y="${Y(last.y) + 4}">${Math.round(last.y)}</text><text x="${X(x0)}" y="${H - 4}">${date(x0)}</text><text x="${X(x1)}" y="${H - 4}" text-anchor="end">${date(x1)}</text></svg>`;
}

// said against happened: an honest app sits on the diagonal
export function honesty(b) {
  const W = 320, H = 190, L = 34, q = v => (v - .5) / .5, X = v => L + (W - L - 12) * q(v), Y = v => H - 22 - (H - 34) * q(v), t = [.5, .6, .7, .8, .9, 1];
  return html`<svg class="chart" viewBox="0 0 ${W} ${H}" role="img" aria-label="Said chance against what happened">
    ${t.map(v => html`<line x1="${L}" x2="${W - 12}" y1="${Y(v)}" y2="${Y(v)}" class="grid"/><text x="${L - 5}" y="${Y(v) + 3.5}" text-anchor="end">${100 * v}</text><text x="${X(v)}" y="${H - 6}" text-anchor="middle">${100 * v}</text>`)}
    <line x1="${X(.5)}" y1="${Y(.5)}" x2="${X(1)}" y2="${Y(1)}" class="ref"/>
    ${b.filter(x => x[0]).map(([n, said, was]) => html`<g data-tip="Said ${pc(said)}, happened ${pc(was)} (${n} matches)"><circle cx="${X(said)}" cy="${Y(was)}" r="14" fill="transparent"/><circle class="dot" cx="${X(said)}" cy="${Y(Math.max(.5, was))}" r="4.5"/></g>`)}</svg>`;
}

// one floating label for every [data-tip]: mouse, finger and keyboard
export function tips() {
  const el = document.body.appendChild(Object.assign(document.createElement('div'), { className: 'tip', role: 'status', hidden: true }));
  const at = e => { const t = e.target.closest?.('[data-tip]'); if (!t) { el.hidden = true; return; } el.textContent = t.dataset.tip; el.hidden = false; const r = t.getBoundingClientRect(), w = el.offsetWidth; el.style.left = Math.max(8, Math.min(innerWidth - w - 8, r.left + r.width / 2 - w / 2)) + 'px'; el.style.top = Math.max(8, r.top - el.offsetHeight - 8) + 'px'; };
  addEventListener('pointerover', at); addEventListener('pointerdown', at); addEventListener('scroll', () => { el.hidden = true; }, { passive: true });
}

const icon = d => html`<svg viewBox="0 0 24 24" aria-hidden="true"><path d="${d}"/></svg>`;
export const ICON = {
  scout: icon('M8 4.5H6v16h12v-16h-2M9 3h6v3.5H9ZM9 12.5l2.2 2.2L15.2 10.5'), now: icon('M12 2.8 20 7.4v9.2l-8 4.6-8-4.6V7.4ZM12 8v4.4l3 1.8'), rank: icon('M5 20v-7M12 20V5M19 20v-11'), picks: icon('M9 4.5 14 7.4v5.8l-5 2.9-5-2.9V7.4ZM18.5 14v6M15.5 17h6'),
  matches: icon('M4 6.5h16M4 12h16M4 17.5h10'), teams: icon('M9 11.5a3.6 3.6 0 1 0 0-7.2 3.6 3.6 0 0 0 0 7.2ZM2.8 20c.4-3.6 3-5.6 6.2-5.6s5.8 2 6.2 5.6M16 4.7a3.4 3.4 0 0 1 0 6.4M17.6 14.8c2 .6 3.3 2.4 3.6 5.2'),
  more: icon('M5 12h.01M12 12h.01M19 12h.01'), back: icon('M15 5l-7 7 7 7'), down: icon('M7 10l5 5 5-5'),
};
