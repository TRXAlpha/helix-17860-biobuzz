// What to do. Every line comes from a number: how many ranking points (RP) a change is worth.
import { bonus, phi, pair, PTS, PAR } from './model.js';
import { random } from './forecast.js';

const ITEM = ['LEAVE', 'PARK in auto', 'PARK at the end'];

// expected RP of alliance a against b. a, b: { own: [[..], [..]], hive, noise }
const mean = s => s.hive + s.own.reduce((x, o) => x + o.reduce((y, q, i) => y + q * PTS[i], 0), 0);
function rp(a, b) {
  const A = mean(a), B = mean(b), sd = Math.sqrt(2 * PAR.noise0 + PAR.noise1 * (Math.max(10, A) + Math.max(10, B)) + a.v + b.v), x = bonus(a.own[0], a.own[1], a.hive, Math.sqrt(PAR.noise0 + PAR.noise1 * Math.max(10, A) + a.v));
  return { win: phi((A - B) / sd), ...x, rp: 3 * phi((A - B) / sd) + x.swarm + x.pol1 + x.pol2 };
}
const side = (x, y) => ({ own: [x.odds, y.odds], hive: pair(x.hive, y.hive).hive, v: x.sd ** 2 + y.sd ** 2 });

// the best changes for one match. us, them: two teams each (from readEvent().teams)
export function forMatch(us, them) {
  const a = side(...us), b = side(...them), now = rp(a, b), out = [];
  us.forEach((t, i) => t.odds.forEach((q, k) => {
    const own = a.own.map(o => [...o]); own[i][k] = 1; const x = rp({ ...a, own }, b);
    out.push({ t: t.t, i, what: ITEM[k], from: q, gain: x.rp - now.rp, win: x.win - now.win });
  }));
  const tip = rp({ ...a, hive: a.hive + 20 }, b); out.push({ what: 'one more HIVE TIP', gain: tip.rp - now.rp, win: tip.win - now.win, tip: true });
  const all = rp({ ...a, own: [[1, 1, 1], [1, 1, 1]] }, b);
  return { now, all, list: out.sort((x, y) => y.gain - x.gain) };
}

// the same for an average match of the event: what should this robot learn first?
export function forSeason(me, field, runs = 60) {
  const rnd = random(me.t), others = field.filter(x => x.t !== me.t); if (others.length < 3) return { list: [] };
  const sum = [0, 0, 0, 0], take = () => { const a = [...others]; return [0, 1, 2].map(() => a.splice(Math.floor(rnd() * a.length), 1)[0]); }; let base = 0;
  for (let r = 0; r < runs; r++) {
    const [p, x, y] = take(), a = side(me, p), b = side(x, y), now = rp(a, b).rp; base += now / runs;
    for (let k = 0; k < 3; k++) { const o = [...me.odds]; o[k] = 1; sum[k] += (rp({ ...a, own: [o, p.odds] }, b).rp - now) / runs; }
    sum[3] += (rp({ ...a, hive: a.hive + 20 }, b).rp - now) / runs;
  }
  return { base, list: [...ITEM.map((what, k) => ({ what, from: me.odds[k], gain: sum[k] })), { what: 'one more HIVE TIP', gain: sum[3], tip: true }].sort((a, b) => b.gain - a.gain) };
}
