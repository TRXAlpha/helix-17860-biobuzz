// The BIOBUZZ rules that the app needs. Source: Competition Manual TU14, sections 4, 13 and 14.

export const LEVELS = { LeagueMeet: 'League Meet', LeagueTournament: 'League Tournament', Qualifier: 'Qualifier', SuperQualifier: 'Super Qualifier', Championship: 'Championship', FIRSTChampionship: 'World Championship', Premier: 'Premier Event', NonAdvancement: 'Scrimmage', Scrimmage: 'Scrimmage', OffSeason: 'Off-season Event' };
export const quals = type => ({ FIRSTChampionship: 10, Premier: 9, Championship: 6 })[type] || 5;              // matches a team, measured on 1,900 events
export const hasPlayoffs = type => !['LeagueMeet', 'NonAdvancement', 'Scrimmage'].includes(type);             // only 1 in 6 scrimmages has them
export const hasMatches = type => !['Kickoff', 'Workshop', 'DemoExhibition', 'VolunteerSignup', 'PracticeDay', 'InnovationChallenge'].includes(type);

// what one match gives to robot i of this side
export function line(side, other, i) {
  if (side.dq[i] || side.absent[i]) return { rp: 0, np: 0, tips: 0, auto: 0 };
  const result = side.tot > other.tot ? 3 : side.tot === other.tot ? 1 : 0;
  return { rp: result + side.rp[0] + side.rp[1] + side.rp[2], np: side.np, tips: side.tips, auto: side.auto };
}
export const better = (a, b) => b.rp - a.rp || b.np - a.np || b.tips - a.tips || b.auto - a.auto;
export const TOP = 10;                                      // league: the best 10 League Meet matches count

export const top10 = lines => [...lines].sort(better).slice(0, TOP);

// ranking after these matches. carry: Map team -> league lines. A team with fewer than 10 gets zeros for the rest.
export function table(matches, teams, carry) {
  const T = new Map(teams.map(t => [t, []]));
  for (const m of matches) if (m.played && !m.po) for (const [s, o] of [[m.red, m.blue], [m.blue, m.red]])
    s.ts.forEach((t, i) => { if (!T.has(t)) T.set(t, []); if (!s.sur[i]) T.get(t).push(line(s, o, i)); });
  const rows = [...T].map(([t, own]) => {
    const all = carry ? own.concat(carry.get(t) || []) : own, n = own.length + (carry ? TOP : 0), r = { t, played: own.length, n };
    for (const k of ['rp', 'np', 'tips', 'auto']) r[k] = n ? all.reduce((s, x) => s + x[k], 0) / n : 0;
    return r;
  }).sort(better);
  rows.forEach((r, i) => { r.rank = i + 1; });
  return rows;
}

export const allianceCount = n => n <= 10 ? 2 : n <= 20 ? 4 : n <= 40 ? 6 : 8;

// double elimination: [blue, red] of each match. A1 = alliance 1, W3 / L3 = winner / loser of match 3.
const B = s => s.split(' ').map(x => x.split('-'));
export const BRACKET = {
  2: B('A2-A1'),
  4: B('A4-A1 A3-A2 L2-L1 W2-W1 W3-L4 W5-W4'),
  6: B('A5-A4 A6-A3 W1-A1 W2-A2 L2-L3 L1-L4 W4-W3 W5-W6 W8-L7 W9-W7'),
  8: B('A8-A1 A5-A4 A7-A2 A6-A3 L2-L1 L4-L3 W2-W1 W4-W3 W6-L7 W5-L8 W8-W7 W9-W10 W12-L11 W13-W11'),
};

// redWins(blue, red, i, game) decides one game of match i. Gives the alliances in final order: [1st, 2nd, 3rd, 4th]
export function playBracket(n, redWins) {
  const list = BRACKET[n], last = list.length - 1, got = {}, who = x => x[0] === 'A' ? +x.slice(1) : got[x];
  for (let i = 0; i < last; i++) {
    const [b, r] = list[i].map(who), w = redWins(b, r, i, 0);
    got['W' + (i + 1)] = w ? r : b; got['L' + (i + 1)] = w ? b : r;
  }
  const [b, r] = list[last].map(who); let red = n === 2 ? 0 : 1, blue = 0, g = 0;    // red won the upper bracket: blue must beat it twice
  while (red < 2 && blue < 2) redWins(b, r, last, g++) ? red++ : blue++;
  return [red > blue ? r : b, red > blue ? b : r, got['L' + last], got[n === 4 ? 'L3' : 'L' + (last - 1)]].slice(0, n === 2 ? 2 : 4);
}

// advancement points from robot play (table 4-3). Awards come on top.
const erfinv = x => { const a = .147, l = Math.log(1 - x * x), b = 2 / (Math.PI * a) + l / 2; let y = Math.sign(x) * Math.sqrt(Math.sqrt(b * b - l / a) - b);
  for (let i = 0; i < 3; i++) y -= (erf(y) - x) / (2 / Math.sqrt(Math.PI) * Math.exp(-y * y)); return y; };
const erf = x => { let s = x, t = x; for (let n = 1; n < 60; n++) { t *= -x * x / n; s += t / (2 * n + 1); } return 2 / Math.sqrt(Math.PI) * s; };
export const qualPoints = (rank, n) => Math.ceil(7 / erfinv(1 / 1.07) * erfinv((n - 2 * rank + 2) / (1.07 * n)) + 9);
export const pickPoints = k => 21 - k;                      // alliance number for the lead, draft position for the pick
export const PLAYOFF = [40, 20, 10, 5];
