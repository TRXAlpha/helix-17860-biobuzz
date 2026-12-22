// Data from FTCScout (free, no key). Works in the browser and in Node.
export const SEASON = 2026;
const API = 'https://api.ftcscout.org/graphql';
const DAY = 864e5;

export async function ask(query, tries = 3, wait = 30000) {
  for (let k = 0; ; k++) try {
    const r = await fetch(API, { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify({ query }), signal: AbortSignal.timeout(wait) });
    const j = await r.json(); if (j.errors) throw new Error(j.errors[0].message); return j.data;
  } catch (e) { if (k >= tries) throw e; await new Promise(f => setTimeout(f, 800 * 2 ** k)); }
}

const SIDE = 'autoLeave1 autoLeave2 autoParkPoints1 autoParkPoints2 dcParkPoints1 dcParkPoints2 tips swarmRp pollinator1Rp pollinator2Rp autoPoints totalPointsNp totalPoints';
export const MATCH = `id tournamentLevel series matchNum hasBeenPlayed scheduledStartTime actualStartTime
  scores { ... on MatchScores${SEASON} { red { ${SIDE} } blue { ${SIDE} } } } teams { teamNumber alliance station surrogate noShow dq onField }`;
export const EVENT = 'code name type start end timezone regionCode leagueCode remote finished location { venue city country }';

export const Q = {                                          // the questions that the app asks
  event: c => `{ e: ${one(c)} { ${EVENT} liveStreamURL teams { teamNumber team { name location { city country } } } matches { ${MATCH} } } }`,
  past: c => `{ e: ${one(c)} { teams { teamNumber team { matches(season: ${SEASON}) { match { event { code type start end regionCode } ${MATCH} } } } } } }`,
  team: t => `{ t: teamByNumber(number: ${+t}) { number name rookieYear location { city country } events(season: ${SEASON}) { event { ${EVENT} hasMatches } } matches(season: ${SEASON}) { match { event { code name type start end regionCode } ${MATCH} } } } }`,
  meets: r => `{ l: eventsSearch(season: ${SEASON}, region: ${r}, type: LeagueMeet) { ${EVENT} } }`,
  find: s => `{ teams: teamsSearch(searchText: ${JSON.stringify(s)}, limit: 40) { number name location { city country } } events: eventsSearch(season: ${SEASON}, searchText: ${JSON.stringify(s)}, limit: 40) { ${EVENT} } }`,
};
export const one = code => `eventByCode(season: ${SEASON}, code: ${JSON.stringify(code)})`;
export const day = s => Date.parse(s.length > 10 ? s : s + 'T06:00:00Z') / DAY;

// FTCScout match -> the short form that the model uses. null when it is not a 2 v 2 match.
export function convert(m, e) {
  const start = day(e.start), at = m.scheduledStartTime || m.actualStartTime, po = m.tournamentLevel !== 'Quals';
  const side = (color, s) => {
    const T = m.teams.filter(t => t.alliance === color).sort((a, b) => (a.station !== 'One') - (b.station !== 'One')); if (T.length !== 2) return null;
    const own = [1, 2].map(i => s ? [s['autoLeave' + i], s['autoParkPoints' + i], s['dcParkPoints' + i]].map(x => +(x > 0)) : [0, 0, 0]);
    return { ts: T.map(t => t.teamNumber), sur: T.map(t => +t.surrogate), dq: T.map(t => +t.dq), absent: T.map(t => +t.noShow),
      gone: T.map((t, i) => +((t.noShow || !t.onField) && !own[i].includes(1))), own,       // the flags are often wrong: trust a robot that scored
      ...(s && { np: s.totalPointsNp, tot: s.totalPoints, auto: s.autoPoints, tips: s.tips, rp: [+s.swarmRp, +s.pollinator1Rp, +s.pollinator2Rp] }) };
  };
  const red = side('Red', m.scores?.red), blue = side('Blue', m.scores?.blue); if (!red || !blue) return null;
  let d = at ? Date.parse(at) / DAY : start; if (Math.abs(d - start) > 8) d = start;
  return { ev: e.code, region: e.regionCode || '?', id: m.id, po, final: m.tournamentLevel === 'Finals', series: m.series, num: m.matchNum, at: at && Date.parse(at), real: m.actualStartTime && Date.parse(m.actualStartTime), day: d, played: !!m.scores, red, blue };
}
export const inOrder = (a, b) => a.po - b.po || a.id - b.id;
export const matches = e => e.matches.map(m => convert(m, e)).filter(Boolean).sort(inOrder);

// all finished events that `known` does not hold yet, with their matches. Gentle: 12 events a call, 3 calls at a time.
export async function newEvents(known, since, before, note = () => {}) {
  const from = since ? `, start: "${new Date(since * DAY).toISOString().slice(0, 10)}"` : '';
  const { list } = await ask(`{ list: eventsSearch(season: ${SEASON}, hasMatches: true${from}) { ${EVENT} } }`);
  const todo = list.filter(e => !e.remote && !known.has(e.code) && day(e.end) + .9 < before).sort((a, b) => day(a.start) - day(b.start) || (a.code < b.code ? -1 : 1));
  const out = []; let i = 0; const N = 12;
  const work = async () => { while (i < todo.length) {
    const part = todo.slice(i, i += N), d = await ask('{' + part.map((e, k) => `e${k}: ${one(e.code)} { matches { ${MATCH} } }`).join(' ') + '}');
    part.forEach((e, k) => out.push({ ...e, matches: d['e' + k]?.matches || [] })); note(out.length, todo.length);
  } };
  await Promise.all([work(), work(), work()]);
  return out.sort((a, b) => day(a.start) - day(b.start) || (a.code < b.code ? -1 : 1));
}
