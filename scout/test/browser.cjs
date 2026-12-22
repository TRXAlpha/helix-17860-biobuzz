// node scout/test/browser.cjs      The whole app in a real browser. Needs Playwright. FTCScout is replaced by the saved answers.
const { chromium, devices } = require('playwright'), http = require('http'), fs = require('fs'), path = require('path'), zlib = require('zlib'), assert = require('assert/strict');
const root = path.join(__dirname, '..'), TYPE = { html: 'text/html', js: 'text/javascript', css: 'text/css', json: 'application/json', svg: 'image/svg+xml', png: 'image/png', webmanifest: 'application/manifest+json' };
const saved = Object.fromEntries(['ROPLM1', 'ROBRLT', 'USGAATLLT'].map(c => [c, JSON.parse(zlib.gunzipSync(fs.readFileSync(path.join(__dirname, 'data', c + '.json.gz'))))])), ev = c => saved[c].event.e || saved[c].event, past = c => saved[c].past.e || saved[c].past;
const NOW = Date.parse('2026-12-22T10:00:00Z'), info = c => { const { teams, matches, ...e } = ev(c); return e; };
const team = (t, codes) => ({ number: t, name: 'Team ' + t, rookieYear: 2019, location: { city: 'Somewhere', country: 'Romania' }, events: codes.map(c => ({ event: { ...info(c), hasMatches: ev(c).matches.length > 0 } })), matches: (past(codes[codes.length - 1]).teams.find(x => x.teamNumber === t)?.team.matches || []).map(x => ({ match: { ...x.match, event: { name: 'Old meet', ...x.match.event } } })) });
const EVIL = '<img src=x onerror="window.hacked=1">';

function server(net) {                                      // static files, and no api/season
  return new Promise(ok => { const s = http.createServer((q, r) => { if (net.dead) return q.socket.destroy(); let f = path.join(root, decodeURIComponent(q.url.split('?')[0])); if (f.endsWith('/')) f += 'index.html'; fs.readFile(f, (e, d) => { r.writeHead(e || f.includes('/api/') ? 404 : 200, { 'content-type': TYPE[f.split('.').pop()] || 'text/plain' }); r.end(e || f.includes('/api/') ? '' : d); }); }).listen(0, () => ok(s)); });
}
async function phone(browser, net, { live, evil, wide, dark, late, clock = NOW } = {}) {
  const c = await browser.newContext({ ...(wide ? { viewport: { width: 1280, height: 900 } } : devices['iPhone 13']), colorScheme: dark ? 'dark' : 'light', locale: 'en-GB' }), log = [];
  await c.addInitScript(d => { const D = Date; class F extends D { constructor(...a) { a.length ? super(...a) : super(D.now() + d); } static now() { return D.now() + d; } } window.Date = F; }, clock - Date.now());
  await c.route('https://api.ftcscout.org/**', async r => {
    net.calls++; if (net.dead) return r.abort(); if (net.slow) await new Promise(f => setTimeout(f, net.slow)); const q = JSON.parse(r.request().postData()).query, code = q.match(/code: "(\w+)"/)?.[1], n = +q.match(/teamByNumber\(number: (\d+)/)?.[1]; let data;
    if (n) data = { t: n === 17860 ? team(n, late ? ['ROBRLT'] : ['ROPLM1', 'ROBRLT']) : n === 14100 ? team(n, ['USGAATLLT']) : n === 404 ? null : { ...team(n, ['ROPLM1']), name: evil ? EVIL : 'Team ' + n } };
    else if (q.includes('{ l:')) data = { l: [{ ...info('ROPLM1'), code: 'ROBRM3', name: evil ? EVIL : 'KodiByte Meet', start: '2027-01-16', end: '2027-01-16', leagueCode: info('ROBRLT').leagueCode, location: { city: 'Brăila' } }] };
    else if (q.includes('teamsSearch')) data = { teams: [['Brave Bots', 'USA'], ['Vélocity Bucks', 'Mexico'], ['Velocity', 'Romania'], ...Array(30).fill(['Escape Velocity', 'USA'])].map(([name, country], i) => ({ number: 100 + i, name, location: { city: 'X', country } })), events: [info('ROPLM1')] }; else if (q.includes('{ list:')) data = { list: [] };
    else if (q.includes('team { matches')) data = { e: past(code) }; else data = { e: structuredClone(ev(code)) };
    if (evil && data.e?.matches) { data.e.name = EVIL; data.e.teams.forEach(t => { t.team.name = EVIL; }); } if (live && data.e?.matches) live(data.e);
    r.fulfill({ status: 200, contentType: 'application/json', headers: { 'access-control-allow-origin': '*' }, body: JSON.stringify({ data }) });
  });
  const p = await c.newPage(); p.setDefaultTimeout(12000); p.on('pageerror', e => log.push('page error: ' + e.stack)); p.on('console', m => { if (['error', 'warning'].includes(m.type()) && !/404|Failed to load|net::|Failed to fetch|signal/.test(m.text())) log.push(m.type() + ': ' + m.text()); });
  return { c, p, log, text: s => p.locator(s || 'main').innerText(), tab: async h => { await p.evaluate(x => { location.hash = x; }, h); await p.waitForTimeout(80); }, wide: () => p.evaluate(() => document.documentElement.scrollWidth - innerWidth) };
}

const tests = {
  async 'first start: type a number, get the event'(b, url, net) {
    const { p, text, log } = await phone(b, net); await p.goto(url); await p.fill('input[name=team]', '17860'); await p.click('button.go'); await p.waitForSelector('.card');
    const t = await text(); assert.match(t, /League Tournament in 60 days/); assert.match(t, /You have 6 league matches/); assert.match(t, /Two more HIVE TIPS/); await p.waitForSelector('text=KodiByte Meet'); assert.match(t, /None\s*6 matches/); assert.match(await text(), /your league/); await p.reload(); await p.waitForSelector('.card'); assert.match(await text(), /You have 6 league/); return log;
  },
  async 'the team list is older than the matches: no endless sum'(b, url, net) {
    const { p, text, log } = await phone(b, net, { late: 1 }); await p.goto(url + '?team=17860'); await p.waitForSelector('.versus'); await p.waitForFunction(() => !document.querySelector('.versus').innerText.includes('…')); assert.match(await text('.versus'), /11 matches/); return log;
  },
  async 'every screen: no error, no sideways scroll, phone and desktop, light and dark'(b, url, net) {
    const all = await pool(3, [{}, { dark: 1 }, { wide: 1 }].flatMap(o => ['?team=17860', '?team=17860&event=ROPLM1&at=13', '?team=17860&event=ROPLM1', '?team=14100&event=USGAATLLT&at=23', '?team=14100&event=USGAATLLT', '?event=USGAATLLT'].map(q => [o, q])), async ([o, q]) => {
      const { p, log, tab, text, wide, c } = await phone(b, net, o); await p.goto(url + q); await p.waitForSelector('.card'); for (const h of ['#/now', '#/scout', '#/rank', '#/picks', '#/matches', '#/teams', '#/team/17860', '#/team/112', '#/match/1', '#/about']) { await tab(h); assert.ok((await text()).length > 60, q + h); assert.doesNotMatch(await text(), /NaN|undefined|Infinity|\[object/, q + h); assert.ok(await wide() <= 0, `${q}${h} is ${await wide()} px too wide`); } await c.close(); return log; }); return all.flat();
  },
  async 'a running event: next match, new result, picks'(b, url, net) {
    let played = 13; const live = e => { e.matches.sort((x, y) => x.id - y.id).forEach((m, i) => { if (i >= played) { m.scores = null; m.hasBeenPlayed = false; m.actualStartTime = null; } }); }, { p, text, log, tab } = await phone(b, net, { live, clock: Date.parse('2026-11-28T13:10:00Z') });
    await p.goto(url + '?team=17860'); await p.waitForSelector('.hero'); assert.match(await text('.hero'), /Your next match[\s\S]*Q18[\s\S]*Ask 37249 to PARK/); assert.match(await text('#pill'), /Live/); played = 18; await p.click('#pill'); await p.waitForFunction(() => document.querySelector('.hero')?.innerText.includes('Q24')); await tab('#/picks'); assert.match(await text(), /League Meet has no playoffs/); return log;
  },
  async 'selection: tap Taken, undo'(b, url, net) {
    const { p, text, log, tab } = await phone(b, net); await p.goto(url + '?team=14100&event=USGAATLLT&at=23#/picks'); await p.waitForSelector('button[data-do=take]'); assert.match(await text(), /Alliance 1 picks now/); await p.click('button[data-t="112"]'); await p.waitForSelector('text=Alliance 2 picks now'); assert.equal(await p.locator('button[data-t="112"]').count(), 0); await p.click('button[data-do=undo]'); await p.waitForSelector('text=Alliance 1 picks now'); return log;
  },
  async 'replay slider'(b, url, net) {
    const { p, text, log } = await phone(b, net); await p.goto(url + '?team=17860&event=ROPLM1'); await p.waitForSelector('[data-do=at]'); assert.match(await text(), /4th[\s\S]*3\.83/); assert.match(await text(), /19 of 28/); await p.locator('[data-do=at]').fill('13'); await p.waitForSelector('.hero'); assert.match(await text('#pill'), /Replay 13\/29/); await p.click('#pill'); await p.waitForFunction(() => !document.querySelector('.hero')); return log;
  },
  async 'notes: tag, text, share link, Do not pick'(b, url, net) {
    const { p, text, log, tab } = await phone(b, net); await p.goto(url + '?team=14100&event=USGAATLLT&at=23#/team/112'); await p.waitForSelector('textarea'); await p.click('button[data-v="Do not pick"]'); await p.fill('textarea', 'Tips over ăîș <b>'); await tab('#/picks'); assert.equal(await p.locator('.card:has-text("Best partners") .team:has-text("112")').count(), 0); await tab('#/teams'); assert.match(await text(), /Do not pick/);
    const link = await p.evaluate(() => { const s = localStorage.getItem('waggle.notes'); return '#/notes/' + btoa(unescape(encodeURIComponent(s))).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, ''); }), q = await phone(b, net); await q.p.goto(url + '?team=14100&event=USGAATLLT' + link); await q.p.waitForSelector('.card'); await q.tab('#/team/112'); assert.equal(await q.p.inputValue('textarea'), 'Tips over ăîș <b>'); await q.p.goto(url + '#/notes/broken'); await q.p.reload(); await q.p.waitForSelector('.card'); return [...log, ...q.log];
  },
  async 'our own eyes: judge a match, tap a broken robot, send it to a teammate'(b, url, net) {
    const { p, text, log, tab, wide } = await phone(b, net); await p.goto(url + '?team=17860&event=ROPLM1&at=13'); await p.waitForSelector('.hero'); await tab('#/matches'); await p.click('a.no >> nth=0'); await p.waitForSelector('.who'); const num = async () => +(await p.locator('.robots tr.red td:nth-child(2)').first().innerText()).replace('~', '');
    const was = await num(); await p.click('.who.red button >> nth=4'); await p.waitForSelector('.who.red button[aria-pressed=true]'); const low = await num(); await p.click('.who.red button >> nth=0'); assert.ok(await num() > low); await p.click('.who.red button >> nth=0'); assert.equal(await num(), was); await p.click('.who.red button >> nth=0'); assert.ok(await wide() <= 0);
    await tab('#/team/19082'); await p.click('button[data-do=eye][data-v="0"]'); assert.match(await text(), /You saw this on/); await tab('#/teams'); assert.match(await text(), /broken/);
    const link = await p.evaluate(() => { const g = k => JSON.parse(localStorage.getItem('waggle.' + k) || '{}'); return '#/notes/' + btoa(JSON.stringify({ notes: g('notes'), watch: g('watch'), eyes: g('eyes') })); }), q = await phone(b, net); await q.p.goto(url + '?team=17860&event=ROPLM1' + link); await q.p.waitForSelector('.card'); await q.tab('#/team/19082'); assert.equal(await q.p.getAttribute('button[data-do=eye][data-v="0"]', 'aria-pressed'), 'true'); assert.match(await q.p.evaluate(() => localStorage.getItem('waggle.watch')), /"red":1/);
    const evil = '#/notes/' + Buffer.from(JSON.stringify({ notes: {}, watch: { 'x<img>': { 1: { red: 1 } }, ROPLM1: { 5: { red: 77 } } }, eyes: { 112: { tips: '<img src=x>', at: 9e15 } } })).toString('base64'); await q.p.evaluate(h => { location.hash = h; }, evil); await q.p.waitForTimeout(100); assert.doesNotMatch(await q.p.evaluate(() => localStorage.getItem('waggle.watch') + localStorage.getItem('waggle.eyes')), /img|77/); return [...log, ...q.log];
  },
  async 'match sheet: seat, counters, undo, answers, next match, link to another phone'(b, url, net) {
    const { p, text, log, tab, wide } = await phone(b, net); await p.goto(url + '?team=17860&event=ROPLM1&at=13#/scout'); await p.waitForSelector('button[data-do=seat]'); await p.click('button[data-do=seat] >> nth=0'); await p.click('a.go.big'); await p.waitForSelector('.tap'); const h = await p.evaluate(() => location.hash), sum = () => text('#sum');
    for (let i = 0; i < 4; i++) await p.tap('.tap .in'); await p.tap('.tap .miss'); assert.equal(await sum(), 'Auto 4 of 5. Teleop 0 of 0. 80% in.'); await p.click('button[data-do=untap]'); assert.equal(await sum(), 'Auto 4 of 4. Teleop 0 of 0. 100% in.'); await p.click('.phase button >> nth=1'); assert.equal(await text('#in'), '0'); for (let i = 0; i < 15; i++) await p.tap('.tap .in'); for (let i = 0; i < 7; i++) await p.tap('.tap .miss'); assert.equal(await sum(), 'Auto 4 of 4. Teleop 15 of 22. 73% in.');
    await p.click('button[data-k=broke][data-v="1"]'); await p.click('button[data-k=drive][data-v="2"]'); await p.click('button[data-k=minor][data-v="1"]'); assert.ok(await wide() <= 0); await p.reload(); await p.waitForSelector('.tap'); assert.equal(await sum(), 'Auto 4 of 4. Teleop 15 of 22. 73% in.'); assert.equal(await p.getAttribute('button[data-k=broke][data-v="1"]', 'aria-pressed'), 'true');
    const t = h.split('/')[3]; await p.click('a.go.big'); assert.notEqual(await p.evaluate(() => location.hash), h); assert.equal(await sum(), 'Auto 0 of 0. Teleop 0 of 0.'); await tab('#/team/' + t); assert.match(await text(), /Our match sheets[\s\S]*19\.0[\s\S]*73%[\s\S]*Broke down\s*1\s*of 1/); await tab('#/teams'); assert.match(await text(), /broke 1 of 1/);
    await p.evaluate(() => { navigator.share = async x => { window.sent = x.url; }; }); await tab('#/scout'); await p.click('button[data-do=share]'); await p.waitForFunction(() => window.sent); const link = await p.evaluate(() => window.sent); assert.match(link, /#\/notes\/z\./); assert.ok(link.length < 500, 'short link: ' + link.length);
    const q = await phone(b, net); await q.p.goto(url + '?team=17860&event=ROPLM1&at=13#/scout'); await q.p.waitForSelector('input[name=link]'); await q.p.fill('input[name=link]', link); await q.p.click('form[data-do=paste] button'); await q.p.waitForSelector('#note:has-text("1 new thing")'); await q.tab('#/team/' + t); assert.match(await q.text(), /Our match sheets/); return [...log, ...q.log];
  },
  async 'who can pick us: yes or no'(b, url, net) {
    const { p, text, log, tab } = await phone(b, net); await p.goto(url + '?team=14100&event=USGAATLLT&at=23'); await p.waitForSelector('.card'); const mid = await p.evaluate(() => { location.hash = '#/rank'; return new Promise(f => setTimeout(() => f([...document.querySelectorAll('.list tbody tr')].map(r => +r.querySelector('.team b').textContent)), 200)); }); let hit = 0;
    for (const t of mid.slice(5, 9)) { const x = await phone(b, net); await x.p.goto(url + `?team=${t}&event=USGAATLLT&at=23#/picks`); await x.p.waitForSelector('.card'); const s = await x.text(); if (/No to everybody/.test(s)) { hit++; assert.match(s, /Say (yes|no)/); assert.ok(await x.wide() <= 0); } log.push(...x.log); await x.c.close(); } assert.ok(hit > 0); return log;
  },
  async 'offline: saved data, then a clear message'(b, url, net0) {
    const net = { calls: 0 }, s = await server(net), u = `http://localhost:${s.address().port}/`, { p, text, log, tab } = await phone(b, net); await p.goto(u + '?team=17860&event=ROPLM1'); await p.waitForSelector('.card'); await p.evaluate(() => navigator.serviceWorker.ready); await p.waitForTimeout(400);
    net.dead = true; await p.reload(); await p.waitForSelector('.card'); await p.click('#pill'); await p.waitForSelector('#note:has-text("saved copy")'); await p.waitForFunction(() => /Offline/.test(document.querySelector('#pill').textContent)); assert.match(await text(), /19 of 28/); await tab('#/rank'); assert.match(await text(), /17860/); await p.click('#event'); await p.waitForSelector('dialog[open]'); await p.click('dialog button[data-v="ROBRLT"]'); await p.waitForSelector('main:has-text("No answer from FTCScout")'); s.close(); return log;
  },
  async 'a phone with a wrong clock: old copies do not stay forever'(b, url, net) {
    const { p, text, log } = await phone(b, net); await p.goto(url + '?team=17860&event=ROPLM1'); await p.waitForSelector('.card'); await p.waitForTimeout(300); await p.evaluate(async () => { const c = await caches.open('waggle-data'); for (const k of await c.keys()) { const x = await (await c.match(k)).json(); x.at += 864e5; if (x.data.e) x.data.e.name = 'Old copy'; await c.put(k, new Response(JSON.stringify(x))); } });
    await p.reload(); await p.waitForFunction(() => document.querySelector('#event').textContent.includes('Zilele Roboticii')); assert.match(await text(), /19 of 28/); return log;
  },
  async 'an event with two teams, a chosen event after a reload, any four robots'(b, url, net) {
    const { p, text, log, tab } = await phone(b, net, { live: e => { if (e.code === 'ROBRLT') e.teams = e.teams.filter(t => [17860, 19064].includes(t.teamNumber)); } }); await p.goto(url + '?team=17860'); await p.waitForSelector('.card'); for (const h of ['#/rank', '#/picks', '#/matches', '#/teams', '#/team/17860', '#/now']) { await tab(h); assert.ok((await text()).length > 40, h); } await tab('#/rank'); assert.match(await text(), /Not enough teams yet/);
    await p.click('#event'); await p.click('dialog button[data-v="ROPLM1"]'); await p.waitForSelector('text=19 of 28'); assert.match(p.url(), /event=ROPLM1/); await p.reload(); await p.waitForSelector('text=19 of 28');
    await tab('#/matches'); for (const [i, t] of [19044, 19082, 17860, 37249].entries()) await p.fill(`input[name=t${i}]`, String(t)); await p.click('form.four button'); await p.waitForSelector('.four + .duel'); assert.match(await text('.duel'), /\d+%/); return log;
  },
  async 'search: real hits first, own country on top, not hundreds'(b, url, net) {
    const { p, log } = await phone(b, net); await p.goto(url + '?team=17860'); await p.waitForSelector('.card'); await p.click('#event'); const find = async q => { await p.fill('dialog input', q); await p.click('dialog .go'); await p.waitForTimeout(250); return p.locator('dialog .pick b').allInnerTexts(); };
    const v = await find('velocity'); assert.equal(v.length, 8); assert.match(v[0], /102 Velocity/); assert.ok(v.some(x => x.includes('Vélocity')) && !v.some(x => x.includes('Brave'))); assert.deepEqual((await find('zilele')).map(x => x.replace(/ · .*/, '')), ['Zilele Roboticii #5']); assert.ok((await find('zzz')).length <= 10); assert.match(await p.locator('dialog').innerText(), /No exact hit/);
    await p.fill('dialog input', '19044'); await p.click('dialog .go'); await p.waitForSelector('h1:has-text("19044")'); return log;
  },
  async 'bad input: unknown team, team without event, hostile names'(b, url, net) {
    const x = await phone(b, net); await x.p.goto(url + '?team=404'); await x.p.waitForSelector('text=does not exist'); const { p, log, tab } = await phone(b, net, { evil: 1 }); await p.goto(url + '?team=17860'); await p.waitForSelector('.card'); for (const h of ['#/rank', '#/picks', '#/teams', '#/team/19044', '#/now']) await tab(h); await p.click('#event'); await p.waitForTimeout(300); assert.equal(await p.evaluate(() => window.hacked), undefined); assert.equal(await p.locator('main img').count(), 0); return [...x.log, ...log];
  },
};
// not more pages than the computer can carry
async function pool(k, L, f) { const q = [...L], out = []; await Promise.all(Array.from({ length: k }, async () => { while (q.length) out.push(await f(q.shift())); })); return out; }
(async () => {
  const net = { calls: 0 }, s = await server(net), url = `http://localhost:${s.address().port}/`, b = await chromium.launch(); let bad = 0;
  await pool(4, Object.entries(tests), async ([name, f]) => { const t = Date.now(); try { const log = await f(b, url, net); assert.deepEqual(log, []); console.log('ok  ', name, Date.now() - t, 'ms'); } catch (e) { bad++; console.log('FAIL', name, '\n', String(e.message || e).slice(0, 1500), (e.stack || '').split('\n').filter(l => l.includes('browser.cjs')).slice(0, 2).join('\n')); } });
  await b.close(); s.close(); process.exit(bad ? 1 : 0);
})();
