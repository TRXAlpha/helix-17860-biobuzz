// The team room: every phone of the team has the same sheets, notes and taps, a few seconds later.
// The secret is only in the invite link. The phone seals everything (AES) before it leaves, so the database cannot read it. Table and function: tools/room.sql
export const DB = 'https://ctldksecpfdsfakvpdpv.supabase.co/rest/v1/rpc/sync', KEY = 'sb_publishable_OtfxMg1r2oNbO2ytXN2zvA_tq2GzSpe';     // this key is public by design: it can only call sync()

export const b64 = u => { let s = ''; for (const x of u) s += String.fromCharCode(x); return btoa(s).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, ''); };
export const un64 = s => Uint8Array.from(atob(s.replace(/-/g, '+').replace(/_/g, '/')), c => c.charCodeAt(0));
export const newSecret = () => b64(crypto.getRandomValues(new Uint8Array(16))), isSecret = s => /^[\w-]{22}$/.test(s);
const text = new TextEncoder(), plain = new TextDecoder();

export async function call(body, options) {
  const r = await fetch(DB, { method: 'POST', headers: { apikey: KEY, 'content-type': 'application/json' }, body: JSON.stringify(body), signal: AbortSignal.timeout(12000), ...options });
  if (!r.ok) throw new Error('room ' + r.status); return r.json();
}

async function keys(secret) {                               // three keys from one secret: the name of the room, the names of the items, the seal
  const c = crypto.subtle, k = await c.importKey('raw', un64(secret), 'HKDF', false, ['deriveBits', 'deriveKey']), how = info => ({ name: 'HKDF', hash: 'SHA-256', salt: new Uint8Array(), info: text.encode('waggle ' + info) });
  return { id: b64(new Uint8Array(await c.deriveBits(how('room'), k, 256))), name: await c.deriveKey(how('name'), k, { name: 'HMAC', hash: 'SHA-256', length: 256 }, false, ['sign']), seal: await c.deriveKey(how('seal'), k, { name: 'AES-GCM', length: 256 }, false, ['encrypt', 'decrypt']) };
}

export class Room {
  // state: { secret, log, since, shift } is saved by save(). log: { key: { v, at, up } } = what each thing was when we last looked, when it changed, and if the others have it.
  // all(): Map key -> JSON of everything we want to share. put(key, value or null): take one thing from a teammate. held(): the key that this phone is writing now.
  constructor(state, { all, put, held, save, changed }) { Object.assign(this, { state: { log: {}, since: 0, shift: null, ...state }, all, put, held, save, changed, ok: null, at: 0 }); }

  now() { return Date.now() + (this.state.shift || 0); }     // the clock of the database: phones can be wrong

  mark() {                                                  // what did this phone change since the last look?
    const { log } = this.state, have = this.all(); let n = 0;
    for (const [k, v] of have) if (log[k]?.v !== v) { log[k] = { v, at: Math.max(Math.min((JSON.parse(v).at || Date.now()) + this.state.shift, this.now()), (log[k]?.at || 0) + 1), up: 0 }; n++; }
    for (const k in log) if (log[k].v !== null && !have.has(k)) { log[k] = { v: null, at: Math.max(this.now(), log[k].at + 1), up: 0 }; n++; }
    return n;
  }
  waiting() { return Object.values(this.state.log).filter(x => !x.up).length; }

  async go() { if (this.busy) { this.again = true; return this.busy; } this.busy = this.turn().catch(e => { this.ok = false; console.info('Team room: ' + e.message); }); await this.busy; this.busy = null; this.changed?.(false); if (this.again) { this.again = false; if (this.ok) return this.go(); } }

  async turn() {                                            // send ours, take theirs, until nothing is left
    const { state } = this, K = this.keys ??= await keys(state.secret); let news = false;
    for (let round = 0; round < 40; round++) {
      const first = state.shift === null; if (!first) this.mark();          // the first call only asks: we need the clock of the database
      const mine = first ? [] : Object.entries(state.log).filter(([, x]) => !x.up).slice(0, 100), items = await Promise.all(mine.map(async ([key, x]) => ({ at: x.at, ...await this.seal(K, key, x.v) })));
      const sent = mine.map(([key, x]) => [key, x.at]), res = await call({ room: K.id, since: state.since, items }); if (this.closed) return;
      state.shift = res.now - Date.now(); this.mark(); for (const [key, at] of sent) if (state.log[key].at === at) state.log[key].up = 1;
      const got = (await Promise.all(res.items.map(x => this.open(K, x)))).filter(Boolean), took = [];
      for (const { key, v, at } of got) { const old = state.log[key]; if (old && old.at >= at) continue; if (old && key === this.held()) { old.at = at + 1; old.up = 0; this.double = Date.now(); continue; }          // two phones count the same robot: the last tap wins
         this.put(key, v); took.push([key, at]); }
      if (took.length) { const have = this.all(); for (const [key, at] of took) state.log[key] = { v: have.get(key) ?? null, at, up: 1 }; news = true; }
      if (res.items.length) state.since = res.items.at(-1).seq; this.ok = true; this.at = Date.now(); this.save(state);
      if (!first && res.items.length < 500 && !this.waiting()) break;
    }
    if (news) this.changed?.(true);
  }

  async seal(K, key, v) {
    const k = b64(new Uint8Array(await crypto.subtle.sign('HMAC', K.name, text.encode(key)))).slice(0, 22), iv = crypto.getRandomValues(new Uint8Array(12)), box = new Uint8Array(await crypto.subtle.encrypt({ name: 'AES-GCM', iv, additionalData: text.encode(k) }, K.seal, text.encode(JSON.stringify([key, v]))));
    return { k, d: b64(iv) + '.' + b64(box) };
  }
  async open(K, { k, at, d }) {                             // null: not sealed by our team
    try { const [iv, box] = d.split('.').map(un64), [key, v] = JSON.parse(plain.decode(await crypto.subtle.decrypt({ name: 'AES-GCM', iv, additionalData: text.encode(k) }, K.seal, box))); return { key, v: v === null ? null : JSON.parse(v), at }; } catch { return null; }
  }
}
