// The memory of the phone: settings and notes in localStorage, answers from the internet in the cache.
import { ask } from './ftcscout.js';

export const get = (k, d) => { try { return JSON.parse(localStorage.getItem('waggle.' + k)) ?? d; } catch { return d; } };
export const set = (k, v) => { try { localStorage.setItem('waggle.' + k, JSON.stringify(v)); } catch { /* full or private window: go on without */ } };

const box = () => caches.open('waggle-data');
export async function recall(k) { try { const r = await (await box()).match('/saved/' + encodeURIComponent(k)); return r ? await r.json() : null; } catch { return null; } }
export async function remember(k, data) { const x = { at: Date.now(), data }; try { await (await box()).put('/saved/' + encodeURIComponent(k), new Response(JSON.stringify(x))); } catch { /* same */ } return x; }

// An answer that is younger than `age` seconds comes from the phone. No internet: the last answer, marked off.
export async function answer(key, query, age) {
  const old = await recall(key), since = old ? Date.now() - old.at : -1; if (since >= 0 && since < age * 1e3) return old;    // below 0: the clock of the phone was wrong
  try { return await remember(key, await ask(query, old ? 1 : 3, 15000)); } catch (e) { if (old) return { ...old, off: true }; throw e; }
}
