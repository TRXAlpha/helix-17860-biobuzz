// Once a day (vercel.json): ask the database of the team room a few times. A free Supabase project falls asleep after a week without use.
import { call } from '../js/room.js';

export default async function handler(req, res) {
  let ok = 0; for (let i = 0; i < 6; i++) try { await call({ room: 'awake'.padEnd(43, '-'), since: 0, items: [] }); ok++; } catch (e) { console.error(e.message); }
  res.statusCode = ok ? 200 : 502; res.setHeader('cache-control', 'public, max-age=0, s-maxage=600'); res.setHeader('content-type', 'application/json'); res.end(JSON.stringify({ ok }));
}
