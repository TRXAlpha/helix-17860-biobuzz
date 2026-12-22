// The rating file, at most half a day old. The CDN keeps the answer, so FTCScout gets asked twice a day and not once for every phone.
import { readFile } from 'node:fs/promises';
import { newEvents } from '../js/ftcscout.js';
import { Season } from '../js/season.js';

export default async function handler(req, res) {
  const s = new Season(JSON.parse(await readFile(new URL('../data/season.json', import.meta.url), 'utf8'))), m = s.model();
  for (const e of await newEvents(s.codes, s.d.upto - 14, Date.now() / 864e5)) s.add(e, m);
  res.setHeader('content-type', 'application/json'); res.setHeader('cache-control', 'public, max-age=0, s-maxage=43200, stale-while-revalidate=5184000'); res.end(JSON.stringify(s.d));
}
