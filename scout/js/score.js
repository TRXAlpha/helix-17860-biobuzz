// Scores a list of predictions [chance, result 0/1]: share right, log loss, and "said against happened" in 5 % steps
export function score(list) {
  let ll = 0, ok = 0; const b = Array.from({ length: 10 }, () => [0, 0, 0]);
  for (const [p, y] of list) {
    const q = Math.min(.999, Math.max(.001, p)), fav = Math.max(p, 1 - p), hit = p === .5 ? .5 : +(p > .5 === !!y), k = Math.min(9, Math.floor((fav - .5) * 20));
    ll -= Math.log(y ? q : 1 - q); ok += hit; b[k][0]++; b[k][1] += fav; b[k][2] += hit;
  }
  const n = list.length; return { n, acc: ok / n, ll: ll / n, buckets: b.map(([c, s, h]) => [c, c ? s / c : 0, c ? h / c : 0]) };
}
