# Waggle: automatic scouting for FTC

**Open it: <https://waggle-ftc.vercel.app>**

Type your team number. Waggle finds your event, predicts every match and tells you who to pick.
Nobody has to type match data. It is free, it has no login and it also works without internet (with the last saved data).

Scout bees tell the hive where the good flowers are with a *waggle dance*. This app does the same job.

## What it does

| Screen | What you get |
|---|---|
| **Now** | Your next match: chance to win, expected points, chance for each bonus RP, what to do and what to ask your partner, in RP. Your likely final rank. |
| **Rank** | The live ranking with the likely final rank of every team. In a League Tournament it adds the 10 best League Meet matches, as the rules say. |
| **Picks** | Your chance to win the event with each partner, and the chance that the partner is still free. During the selection, tap *Taken*. |
| **Matches** | Every match with the prediction and the result. Try any four robots against each other. |
| **Teams** | Points, tips, LEAVE and PARK of every robot. Tap a team for its history, its world rank and your notes. |

Before a League Tournament, the app also shows how much each missing League Meet match costs you.
The **replay** slider goes back in time. It shows what the app said before each match.

## How good is it?

Test: 9,265 matches from 1 to 21 December 2026, all over the world. The app was tuned only on matches from October and November.

| | Waggle | OPR |
|---|---|---|
| Right winner | **77.3 %** | 72.2 % |
| Log loss (lower is better) | **0.464** | 0.547 |

- The two disagree in 1,546 matches. Waggle is right in 991 of them (64 %).
- When it says 80 %, the favourite wins about 80 % of the time. The app shows this chart under *How good is it?*
- Ranking: 11,938 of 12,007 official ranks are the same. League Tournaments: our ranking explains 88 of 88 captains.

It still gets about 23 of 100 matches wrong. It cannot see a broken robot or a new gripper. Write that in the notes.

## How it works

1. `js/ftcscout.js` gets the data from the free [FTCScout API](https://ftcscout.org/api).
2. `js/model.js` rates each robot (a Kalman filter). LEAVE and PARK are known for each robot. The other points are split between the partners. A strong robot counts 1.4 times and its weak partner 0.6 times, because they share the pollen.
3. `js/rules.js` has the BIOBUZZ rules: ranking, bracket, advancement points.
4. `js/forecast.js` plays the rest of the event 1,000 times. Captains pick as in 1,046 real picks of this season.
5. `js/event.js` puts this together for one event. `js/advice.js` turns it into things to do.
6. `js/app.js`, `js/ui.js` and `js/store.js` are the screens, the charts and the memory of the phone. `sw.js` makes it work offline.

`data/season.json` holds the rating of every team after every event. `api/season.js` keeps it fresh on the server.
There is no build step and no library. Vercel hosts the folder: a merge to `master` that changes `scout/` updates the app.

## Commands

Run the app on your computer (Node 20 or newer, or any web server):

```bash
npx serve scout
```

Test the engine on real events:

```bash
node --test scout/test/*.test.js
```

Test the whole app in a browser (needs Playwright):

```bash
node scout/test/browser.cjs
```

Make a new rating file and test the model again (about 20 seconds):

```bash
node scout/tools/build.mjs
```

## For next season

The game changes, so change these: `SEASON` and the score fields in `js/ftcscout.js`, the points in `js/model.js`, the rules in `js/rules.js` and the words in `js/advice.js`. Then make a new rating file.

Data: [FTCScout](https://ftcscout.org). This app is not made or approved by *FIRST*.
