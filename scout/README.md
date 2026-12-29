# Waggle: automatic scouting for FTC

**Open it: <https://waggle-ftc.vercel.app>**

Type your team number. Waggle finds your event, predicts every match and tells you who to pick.
Nobody has to type match data, but your scouts can add what the public data does not show. It is free, it has no login and it also works without internet (with the last saved data).

Scout bees tell the hive where the good flowers are with a *waggle dance*. This app does the same job.

## What it does

| Screen | What you get |
|---|---|
| **Now** | Your next match: chance to win, expected points, chance for each bonus RP, what to do and what to ask your partner, in RP. Your likely final rank. |
| **Scout** | The match sheet for your scouts. Four seats, one robot each: two big buttons (IN, MISS) for each launch in auto and teleop, then a few taps (auto works, pollen or nectar, FLOWER, role, broke down, driving, fouls). |
| **Practice** (in Scout) | Self scouting: the match clock, one tap for each ball and TIP of your own robot, and what costs you the most points. |
| **Rank** | The live ranking with the likely final rank of every team. In a League Tournament it adds the 10 best League Meet matches, as the rules say. |
| **Picks** | Your chance to win the event with each partner, and the chance that the partner is still free. If you do not lead: who can pick you, and yes or no to each captain. During the selection, tap *Taken*. |
| **Matches** | Every match with the prediction and the result. Try any four robots against each other. |
| **Teams** | Points, tips, LEAVE and PARK of every robot. Tap a team for its history, its world rank and your notes. |

Before a League Tournament, the app shows what one, two or three more League Meets do to your rank, and what one more HIVE TIP does to your chance to win.
The **replay** slider goes back in time. It shows what the app said before each match.

## What only your team knows

Rivals can open this app too. The advantage is what your people see:

- **Match sheets.** Two sheets of one alliance tell the model who put the balls in. FTCScout only knows the sum of the two robots.
- **Who did the work.** No time for sheets? One tap for each alliance on the match page.
- **What we saw.** Tap how many HIVE TIPS a robot makes at practice, or 0 when it is broken.

All three go into the same rating model and change every forecast of your team. Simulated on 279 events: 77 % right becomes 79 % in the later quals, and the points lost with a wrong partner fall by half. This is a simulation, not yet a measured result. Random sheets make the app worse.

### Practice: scout yourself

*Scout > Practice.* One person drives, one person taps. It works without an event and without internet.

- Four kinds of runs: full match (0:30 + 0:08 + 2:00, with a sound at each change), auto only, teleop only, drill without a clock.
- Tap IN, MISS and HIVE TIP. Afterwards: did the auto work, LEAVE, PARK, what gave trouble, who drove.
- **Fix this first** sorts everything by points a match: missed balls, a failed auto, a missed PARK, slow cycles, a part that breaks. One ball = 2.5 points (8 POLLEN for one TIP, no NECTAR counted).
- The last 5 runs against the 5 before: points, TIPS, accuracy, seconds for a cycle, seconds from ball to ball.
- After 3 full runs, one tap puts your average into the forecasts of your matches.

### Team room

*Scout > Start a team room*, then *Invite a teammate*. Every phone in the room gets the same sheets, notes, taps, picks and seats, after about 10 seconds. Without internet, everything waits on the phone and goes out later.

- There is no account. The secret is only in the invite link, behind the `#`, so no server gets it.
- The phone seals everything (AES-GCM) before it leaves. The database sees only random text.
- Everybody with the link can read and change everything. If a wrong person has it: leave, start a new room, invite again.
- If two phones count the same robot in the same match, the last tap wins and the app warns.

No team room? *Menu > Send what we saw to a teammate* makes a link with the data inside.

## How good is it?

Test: 9,265 matches from 1 to 21 December 2026, all over the world. The app was tuned only on matches from October and November.

| | Waggle | OPR |
|---|---|---|
| Right winner | **77.3 %** | 72.2 % |
| Log loss (lower is better) | **0.463** | 0.547 |

- The two disagree in 1,572 matches. Waggle is right in 1,001 of them (64 %).
- The chance it says and what happens differ by 2 points on average. At the very top it is a bit too sure: it says 98 %, and 96.5 % is true. The app shows this chart under *How good is it?*
- Ranking: 11,938 of 12,007 official ranks are the same. League Tournaments: our ranking explains 88 of 88 captains.

It still gets about 23 of 100 matches wrong. It cannot see a broken robot or a new gripper. Your scouts can.

## How it works

1. `js/ftcscout.js` gets the data from the free [FTCScout API](https://ftcscout.org/api).
2. `js/model.js` rates each robot (a Kalman filter). LEAVE and PARK are known for each robot. The other points are split between the partners. A strong robot counts 1.5 times and its weak partner 0.5 times, because they share the pollen. The first guess comes from the last three seasons.
3. `js/rules.js` has the BIOBUZZ rules: ranking, bracket, advancement points.
4. `js/forecast.js` plays the rest of the event 1,000 times. Captains pick as in 1,046 real picks of this season.
5. `js/event.js` puts this together for one event. `js/advice.js` turns it into things to do.
6. `js/sheet.js` is the match sheet of the scouts, `js/practice.js` the runs of our own robot. `js/room.js` shares it with the team.
7. `js/app.js`, `js/ui.js` and `js/store.js` are the screens, the charts and the memory of the phone. `sw.js` makes it work offline.

`data/season.json` holds the rating of every team after every event. `api/season.js` keeps it fresh on the server.
The team room uses a free Supabase project (`waggle-ftc`): two tables and one function, see `tools/room.sql`. A free project falls asleep after a week without use, so `api/awake.js` calls it once a day. If it sleeps anyway: Supabase dashboard > project > *Resume*.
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

Make a new rating file and test the model again (about 2 minutes):

```bash
node scout/tools/build.mjs
```

## For next season

The game changes, so change these: `SEASON` and the score fields in `js/ftcscout.js`, the points in `js/model.js`, the rules in `js/rules.js` and the words in `js/advice.js`. Then make a new rating file.

Data: [FTCScout](https://ftcscout.org). This app is not made or approved by *FIRST*.
