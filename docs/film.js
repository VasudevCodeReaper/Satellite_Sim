// Turns a recorded run into a film: what time it is, where the camera is and what the page says at every second of it.

// a smooth curve through points that never swings past them
function smooth(x, y) {
  const n = x.length, step = [], slope = [], tilt = [];
  for (let i = 0; i < n - 1; i++) { step.push(x[i + 1] - x[i]); slope.push((y[i + 1] - y[i])/step[i]); }
  tilt.push(0);
  for (let i = 1; i < n - 1; i++) {
    const a = 2*step[i] + step[i - 1], b = step[i] + 2*step[i - 1];
    tilt.push(slope[i - 1]*slope[i] <= 0 ? 0 : (a + b)/(a/slope[i - 1] + b/slope[i]));
  }
  tilt.push(slope[n - 2]);
  return at => {
    if (at <= x[0]) return y[0];
    if (at >= x[n - 1]) return y[n - 1];
    let i = 0;
    while (x[i + 1] <= at) i++;
    const h = step[i], u = (at - x[i])/h, p = u*u*(3 - 2*u);
    return y[i] + p*(y[i + 1] - y[i]) + h*(u*(1 - u)**2*tilt[i] + u*u*(u - 1)*tilt[i + 1]);
  };
}

const clamp = (x, low, high) => Math.min(Math.max(x, low), high);

export function distance(km) {
  const m = Math.abs(km)*1000;
  if (m < 1) return m < .1 ? `${(m*1000).toFixed(0)} mm` : `${(m*100).toFixed(0)} cm`;
  if (m < 10) return `${m.toFixed(1)} m`;
  if (m < 1000) return `${m.toFixed(0)} m`;
  return m < 1e4 ? `${km.toFixed(2)} km` : m < 1e5 ? `${km.toFixed(1)} km` : `${Math.round(km).toLocaleString('en')} km`;
}

export function clock(seconds) {
  const s = Math.floor(Math.abs(seconds)), two = n => String(n).padStart(2, '0');
  return (seconds < 0 && s ? '-' : '') + (s >= 3600 ? `${Math.floor(s/3600)}:${two(Math.floor(s/60)%60)}` : Math.floor(s/60)) + `:${two(s%60)}`;
}

// the time left before something happens
function until(seconds) {
  if (seconds >= 60) return clock(seconds);
  return seconds >= 10 ? `${seconds.toFixed(0)} s` : seconds >= 1 ? `${seconds.toFixed(1)} s` : `${Math.max(seconds, 0).toFixed(2)} s`;
}

const speed = m_s => m_s >= 1 ? `${m_s.toFixed(1)} m/s` : m_s >= .095 ? `${m_s.toFixed(2)} m/s` : `${(m_s*100).toFixed(1)} cm/s`;

// which way a burn pushes, in plain words. rtn is up, forward, left
function way(rtn) {
  const i = rtn.map(Math.abs).indexOf(Math.max(...rtn.map(Math.abs)));
  return [['up', 'down'], ['forward', 'back'], ['left', 'right']][i][rtn[i] < 0 ? 1 : 0];
}

/*
  run: one recorded run. scene: what the page worked out from it:
    passView: {yaw, pitch}, the best direction to see the near miss from
    passSpeed: how fast the debris goes past (km/s)
    loop: how far the satellite gets from its planned position (km)
*/
export function direct(run, scene) {
  const find = what => run.events.filter(event => event.what === what);
  const alarm = find('alarm')[0], dodge = find('dodge')[0], burns = find('burn'), home = find('home')[0];
  const pass = find('pass').find(event => event.debris === alarm.debris);
  const first = run.time[0], last = run.time[run.time.length - 1];

  // key: at second s of the film it is time t, and the camera is d km away.
  // on: what the camera looks at. 0 is the planned position, 1 the satellite; miss and loop work the same way
  const keys = [];
  let s = 0;
  const key = (wait, t, d, yaw, pitch, on = 1, miss = 0, loop = 0) => { s += wait; keys.push({s, t, d, yaw, pitch, on, miss, loop}); return s; };

  key(0, first, 33000, -112, 66);
  key(2.8, first*.4, 26000, -92, 62);
  const alarmAt = key(3.6, 0, .052, -48, 15);
  const dodgeAt = key(3.2, 0, .040, -34, 13);

  // long enough to see the satellite leave its planned position behind
  const leaves = clamp(14/dodge.m_s, Math.min(2.6, pass.time*.2), Math.min(pass.time*.2, 240));
  const dodged = key(3.4, leaves, .075, -44, 15, .6);
  const far = pass.time > 240;
  if (far) key(3.6, pass.time*.55, 31000, -86, 64, 1);

  const cross = 1.5*Math.max(pass.km, .12)/scene.passSpeed, soon = Math.min(25, pass.time*.4), view = scene.passView;
  key(far ? 3.4 : 2.6, pass.time - Math.max(soon, 2.5*cross), pass.km*5, view.yaw - 6, view.pitch, 0, 1);
  key(1.5, pass.time - cross, pass.km*3.6, view.yaw - 3, view.pitch, 0, 1);
  const passAt = key(2, pass.time, pass.km*3.3, view.yaw + 3, view.pitch, 0, 1);
  const passed = key(2.4, pass.time + cross, pass.km*3.7, view.yaw + 9, view.pitch, 0, 1);

  const wide = Math.max(scene.loop*1.75, .3);
  let homeAt = null, looped;
  if (home) {
    const close = clamp(60/burns[burns.length - 1].m_s, 8, 260), trip = home.time - pass.time;
    looped = key(3.4, pass.time + trip*.16, wide*.8, -76, 14, 0, 0, 1);
    key(5, pass.time + trip*.52, wide, -88, 17, 0, 0, 1);
    key(4.4, pass.time + trip*.88, wide*.7, -72, 15, .2, 0, .4);
    key(2.6, home.time - close, .16, -56, 14, .5);
    homeAt = key(2.6, home.time, .052, -44, 13, 1);
    key(3.2, home.time + 6, .047, -30, 15, 1);
    key(4.4, last, 29000, -78, 62, 1);
    key(2, last, 31000, -74, 64, 1);
  } else {
    looped = key(4, pass.time + (last - pass.time)*.2, wide*.8, -76, 14, 0, 0, 1);
    key(9, last, wide, -92, 18, 0, 0, 1);
  }

  const xs = keys.map(k => k.s), channel = pick => smooth(xs, keys.map(pick));
  const time = channel(k => k.t), length = s;
  const views = {d: channel(k => Math.log(k.d)), yaw: channel(k => k.yaw), pitch: channel(k => k.pitch), on: channel(k => k.on), miss: channel(k => k.miss), loop: channel(k => k.loop)};

  // the last second of the film at which it is still this time
  const second = t => { let a = 0, b = length; for (let i = 0; i < 40; i++) { const mid = (a + b)/2; if (time(mid) <= t) a = mid; else b = mid; } return a; };

  const flames = [{...dodge, s: dodgeAt, lasts: 2.8}, ...burns.map(burn => ({...burn, s: burn === burns[burns.length - 1] && homeAt ? homeAt : second(burn.time), lasts: burn.time === home?.time ? 2.6 : 1.3}))]
    .map(burn => ({...burn, push: [burn.rtn[1], burn.rtn[2], burn.rtn[0]].map(x => x/Math.hypot(...burn.rtn))}));

  const used = run.fuel[0] - run.fuel[run.fuel.length - 1], minutes = home ? Math.round(home.time/60) : 0;
  const story = [
    {s: 0, head: run.name, text: run.text},
    {s: alarmAt - .9, tone: 'find', head: alarm.in < 100 ? `Collision in ${alarm.in.toFixed(0)} seconds` : `Collision in ${Math.round(alarm.in/60)} minutes`, text: `They would pass ${distance(alarm.km)} apart. The alarm limit is 120 m.`},
    {s: dodgeAt, head: `Dodge: ${speed(dodge.m_s)} ${way(dodge.rtn)}`, text: pass.km >= .24 ? 'The smallest of 60 possible burns that keeps it safe.' : 'Too late to get fully clear, so it gets as far away as it can.'},
    {s: dodged - .1, head: t => `Debris in ${until(pass.time - t)}`, text: 'The faint satellite marks where it would have been.'},
    {s: passAt - .7, tone: 'sig', head: `Missed by ${distance(pass.km)}`, text: `Without the burn: ${distance(alarm.km)}.`},
    {s: passed + 1.2, head: 'Now back home', text: home ? `The dodge bent its orbit. ${['', 'One burn', 'Two burns', 'Three burns'][burns.length] || burns.length + ' burns'} will bring it back.` : 'No cheap way back this time, so it stays on its new orbit.'}
  ];
  burns.slice(0, -1).forEach((burn, i) => {
    const from = second(burn.time);
    story.push({s: from - .2, head: `Return burn: ${speed(burn.m_s)}`, text: `Burn ${i + 1} of ${burns.length} on the way back.`});
    story.push({s: from + 3, head: (t, off) => `${distance(off)} away`, text: 'Seen from its planned position, the satellite flies one big loop.'});
  });
  if (home) {
    story.push({s: homeAt - 3.4, head: 'Almost there', text: 'The last burn matches the speed of its planned orbit.'});
    story.push({s: homeAt + .5, tone: 'sig', head: 'Home', text: `Within ${distance(Math.max(home.km, 1e-6))} of where it was meant to be, after ${minutes} minutes and ${used.toFixed(used < 1 ? 2 : 1)} kg of fuel.`});
  }
  story.sort((a, b) => a.s - b.s);

  const marks = [{s: alarmAt, text: 'Alarm', tone: 'find'}, {s: dodgeAt, text: 'Dodge'}, {s: passAt, text: distance(pass.km), tone: 'sig'},
    ...flames.slice(1, homeAt ? -1 : undefined).map(burn => ({s: burn.s, text: 'Burn'})), ...(homeAt ? [{s: homeAt, text: 'Home', tone: 'sig'}] : [])];

  return {
    length, time, second, flames, marks, alarm, dodge, pass, burns, home, alarmAt, dodgeAt, passAt, homeAt,
    view: s => ({d: Math.exp(views.d(s)), yaw: views.yaw(s), pitch: views.pitch(s), on: views.on(s), miss: views.miss(s), loop: views.loop(s)}),
    line: s => { let now = story[0]; for (const part of story) if (part.s <= s) now = part; return now; },
    // how hard the thruster burns, from 0 to 1, and which burn it is
    flame(s) {
      for (const burn of flames) { const u = (s - burn.s)/burn.lasts; if (u > 0 && u < 1) return {push: burn.push, power: Math.min(1, u*9, (1 - u)*3)}; }
      return null;
    }
  };
}
