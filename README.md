<a href="https://vasudevcodereaper.github.io/Satellite_Sim/">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/VasudevCodeReaper/Satellite_Sim/main/docs/img/still.webp">
    <img src="docs/img/film.webp" width="100%" alt="A satellite gets a collision warning, fires its thruster, lets the debris pass 331 m away, and flies back to its planned position.">
  </picture>
</a>

# Satellite_Sim

A physics engine that sees a collision in orbit coming, dodges it with the smallest burn that works, and brings the satellite back home. Written in Python, with a 3D visualizer and an API. **[Watch it in 3D](https://vasudevcodereaper.github.io/Satellite_Sim/)**

## Run it

```bash
git clone https://github.com/VasudevCodeReaper/Satellite_Sim.git
cd Satellite_Sim
pip install -r requirements.txt
python -m physics_engine.main
```

This flies the encounter from the film above. After 95 simulated minutes the satellite is back on its planned orbit.

## Plan your own encounter

The [3D page](https://vasudevcodereaper.github.io/Satellite_Sim/) plays five recorded encounters. Drag to turn, scroll to zoom. It only draws; every position comes from the engine. With the engine running, it can also plan new ones:

```bash
python -m uvicorn physics_engine.api:app
```

Open http://127.0.0.1:8000/view and press **Make your own**: pick the angle, the warning time and the height.

<p>
  <img src="docs/img/crossing.webp" width="32.8%" alt="Two orbits cross at a right angle. The debris goes through the planned position, 310 m from the satellite.">
  <img src="docs/img/last-second.webp" width="32.8%" alt="The satellite fires its thruster and leaves its planned position behind.">
  <img src="docs/img/crowd.webp" width="32.8%" alt="The Earth surrounded by 5,000 pieces of debris.">
</p>

## How it works

1. **Fly.** RK4 integration of the Earth's gravity, including the bulge at the equator (J2).
2. **Look ahead.** One hour, against all debris. A k-d tree finds what comes near, then the closest moment is solved exactly. Under 120 m is an alarm.
3. **Dodge.** Try 60 burns, 10 sizes in 6 directions, and take the smallest that stays 240 m clear for the next 70 minutes.
4. **Come home.** Search for the cheapest burns back to the planned position that are safe all the way and after arrival.

## How well it works

200 random collision courses between 500 and 1,200 km, 1 to 58 minutes ahead. Every plan was flown by a second simulator that shares no code with the engine.

| What was measured | Result |
|:--|:--|
| Collisions spotted | **200 of 200** |
| False alarms | **0** in 191 close but safe passes |
| Stayed 240 m clear | **200 of 200** |
| Flew home | **200 of 200**, less than 1 cm off |
| Typical dodge | 0.10 m/s, 3 m/s at most |
| Fuel for the whole trip | 0.12 kg typical, 1.7 kg at most |
| Time to plan it | 1 to 2 seconds |

`python tests/measure.py` measures it again in about a minute. For the tests, run `pip install pytest` and then `python -m pytest`.

## API

Try everything in the browser at http://127.0.0.1:8000/docs.

| Endpoint | What it gives you |
|:--|:--|
| `POST /detect` | Which debris comes too close in the next hour, when, and how close |
| `POST /avoid` | The dodge, and the burns that bring the satellite home |
| `GET /replay` | A whole encounter, flown and ready to draw |
| `GET /state` | Where the demo's satellite and debris are right now |

## What it does not do yet

There is no air drag, Sun or Moon in the physics. The debris is made up, not real tracking data. Satellites are only checked against debris, not against each other, and `/avoid` plans for one satellite at a time.

Next up: real satellite data, real-time monitoring, and optimized maneuver planning.

---

<sub>Earth images: NASA Blue Marble and Black Marble. 3D drawing: <a href="docs/vendor/LICENSE">three.js</a>. Fonts: <a href="docs/fonts/LICENSE.txt">Host Grotesk and JetBrains Mono</a>.</sub>
