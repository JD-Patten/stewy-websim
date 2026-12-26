# Finding V3's gaits

How `policies/v3_gaits.json` was made, on two CPU cores in under an hour.

1. **Measure V2** (`mimic.py`): run V2's walkers in V2's model and record when each foot and arm tip touches the floor, and how far each arm reaches below the soles. V2 hardly uses its feet: it walks on its six arm tips, two to four at a time, with the base carried 5 to 31 mm up.
2. **Copy the pushes** (`mimic2.py`): move each V3 arm so its boot reaches below V3's soles as V2's tip did, then solve for the head motion that does it. With no search this walks 20 to 30 mm/s and hardly turns.
3. **Hill-climb** (`seed.py`, `search.py`): make that motion left-right symmetric, half a cycle apart, so it can't drift, then improve it with CMA-ES. The score rewards speed and punishes drift, head tilt and bob, jerky motion, parts touching, and servo limits. Each try runs twice: normal, and with a slippery floor, extra weight and weaker motors.
4. **Turning** started from scratch: only head height and yaw move.
5. **Export and stress-test** (`export.py`).

```bash
pip install mujoco cma scipy numpy
P=$(python3 -c "import mujoco,os;print(os.path.dirname(mujoco.__file__))")
gcc -O3 -march=native -shared -fPIC -I$P/include sim.c -o sim.so $(ls $P/libmujoco.so.*|head -1) -Wl,-rpath,$P -lm -lpthread
python3 mimic.py && python3 mimic2.py && python3 seed.py
python3 search.py glide -1 9 5 m_fwd.json m_fwd0.json    # kind, direction, minutes, seed, output, start
python3 export.py                                        # reads found/
```

**Not done:** a trained policy with sensors, walking on slopes or bumps, and anything on real hardware. The servo, friction and mass numbers behind this are estimates (see `../HANDOFF.md`), and it is all for the STS3215 version. In step 3 the slippery floor had no effect while the gaits were being found, because only the boots were made slippery and MuJoCo uses the grippier surface. That is fixed, and the final gaits were checked with it fixed.
