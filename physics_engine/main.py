from physics_engine.collisions import detect_f_collisions, group_warnings_by_sat
from physics_engine.avoidance import compute_avoidance_maneuver
from physics_engine.physics import propagate
from physics_engine.objects import StateVector, Satellite, Debris
import numpy as np



def create_test_system():
    satellites = {}
    debris = {}

    r_sat = np.array([7000.0, 0.0, 0.0])
    v_sat = np.array([0.0, 7.5, 0.0])

    sat = Satellite(1, StateVector(r_sat, v_sat))
    satellites[1] = sat

    r_deb = np.array([7000.0, 20.0, 0.0])
    v_deb = np.array([0.0, 7.2, 0.0])  # slightly different speed

    debris[101] = Debris(101, StateVector(r_deb, v_deb))

    return satellites, debris



def run_simulation():
    satellites, debris = create_test_system()

    dt = 5
    steps = 300
    current_time = 0

    for step in range(steps):

        print(f"\n=== STEP {step} | TIME {current_time} ===")


        for sat in satellites.values():
            if hasattr(sat, "recovery_pending") and sat.recovery_pending:
                if current_time >= sat.recovery_time:
                    try:
                        sat.apply_delta_v(sat.recovery_dv, current_time)
                        print(f"Recovery executed for Sat {sat.id}")
                        sat.recovery_pending = False
                    except Exception as e:
                        print("Recovery failed:", e)

        sat = satellites[1]
        deb = debris[101]

        dist = np.linalg.norm(sat.state.r - deb.state.r)

        if not np.isfinite(dist):
            print("Distance became NaN — stopping simulation")
            break

        print(f"Distance: {dist:.4f} km")

        try:
            warnings = detect_f_collisions(satellites, debris)
        except Exception as e:
            print("Detection crashed:", e)
            break

        if warnings:
            print("COLLISION WARNINGS:")

            for w in warnings:
                collision_time = current_time + w[3]

                print(
                    f"Sat {w[0]} vs Deb {w[1]} | "
                    f"min_d={w[2]:.4f} km | "
                    f"TCA={w[3]:.1f} sec | "
                    f"Collision at t={collision_time:.1f} sec"
                )

            grouped = group_warnings_by_sat(warnings)

            for sat_id in grouped:
                sat = satellites[sat_id]
                threats = grouped[sat_id]

                print(f"\n→ Computing avoidance for Sat {sat_id}")

                delta_v, t_m, recovery_dv, t_rec, miss = compute_avoidance_maneuver(
                    sat, debris, threats
                )

                if delta_v is not None:
                    print(
                        f"Avoidance dv={delta_v} | "
                        f"size={np.linalg.norm(delta_v)*1000:.1f} m/s | "
                        f"closest pass after it={miss:.4f} km"
                    )

                    try:
                        sat.apply_delta_v(delta_v, current_time)
                    except Exception as e:
                        print("Avoidance failed:", e)
                        #no burn was made, so there is nothing new to recover from
                        continue

                    #a new dodge always replaces the old recovery plan
                    sat.recovery_pending = recovery_dv is not None

                    if sat.recovery_pending:
                        sat.recovery_time = current_time + t_rec
                        sat.recovery_dv = recovery_dv

                        print(f"Recovery scheduled at t={sat.recovery_time}")

                else:
                    print("No safe maneuver found")

        else:
            print("No collisions detected")

        for s in satellites.values():
            propagate(s, dt)

        for d in debris.values():
            propagate(d, dt)

        current_time += dt

if __name__ == "__main__":
    run_simulation()