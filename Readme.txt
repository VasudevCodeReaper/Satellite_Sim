Satellite Collision Detection & Avoidance System

1. Overview

This project simulates satellite motion and detects potential collisions with space debris using physics-based modeling. It also computes basic avoidance maneuvers.

2. Key Features

* Orbital propagation using RK4 integration
* Gravity modeling with Earth’s gravitational parameter and J2 perturbation
* Collision detection using KDTree and relative motion analysis
* Prediction of closest approach (TCA)
* Avoidance maneuver generation using delta-V adjustments
* REST API using FastAPI

3. System Architecture

Input → Physics Engine → Collision Detection → Avoidance Module → API Output

4. Technologies Used

* Python
* NumPy
* SciPy (KDTree)
* FastAPI

5. How It Works

1. Objects are initialized with position and velocity vectors
2. RK4 propagates motion under gravity
3. Nearby objects are filtered using KDTree
4. Closest approach is predicted
5. If risk detected, avoidance maneuver is computed

6. API Endpoints

/detect

Returns potential collision warnings

/avoid

Returns avoidance and recovery maneuvers

7. Limitations

* Avoidance is heuristic-based (not fully optimized)
* No real satellite data integration
* Simplified maneuver model

8. Future Improvements

* Real-time monitoring system
* Optimization-based maneuver planning
* Visualization dashboard
* Integration with real satellite data APIs

9. Conclusion

This project demonstrates a simplified but functional satellite collision avoidance system combining physics simulation with API-based architecture.
