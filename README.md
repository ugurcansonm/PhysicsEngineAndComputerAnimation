# Custom 2D Physics Engine & Simulation Suite

A modular 2D physics engine and interactive simulation suite built from scratch in Python using **NumPy** for vectorized linear algebra computations and **Pygame** for real-time graphics rendering. Rejecting pre-built physics libraries, this project implements custom-coded rigid body dynamics, discrete collision detection, impulse-based resolution, and real-time thermodynamic/kinetic energy tracking across multiple independent simulation environments.

---

## 🚀 Key Engine Features

* **Custom Vectorized Physics Solver:** Leverages NumPy arrays for high-performance kinematic equations, managing spatial velocity and acceleration state vectors.
* **Impulse-Based Collision Resolution:** Computes elastic and inelastic surface/body impacts by solving momentum conservation matrices manually.
* **Continuous Energy Tracking:** Performs real-time mathematical audits of total system energy ($E_{\text{total}} = E_{\text{kinetic}} + E_{\text{potential}}$), tracking thermal dissipation or preservation.
* **Dynamic Center of Mass (CoM) Calculations:** Algorithmic determination of multi-body barycenters, shifting forces and rotational vectors relative to the unified mass layout.
* **Modular Simulation Sandbox:** Features multiple distinct simulation screens showcasing independent physical phenomena (e.g., rigid body arrays, particle decay, or chaotic system boundaries).

---