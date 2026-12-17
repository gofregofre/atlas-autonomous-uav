> **Language:** **English** | [Català](ca/notes_tecniques.md)

# Technical Notes to Keep in Mind (Project ATLAS · Lil-Hopper)

1. **Stress singularity at the clamped root (Ansys).** The von Mises stress peak at the corner of the fixed support grows
   without bound as the mesh is refined: it is a numerical artifact (ideal boundary condition + sharp corner),
   not a physical stress. Remedy: perform a mesh convergence study (≥ 3 meshes), read stresses slightly away from
   the clamped boundary or in a converged region, and compare against the analytical formula σ = M·c/I.
2. **Real freestyle load case.** The assignment specifies applying maximum motor thrust (static load),
   but freestyle arms fail under impacts. State this explicitly as a limitation and propose an impact/drop
   analysis or a justified dynamic load factor as future work.
3. **FC–firmware compatibility.** PX4 and ArduPilot support the Pixhawk 4 (PX4 docs). Betaflight support
   is NOT verified: check before choosing a freestyle build with the current flight controller.
