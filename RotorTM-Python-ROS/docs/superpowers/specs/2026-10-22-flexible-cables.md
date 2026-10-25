# Flexible tensile cables: agreed design

User selected a physical cable model with mass, elasticity and damping. Parameters are examples, not measurements of a particular rope.

Replace each ideal cable by 6 tensile Kelvin-Voigt elements and 5 internal point masses. Include gravity, distributed linear drag, endpoint half-segment masses and their contribution to payload inertia. Elements transmit positive tension only when stretched; no compression or bending stiffness. Integrate payload, drones and rope nodes together using RK4 substeps no larger than 0.00025 s. Normalize body quaternions after each substep. Existing controllers remain unchanged initially, so the experiment explicitly includes controller/model mismatch.

Example material parameters: linear mass density 0.006 kg/m; axial rigidity EA=200 N; axial viscosity 0.15 N s; drag 0.02 N s/m^2. A 1 m cable therefore weighs 6 g and stretches about 5 mm at 1 N. These parameters are configurable and not a product specification. No knot, contact, breakage, torsion or self-collision model is claimed.

Publish actual integrated rope vertices as line segments. Publish endpoint tensions, maximum element strain and number of slack elements. A taut rope can remain almost straight; do not add synthetic waves. Retain the ideal model under a launch option for comparison. Keep the integrated simulation clock. Verify force reciprocity, no compression, gravity, mass conservation, integration convergence, transverse disturbance response, hover and circular transport.

Repeat operation: rerunning the circle experiment first returns to the starting hover. A process lock rejects concurrent experiment starts. Full reset remains Ctrl+C and restart.
