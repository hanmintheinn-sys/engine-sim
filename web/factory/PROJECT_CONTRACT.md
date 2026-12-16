# HM Part Factory — Canonical CAD & Export Contract
- Authoring Frame (FACTORY_OPTION_A_X_AXIAL): +X Front/Crank, -X Rear/Flywheel, +Y Head/Up, -Z Intake, +Z Exhaust (mm).
- Twin Target Frame (ENGINE_Z_AXIAL_Y_UP_M): +X Right, +Y Up, +Z Crank Axial Front-to-Rear (m, scale=0.001).
- SO(3) Transform (det=+1, zero winding flip): basisMatrix3x3 = [0, 0, 1, 0, 1, 0, -1, 0, 0].
- Export Gates: skip NOT_APPLICABLE parts, remove degenerate tris, outward winding repair, round-trip BBox error <= 0.15 mm.
