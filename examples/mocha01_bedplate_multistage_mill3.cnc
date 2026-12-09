clearnc v1

program "MOCHA-01_Bedplate_MultiStage" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}

params {
  part_x      = 625mm
  part_y      = 120mm
  part_h      = 20mm
  top_alw     = 2.5mm
  bottom_alw  = 2.5mm
  stock_x_alw = 12.5mm
  stock_y_alw = 12.5mm
  wall_alw    = 0.25mm
  cx          = 312.5mm
  cy          = 60.0mm
}

assert (top_alw == bottom_alw) : "Note 3: Remove stock equally from both faces (keep flat)"
assert (part_h >= 10mm) : "Plate thickness must accommodate 10mm blind H7 dowel holes"
assert (part_x + 2 * stock_x_alw == 650mm) : "Raw stock length equals 650mm"
assert (part_y + 2 * stock_y_alw == 145mm) : "Raw stock width equals 145mm"
assert (part_h + top_alw + bottom_alw == 25mm) : "Raw stock thickness equals 25mm"

stock {
  form: block
  size: (part_x + 2 * stock_x_alw, part_y + 2 * stock_y_alw, part_h + top_alw + bottom_alw)
}

tools {
  referenced: false
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60%, material: indexable_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool slot_8   { pocket: 3, type: flat_end_mill, dia: 8mm,   flutes: 3, flute_len: 22mm, reach: 26mm, shank_dia: 8mm,  holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool em_6     { pocket: 4, type: flat_end_mill, dia: 6mm,   flutes: 3, flute_len: 14mm, reach: 22mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool spot_6   { pocket: 5, type: spot_drill,    dia: 6mm,   angle: 90deg, max_depth: 15mm, reach: 30mm, shank_dia: 6mm, holder_dia: 32mm, depth_ref: tip, material: coated_carbide }
  tool drill_65 { pocket: 6, type: twist_drill,   dia: 6.5mm, max_depth: 35mm, reach: 42mm, shank_dia: 6.5mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co }
  tool drill_90 { pocket: 7, type: twist_drill,   dia: 9.0mm, max_depth: 35mm, reach: 45mm, shank_dia: 9.0mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co }
  tool csk_10   { pocket: 8, type: chamfer_mill,  dia: 10mm,  angle: 90deg, tip_rad: 0.0mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
}

// Outer profile: 625 x 120 mm (Y tol +0/-0.2 — dial wear offset D02 to target 119.90mm), 4x R10 corners
contour outer_profile {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 10mm
}

// 2x Thru-Slots: width 9.10mm (center of 9.0 +0.2/0), R4.55 ends, arc centers X=305.0..570.0 (ends 300.45..574.55), Y=20.0 and Y=100.0
contour slot_bottom {
  rect center: (437.50mm - cx, 20.00mm - cy), size: (274.10mm, 9.10mm), corner_rad: 4.55mm
}

contour slot_top {
  rect center: (437.50mm - cx, 100.00mm - cy), size: (274.10mm, 9.10mm), corner_rad: 4.55mm
}

// Pre-drill slot centers with Ø6.5mm drill before slotting (chip/coolant relief)
points slot_centers {
  (437.50mm - cx,  20.00mm - cy),
  (437.50mm - cx, 100.00mm - cy)
}

// Hole Group A: 12x Ø6.6 THRU (Ø6.5mm drill within ISO 2768-mK ±0.2), orbital CSK Ø12.6 x 90 deg FROM DATUM A
points holes_A {
  (130.00mm - cx,  16.50mm - cy),
  (130.00mm - cx, 103.50mm - cy),
  (150.00mm - cx,  20.80mm - cy),
  (150.00mm - cx,  99.20mm - cy),
  (165.50mm - cx,  20.00mm - cy),
  (165.50mm - cx, 100.00mm - cy),
  (216.00mm - cx,  20.80mm - cy),
  (216.00mm - cx,  99.20mm - cy),
  (231.50mm - cx,  20.00mm - cy),
  (231.50mm - cx, 100.00mm - cy),
  (268.25mm - cx,  16.50mm - cy),
  (268.25mm - cx, 103.50mm - cy)
}

contour csk_A1  { circle center: (130.00mm - cx,  16.50mm - cy), dia: 6.5mm }
contour csk_A2  { circle center: (130.00mm - cx, 103.50mm - cy), dia: 6.5mm }
contour csk_A3  { circle center: (150.00mm - cx,  20.80mm - cy), dia: 6.5mm }
contour csk_A4  { circle center: (150.00mm - cx,  99.20mm - cy), dia: 6.5mm }
contour csk_A5  { circle center: (165.50mm - cx,  20.00mm - cy), dia: 6.5mm }
contour csk_A6  { circle center: (165.50mm - cx, 100.00mm - cy), dia: 6.5mm }
contour csk_A7  { circle center: (216.00mm - cx,  20.80mm - cy), dia: 6.5mm }
contour csk_A8  { circle center: (216.00mm - cx,  99.20mm - cy), dia: 6.5mm }
contour csk_A9  { circle center: (231.50mm - cx,  20.00mm - cy), dia: 6.5mm }
contour csk_A10 { circle center: (231.50mm - cx, 100.00mm - cy), dia: 6.5mm }
contour csk_A11 { circle center: (268.25mm - cx,  16.50mm - cy), dia: 6.5mm }
contour csk_A12 { circle center: (268.25mm - cx, 103.50mm - cy), dia: 6.5mm }

// Hole Group B: 6x Ø9.0 THRU, orbital CSK Ø16.5 x 90 deg FROM DATUM A
points holes_B {
  (183.00mm - cx, 20.80mm - cy),
  (183.00mm - cx, 99.20mm - cy),
  (249.00mm - cx, 20.80mm - cy),
  (249.00mm - cx, 99.20mm - cy),
  (287.50mm - cx, 20.80mm - cy),
  (287.50mm - cx, 99.20mm - cy)
}

contour csk_B1 { circle center: (183.00mm - cx, 20.80mm - cy), dia: 9.0mm }
contour csk_B2 { circle center: (183.00mm - cx, 99.20mm - cy), dia: 9.0mm }
contour csk_B3 { circle center: (249.00mm - cx, 20.80mm - cy), dia: 9.0mm }
contour csk_B4 { circle center: (249.00mm - cx, 99.20mm - cy), dia: 9.0mm }
contour csk_B5 { circle center: (287.50mm - cx, 20.80mm - cy), dia: 9.0mm }
contour csk_B6 { circle center: (287.50mm - cx, 99.20mm - cy), dia: 9.0mm }

// Hole Group C: 4x Ø9.0 THRU
points holes_C {
  ( 15.00mm - cx,  20.00mm - cy),
  ( 15.00mm - cx, 100.00mm - cy),
  (598.00mm - cx,  20.00mm - cy),
  (598.00mm - cx, 100.00mm - cy)
}

contour hole_C1 { circle center: ( 15.00mm - cx,  20.00mm - cy), dia: 9.0mm }
contour hole_C2 { circle center: ( 15.00mm - cx, 100.00mm - cy), dia: 9.0mm }
contour hole_C3 { circle center: (598.00mm - cx,  20.00mm - cy), dia: 9.0mm }
contour hole_C4 { circle center: (598.00mm - cx, 100.00mm - cy), dia: 9.0mm }

// Hole Group D: 2x Ø8 H7 blind 10mm FROM DATUM A
points holes_D {
  ( 25.00mm - cx, 60.00mm - cy),
  (608.00mm - cx, 60.00mm - cy)
}

contour dowel_d1 { circle center: ( 25.00mm - cx, 60.00mm - cy), dia: 8.0mm }
contour dowel_d2 { circle center: (608.00mm - cx, 60.00mm - cy), dia: 8.0mm }

// =============================================================================
// OP 1 — DATUM A FACE UP (+Z) — 2-STAGE IN-PLACE STRAP CLAMPS (G54 PRESERVED)
//   Stage 1A: 2x end strap clamps holding 50mm on each end of the 650mm plate (±325, 0) via mirror: [x]
//   Stage 1B: 4x front/rear edge strap clamps moved 60mm inside (±215, ±82) reaching into ±Y T-slots via mirror: [x, y]
//   Disjoint footprints -> Stage 1B tightened BEFORE removing Stage 1A (zero part movement!)
//   Compiler auto-splits face_mill (open-air entry), outer profile, holes & chamfers for 100% coverage.
// =============================================================================
setup "Op 1 - Datum A Face UP (+Z, 2-Stage Strap Clamps)" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A End Clamps 50mm",
        keep_out: [
          clamp(name: "op1_end", center: (325mm, 0mm), size: (100mm, 44mm), z_top: 16mm, mirror: [x])
        ]
      ),
      stage(
        name: "1B Edge Clamps Inset",
        keep_out: [
          clamp(name: "op1_edge", center: (215mm, 82mm), size: (40mm, 68mm), z_top: 16mm, mirror: [x, y])
        ]
      )
    ]
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      finished_top_face
  }

  safety {
    retract_z:     35mm
    clearance_z:   5.5mm
    cut_direction: climb
  }

  // Rough (+2.5 -> +0.40mm) + finish (+0.40 -> 0mm): automatically split across Stage 1A & 1B with 4mm blend overlap
  step "Face Datum A surface equally (+2.5mm to Z0)" {
    face_mill { tool: face_63, from_z: top_alw, to_z: 0.40mm, step_down: 1.2mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }
    face_mill { tool: face_63, from_z: 0.40mm,  to_z: 0mm,    step_down: 0.40mm, step_over: 55%, speed: 420 rpm, feed: 150 mm/min, coolant: flood }
  }

  // Top 11.5mm of outer profile: rough passes auto-split across Stage 1A & 1B; finish pass runs unbroken in Stage 1B!
  step "Rough & finish top 11.5mm of R10 outer perimeter" {
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -11.5mm, step_down: 3.6mm,  leave_wall: 9.45mm,   comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1840 rpm, feed: 350 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -11.5mm, step_down: 2.6mm,  leave_wall: 6.40mm,   comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1550 rpm, feed: 220 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -11.5mm, step_down: 3.6mm,  leave_wall: 3.35mm,   comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1840 rpm, feed: 350 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -11.5mm, step_down: 3.6mm,  leave_wall: wall_alw, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1840 rpm, feed: 350 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, datum_tag: "D_OUTER_WALL", datum_tags: ["D_REAR_WALL", "D_LEFT_WALL"], z_top: 0mm, z_bottom: -11.5mm, step_down: 11.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 380 mm/min, coolant: flood }
    check_tool { tool: rough_12, mode: length_and_radius }
  }

  // Spot drill all 26 hole & slot-center locations (holes_C auto-deferred to Stage 1B!)
  step "Spot drill all 26 holes & slot centers (Ø6mm 90 deg, 2.0mm deep -> Ø4.0mm)" {
    drill { tool: spot_6, at: holes_A,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: holes_B,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: holes_C,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: holes_D,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: slot_centers, z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    check_tool { tool: spot_6, mode: breakage }
  }

  // Drill 12x Group A thru + 2x slot centers + pilot 2x Group D
  step "Drill 12x Group A (Ø6.5 thru) + 2x slot centers + pilot 2x Group D (Ø6.5)" {
    drill { tool: drill_65, at: holes_A,      z_top: 0mm, depth: part_h + 0.2mm, depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    drill { tool: drill_65, at: slot_centers, z_top: 0mm, depth: part_h + 0.2mm, depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    drill { tool: drill_65, at: holes_D,      z_top: 0mm, depth: 7.8mm,          depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    check_tool { tool: drill_65, mode: breakage }
  }

  // Drill 6x Group B (Stage 1A) and 4x Group C (auto-routed to Stage 1B)
  step "Drill 6x Group B and 4x Group C directly (Ø9.0)" {
    drill { tool: drill_90, at: holes_B, z_top: 0mm, depth: 19.5mm, depth_ref: full_dia, peck: 3.6mm, speed: 490 rpm, feed: 55 mm/min, coolant: flood }
    drill { tool: drill_90, at: holes_C, z_top: 0mm, depth: 19.5mm, depth_ref: full_dia, peck: 3.6mm, speed: 490 rpm, feed: 55 mm/min, coolant: flood }
    check_tool { tool: drill_90, mode: breakage }
  }

  // Full-depth 20.25mm thru-slots + clean bottom cone of Group B & C Ø9.0mm holes
  step "Mill 2x 9.10mm full-depth slots & clean bottom cones of 10x Ø9.0mm thru holes" {
    pocket         { tool: slot_8, boundary: slot_bottom, z_top: 0mm,     z_bottom: -(part_h + 0.25mm), step_down: 2.0mm,  step_over: 35%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.15mm, comp_mode: cam,  speed: 2400 rpm, feed: 250 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour:  slot_bottom, z_top: 0mm,     z_bottom: -(part_h + 0.25mm), step_down: 7.0mm,                                                           comp_mode: wear, lead_in: arc(rad: 0.45mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    pocket         { tool: slot_8, boundary: slot_top,    z_top: 0mm,     z_bottom: -(part_h + 0.25mm), step_down: 2.0mm,  step_over: 35%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.15mm, comp_mode: cam,  speed: 2400 rpm, feed: 250 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour:  slot_top,    z_top: 0mm,     z_bottom: -(part_h + 0.25mm), step_down: 7.0mm,                                                           comp_mode: wear, lead_in: arc(rad: 0.45mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }

    profile_inside { tool: slot_8, contour: csk_B1,  z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: csk_B2,  z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: csk_B3,  z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: csk_B4,  z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: csk_B5,  z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: csk_B6,  z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: hole_C1, z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: hole_C2, z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: hole_C3, z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour: hole_C4, z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    check_tool { tool: slot_8, mode: breakage }
  }

  // Finish bore 2x Group D (Ø8 H7 blind 10.0mm from Datum A, pre-piloted Ø6.5)
  step "Finish bore 2x Group D (Ø8 H7 blind 10mm from Datum A)" {
    pocket         { tool: em_6, boundary: dowel_d1, z_top: 0mm, z_bottom: -10.0mm, step_down: 1.0mm, step_over: 35%, entry: helix(dia: 1.4mm, ramp: 1.5deg), leave_wall: 0.15mm, comp_mode: cam,  speed: 3100 rpm, feed: 230 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour:  dowel_d1, z_top: 0mm, z_bottom: -10.0mm, step_down: 5.0mm,                                                          comp_mode: wear, lead_in: arc(rad: 0.5mm), speed: 3100 rpm, feed: 200 mm/min, coolant: flood }

    pocket         { tool: em_6, boundary: dowel_d2, z_top: 0mm, z_bottom: -10.0mm, step_down: 1.0mm, step_over: 35%, entry: helix(dia: 1.4mm, ramp: 1.5deg), leave_wall: 0.15mm, comp_mode: cam,  speed: 3100 rpm, feed: 230 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour:  dowel_d2, z_top: 0mm, z_bottom: -10.0mm, step_down: 5.0mm,                                                          comp_mode: wear, lead_in: arc(rad: 0.5mm), speed: 3100 rpm, feed: 200 mm/min, coolant: flood }
    check_tool     { tool: em_6, mode: breakage }
  }

  // Multi-pass orbital countersinks on Datum A + Datum A outer (1 x 45 deg) & slot (0.3mm) edge breaks
  step "Orbitally countersink 12x Group A (Ø12.6, 2 passes) + 6x Group B (Ø16.5, 3 passes) + Datum A chamfers" {
    edge_break { tool: csk_10, contour: csk_A1,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A1,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A2,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A2,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A3,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A3,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A4,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A4,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A5,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A5,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A6,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A6,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A7,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A7,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A8,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A8,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A9,  side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A9,  side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A10, side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A10, side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A11, side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A11, side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A12, side: inside, z_face: 0mm, size: 1.50mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 300 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_A12, side: inside, z_face: 0mm, size: 3.05mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min, coolant: flood }

    edge_break { tool: csk_10, contour: csk_B1,  side: inside, z_face: 0mm, size: 1.30mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B1,  side: inside, z_face: 0mm, size: 2.60mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B1,  side: inside, z_face: 0mm, size: 3.75mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B2,  side: inside, z_face: 0mm, size: 1.30mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B2,  side: inside, z_face: 0mm, size: 2.60mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B2,  side: inside, z_face: 0mm, size: 3.75mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B3,  side: inside, z_face: 0mm, size: 1.30mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B3,  side: inside, z_face: 0mm, size: 2.60mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B3,  side: inside, z_face: 0mm, size: 3.75mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B4,  side: inside, z_face: 0mm, size: 1.30mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B4,  side: inside, z_face: 0mm, size: 2.60mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B4,  side: inside, z_face: 0mm, size: 3.75mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B5,  side: inside, z_face: 0mm, size: 1.30mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B5,  side: inside, z_face: 0mm, size: 2.60mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B5,  side: inside, z_face: 0mm, size: 3.75mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B6,  side: inside, z_face: 0mm, size: 1.30mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 260 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B6,  side: inside, z_face: 0mm, size: 2.60mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: csk_B6,  side: inside, z_face: 0mm, size: 3.75mm, tip_offset: 0.5mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }

    edge_break { tool: csk_10, contour: outer_profile, side: outside, z_face: 0mm, size: 1.0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_bottom,   side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_top,      side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
  }
}

// =============================================================================
// OP 2 — FLIPPED 180 DEG ABOUT X (OPPOSITE FACE UP, -Z) — 2-STAGE STRAP CLAMPS (G55)
//   Stage 2A: 2x end strap clamps holding 50mm on each end (±325, 0) via mirror: [x]
//   Stage 2B: 4x front/rear edge strap clamps moved 60mm inside (±215, ±82) into ±Y T-slots via mirror: [x, y]
//   Total across Op 1 + Op 2: 4 workholding stages, 100% coverage, zero part movement mid-setup!
// =============================================================================
setup "Op 2 - Flipped 180 deg (Opposite Face UP, -Z, 2-Stage Strap Clamps)" (axis: -Z) {
  workholding {
    type:            strap_clamps
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "2A End Clamps 50mm",
        keep_out: [
          clamp(name: "op2_end", center: (325mm, 0mm), size: (100mm, 44mm), z_top: 16mm, mirror: [x])
        ]
      ),
      stage(
        name: "2B Edge Clamps Inset",
        keep_out: [
          clamp(name: "op2_edge", center: (215mm, 82mm), size: (40mm, 68mm), z_top: 16mm, mirror: [x, y])
        ]
      )
    ]
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_OUTER_WALL"
    part_thickness: part_h
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }

  safety {
    retract_z:     35mm
    clearance_z:   5.5mm
    cut_direction: climb
  }

  step "Locate G55 datum on Op 1 finished walls & parallels before cutting" {
    locate_datum {
      work_offset:   "G55"
      xy:            corner(datum: "D_LEFT_WALL")
      rotation:      edge_two_point(datum: "D_REAR_WALL", span: 400mm)
      z:             parallels_plus_height(height: part_h)
      manual_method: dial_indicator_wall_tram_and_edge_finder
      manual_note:   "Tram Op 1 rear wall parallel to X within 0.01mm over 400mm, edge-find finished walls -> G55 X0 Y0; verify G55 Z0 = Parallels + 20.0mm"
    }
  }

  // Deck off 2.5mm opposite face equally (t = 20.0mm): auto-split across Stage 2A & 2B with 4mm overlap
  step "Deck off 2.5mm opposite face equally (final t = 20.0mm)" {
    face_mill { tool: face_63, from_z: bottom_alw, to_z: 0.40mm, step_down: 1.2mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }
    face_mill { tool: face_63, from_z: 0.40mm,     to_z: 0mm,    step_down: 0.40mm, step_over: 55%, speed: 420 rpm, feed: 150 mm/min, coolant: flood }
  }

  // Remaining 9.5mm of outer profile (1.0mm overlap with Op 1): rough split 2A/2B, finish unbroken in Stage 2B!
  step "Rough & finish remaining 9.5mm of outer perimeter (1.0mm overlap)" {
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 5.0mm, leave_wall: 9.45mm,   comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 5.0mm, leave_wall: 6.40mm,   comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 5.0mm, leave_wall: 3.35mm,   comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 5.0mm, leave_wall: wall_alw, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 9.5mm,                       comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 380 mm/min, coolant: flood }
    check_tool { tool: rough_12, mode: length_and_radius }
  }

  // Break opposite-face outer edge (1 x 45 deg) + slot edges (0.3mm)
  step "Break opposite-face outer edge (1 x 45 deg) & slot edges (0.3mm)" {
    edge_break { tool: csk_10, contour: outer_profile, side: outside, z_face: 0mm, size: 1.0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_bottom,   side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_top,      side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
  }
}
