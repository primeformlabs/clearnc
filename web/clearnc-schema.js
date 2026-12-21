/**
 * ClearNC Canonical Schema Fallback, Templates & Normalizer
 * Works identically offline or synced live from GET /api/schema.
 */

export const CONTROLLERS_BY_FLAVOR = {
  lathe: [
    { id: 'syntec_22ta', label: 'Syntec 22TA (Turning)' },
    { id: 'fanuc_lathe', label: 'Fanuc ISO Lathe' },
  ],
  mill_3axis: [
    { id: 'mitsubishi_m80', label: 'Mitsubishi M80 (VMC)' },
    { id: 'fanuc_mill', label: 'Fanuc ISO Mill' },
    { id: 'mazak_matrix_nexus2', label: 'Mazak VCN-700D II (Matrix Nexus 2)' },
  ],
  mill_5axis: [
    { id: 'fanuc_5axis', label: 'Fanuc 5-Axis (G68.2 / G43.4)', default: true },
    { id: 'mitsubishi_m80_5axis', label: 'Mitsubishi M80 5-Axis' },
    { id: 'siemens_840d', label: 'Siemens 840D (CYCLE800 / TRAORI)' },
  ],
  mill_turn: [
    { id: 'mazak_integrex_i200st', label: 'Mazak INTEGREX i-200ST (Matrix 2)', default: true },
  ],
};

export const COOLANT_CHOICES = ['flood', 'through_spindle', 'mist', 'air', 'off'];

function p(name, unit_type, required, default_value, placeholder, description, choices = null) {
  return { name, unit_type, required, default_value, placeholder, description, choices };
}

export const FALLBACK_SCHEMA = {
  version: 'v1',
  flavors: ['lathe', 'mill_3axis', 'mill_5axis', 'mill_turn'],
  units: ['mm', 'dia', 'rad', 'deg', 'rpm', 'm/min', 'mm/rev', 'mm/min', 'mm/tooth', '%'],
  blocks: [
    { name: 'program', flavor: 'core', category: 'structure', summary: 'Program header metadata (flavor, units, material, author, tool_order)', params: [
      p('flavor', 'enum', true, 'mill_3axis', 'mill_3axis', 'Machine architecture flavor', ['mill_3axis', 'mill_5axis', 'mill_turn', 'lathe']),
      p('units', 'enum', true, 'metric', 'metric', 'Measurement system', ['metric']),
      p('material', 'string', true, '"6061-T6"', '"6061-T6"', 'Workpiece alloy/material specification'),
      p('author', 'ident', false, 'engineer', 'engineer', 'Program author or CAM source', ['engineer', 'auto_cam']),
      p('tool_order', 'enum', false, 'batched', 'batched', 'Tool-change ordering policy: batched (dependency-safe tool batching, default) or strict (exact written step order)', ['batched', 'strict']),
    ]},
    { name: 'machine', flavor: 'mill_5axis', category: 'structure', summary: '5-axis & Mill-Turn machine kinematics, rotary travel limits, sub-spindle, and clearance sphere', params: [
      p('kinematics', 'enum', true, 'trunnion_ac', 'trunnion_ac', 'Multi-axis kinematics architecture', ['trunnion_ac', 'trunnion_bc', 'head_table_bc', 'integrex_mill_turn_bc']),
      p('a_limits', 'range', false, '-120deg..120deg', '-120deg..120deg', 'A-axis tilt travel limits (min..max)'),
      p('b_limits', 'range', false, '-30deg..210deg', '-30deg..210deg', 'B-axis tilt travel limits (min..max)'),
      p('c_limits', 'range', false, '-360deg..360deg', '-360deg..360deg', 'C-axis rotary table/spindle limits (min..max)'),
      p('has_sub_spindle', 'bool', false, 'true', 'true', 'Opposing sub-spindle enabled for automated part transfer (INTEGREX)', ['true', 'false']),
      p('clearance_sphere_rad', 'mm', false, '150mm', '150mm', 'Safe rotary indexing clearance sphere radius'),
      p('trunnion_dia', 'mm', false, '200mm', '200mm', 'Rotary trunnion / chuck diameter'),
    ]},
    { name: 'params', flavor: 'core', category: 'structure', summary: 'Named dimensional parameters evaluated at compile time', params: [] },
    { name: 'stock', flavor: 'core', category: 'structure', summary: 'Raw stock geometry (block, round_bar, hex_bar, cylinder, tube, dovetail_block, near_net_shape)', params: [
      p('form', 'enum', true, 'block', 'block', 'Raw stock shape', ['block', 'round_bar', 'hex_bar', 'cylinder', 'tube', 'dovetail_block', 'near_net_shape']),
      p('size', 'point3d', false, '(120mm, 80mm, 25mm)', '(Xmm, Ymm, Zmm)', 'Block / dovetail_block dimensions (X, Y, Z)'),
      p('dia', 'mm', false, '45mm', '45mm', 'Round bar or cylinder outer diameter'),
      p('across_flats', 'mm', false, '32mm', '32mm', 'Flat-to-flat width (AF) for hexagonal bar stock (hex_bar)'),
      p('across_corners', 'mm', false, '36.95mm', '36.95mm', 'Optional circumscribed corner-to-corner diameter (AC) for hex_bar stock'),
      p('od', 'mm', false, '80mm', '80mm', 'Hollow tube outer diameter'),
      p('id', 'mm', false, '44mm', '44mm', 'Hollow tube inner bore diameter'),
      p('height', 'mm', false, '50mm', '50mm', 'Cylinder or tube axial height'),
      p('length', 'mm', false, '60mm', '60mm', 'Tube or bar axial length'),
      p('axis', 'enum', false, 'z', 'z', 'Cylinder/tube primary axis', ['z', 'x', 'y']),
      p('dovetail_height', 'mm', false, '10mm', '10mm', 'Bottom dovetail grip stub height'),
      p('dovetail_angle', 'deg', false, '45deg', '45deg', 'Dovetail grip bevel angle'),
      p('allowance', 'mm', false, '2mm', '2mm', 'Near-net-shape machining stock allowance'),
      p('stick_out', 'mm', false, '95mm', '95mm', 'Bar protrusion from chuck jaw face (lathe)'),
      p('pre_machined', 'bool | ident | ident[]', false, '[left, front]', '[left, front]', 'Workpiece faces already machined prior to this program (all, xy, or list: left, right, front, rear, top, bottom) — enables Setup-1 part_left/part_right/part_front/part_rear datums', ['all', '[left, front]', 'xy', 'left', 'right', 'front', 'rear', 'top', 'bottom']),
    ]},
    { name: 'tools', flavor: 'core', category: 'structure', summary: 'Logical cutting tool declarations (with optional type, station/pocket/index, offset, mounting, sub_spindle_offset, ref_edge, length_ref, depth_ref, comp_mode, second_offset, and 5-axis holder geometry)', params: [
      p('type', 'enum', true, 'flat_end_mill', 'u_drill', 'Cutting tool type (including u_drill / indexable_drill flat-bottom indexable U-drill)', [
        'face_mill', 'flat_end_mill', 'ball_end_mill', 'bull_end_mill', 'chamfer_mill',
        'spot_drill', 'twist_drill', 'u_drill', 'indexable_drill', 'reamer', 'tap', 'boring_bar', 'touch_probe',
        'od_turn', 'id_bore', 'od_groove', 'id_groove', 'od_thread', 'id_thread', 'part_off', 'center_drill',
      ]),
      p('station', 'count', false, '1', '5', 'Explicit turret station number matching the tool position loaded in the lathe (aliases: pocket, tool_number, index)'),
      p('pocket', 'count', false, '1', '5', 'Explicit ATC magazine pocket number matching the tool position loaded in the mill (aliases: station, tool_number, index)'),
      p('offset', 'count', false, '1', '12', 'Optional explicit controller geometry/length offset register (defaults to station/pocket number; aliases: h_offset, d_offset)'),
      p('mounting', 'enum', false, 'b_axis', 'b_axis', 'Tool mounting orientation (mill-turn: static_main, static_sub, axial, radial, sub_axial, b_axis; lathe: inverted, upright)', ['static_main', 'static_sub', 'axial', 'radial', 'sub_axial', 'b_axis', 'inverted', 'upright']),
      p('sub_spindle_offset', 'count', false, '12', '12', 'Secondary offset register for dual-spindle B-axis turning tools when flipped to sub-spindle (e.g. T0112 / Siemens D2)'),
      p('ref_edge', 'enum', false, 'front_edge', 'front_edge', 'Parting/grooving blade touch-off edge (front_edge, back_edge, or center)', ['front_edge', 'back_edge', 'center']),
      p('length_ref', 'enum', false, 'tip', 'tip', 'Milling tool length touch-off reference: tip (default) or ball_center (for ball_end_mill / bull_nose_end_mill, shifts programmed Z by +R)', ['tip', 'ball_center']),
      p('depth_ref', 'enum', false, 'full_dia', 'full_dia', 'Drill depth reference: full_dia (adds conical point height for twist drills; flat 0mm for u_drill / indexable_drill) or tip (exact tip depth)', ['full_dia', 'tip']),
      p('comp_mode', 'enum', false, 'cam', 'cam', 'Cutter/nose radius compensation mode: cam (G40 pre-compensated), wear (mill G41/G42 with D=0.000 start), or controller (nominal contour + G41/G42)', ['cam', 'wear', 'controller']),
      p('second_offset', 'count', false, '12', '12', 'Optional secondary controller wear offset register'),
      p('shank_dia', 'mm', false, '10mm', '10mm', 'Tool shank diameter above flutes'),
      p('holder_dia', 'mm', false, '42mm', '42mm', 'Collet chuck / tool holder outer diameter (5-axis collision check)'),
      p('holder_len', 'mm', false, '55mm', '55mm', 'Tool holder body length above shank'),
      p('gauge_len', 'mm', false, '110mm', '110mm', 'Spindle gauge line to tool tip length'),
      p('stylus_dia', 'mm', false, '6mm', '6mm', 'Touch probe ruby stylus ball diameter (aliases: tip_dia, dia)'),
      p('stylus_len', 'mm', false, '50mm', '50mm', 'Touch probe stylus length / usable reach below probe body'),
      p('probe_protocol', 'enum', false, '"auto"', '"renishaw"', 'Touch probe macro dialect (auto, renishaw, mitsubishi, fanuc, haas, heidenhain, siemens)', ['"auto"', '"renishaw"', '"mitsubishi"', '"fanuc"', '"haas"', '"heidenhain"', '"siemens"']),
      p('approach_feed', 'mm/min', false, '1500 mm/min', '1500 mm/min', 'Touch probe protected positioning approach feed rate'),
      p('measure_feed', 'mm/min', false, '150 mm/min', '150 mm/min', 'Touch probe slow measurement touch feed rate'),
      p('overtravel', 'mm', false, '3mm', '3mm', 'Touch probe maximum safe stylus overtravel allowance'),
    ]},
    { name: 'profile', flavor: 'lathe', category: 'geometry', summary: 'Axisymmetric 2D turning profile (OD or ID)', params: [] },
    { name: 'contour', flavor: 'mill_3axis', category: 'geometry', summary: '2D milling contour: multi-way circle (center+dia/rad/through, p1+p2, p1+p2+p3), rect (center+size, from+to, corner+size, 3-pt/angle), slot (from+to or center+length+angle), polygon (points or regular sides+across_flats/dia)', params: [
      p('center', 'point2d', false, '(0mm, 0mm)', '(Xmm, Ymm)', 'Center XY for circle, rect, slot, or regular polygon'),
      p('size', 'point2d', false, '(80mm, 50mm)', '(Wmm, Hmm)', 'Width and height for rect'),
      p('corner', 'point2d', false, '(-40mm, -25mm)', '(Xmm, Ymm)', 'Bottom-left corner XY for rect (alias: origin)'),
      p('from', 'point2d', false, '(-20mm, 0mm)', '(Xmm, Ymm)', 'Start corner/endpoint for 2-corner rect or slot'),
      p('to', 'point2d', false, '(20mm, 0mm)', '(Xmm, Ymm)', 'Opposite corner/endpoint for 2-corner rect or slot'),
      p('p1', 'point2d', false, '(-20mm, 0mm)', '(Xmm, Ymm)', 'Point 1 for 2-pt/3-pt circle or 3-pt angled rect'),
      p('p2', 'point2d', false, '(20mm, 0mm)', '(Xmm, Ymm)', 'Point 2 for 2-pt/3-pt circle or 3-pt angled rect'),
      p('p3', 'point2d', false, '(0mm, 20mm)', '(Xmm, Ymm)', 'Point 3 for 3-pt circumcircle or 3-pt angled rect'),
      p('dia', 'mm', false, '30mm', '30mm', 'Diameter for circle or circumscribed regular polygon'),
      p('rad', 'mm', false, '15mm', '15mm', 'Radius for circle or circumscribed regular polygon'),
      p('through', 'point2d', false, '(15mm, 0mm)', '(Xmm, Ymm)', 'Point on circumference for center+through circle'),
      p('width', 'mm', false, '10mm', '10mm', 'Width for obround slot or 2-pt+width angled rect'),
      p('length', 'mm', false, '30mm', '30mm', 'Center-to-center length for centered slot'),
      p('angle', 'deg', false, '0deg', '0deg', 'Rotation angle for rect, slot, or regular polygon'),
      p('corner_rad', 'mm', false, '6mm', '6mm', 'Corner fillet radius for rect or polygon'),
      p('corner_chamfer', 'mm', false, '2mm', '2mm', 'Uniform corner chamfer size for polygon'),
      p('fillet', 'mm', false, '5mm', '5mm', 'Inline corner fillet radius on start/line contour corners'),
      p('chamfer', 'mm', false, '2mm', '2mm', 'Inline corner chamfer size on start/line contour corners'),
      p('sides', 'count', false, '6', '6', 'Side count (>= 3) for regular polygon (e.g. 6 = hex)'),
      p('across_flats', 'mm', false, '24mm', '24mm', 'Flat-to-flat wrench width for regular polygon'),
      p('points', 'point[]', false, '[(0mm, 0mm), (50mm, 0mm), (25mm, 40mm)]', '[(x,y), ...]', 'Explicit vertex list for closed polygon'),
    ]},
    { name: 'points', flavor: 'mill_3axis', category: 'geometry', summary: 'Named list of 2D XY hole/feature coordinates', params: [] },
    { name: 'work_plane', flavor: 'mill_5axis', category: 'transform', summary: '3+2 tilted work plane (G68.2 / CYCLE800) with rotary tilt_a/tilt_b/rotate_c and local origin', params: [
      p('tilt_a', 'deg', false, '-90deg', '-90deg', 'A-axis rotary tilt angle'),
      p('tilt_b', 'deg', false, '35deg', '35deg', 'B-axis rotary tilt angle'),
      p('rotate_c', 'deg', false, '0deg', '0deg', 'C-axis rotary table angle'),
      p('origin', 'point3d', false, '(0mm, 0mm, 0mm)', '(Xmm, Ymm, Zmm)', 'Local work-plane origin in workpiece frame'),
      p('axis', 'enum', false, '+Z', '+Z', 'Shorthand face orientation (+Z, +X, -X, +Y, -Y)', ['+Z', '+X', '-X', '+Y', '-Y']),
    ]},
    { name: 'macro', flavor: 'core', category: 'abstraction', summary: 'Reusable parameterized operation sequence', params: [] },
    { name: 'setup', flavor: 'core', category: 'structure', summary: 'Physical machine clamping orientation and work offset', params: [] },
    { name: 'step', flavor: 'core', category: 'structure', summary: 'Human-readable manufacturing step mapped to G-code', params: [] },
    { name: 'workholding', flavor: 'core', category: 'safety', summary: 'Chuck, vise, soft-jaw, or strap-clamp keep-out definition', params: [
      p('type', 'enum', false, 'vise', 'vise', 'Milling workholding fixture type', ['vise', 'soft_jaws', 'strap_clamps', 'toe_clamps', 'dowel_subplate', 'vise_v_block', 'dovetail_vise', 'five_axis_vise', 'riser', 'pyramid', 'zero_point_chuck']),
      p('jaw_top_z', 'mm', false, '-12mm', '-12mm', 'Milling vise jaw top Z for collision checking'),
      p('parallels_top_z', 'mm', false, '-22mm', '-22mm', 'Optional parallels top Z level for through-hole clearance checking'),
      p('risers', 'riser[]', false, '[riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)]', '[riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)]', 'Under-part risers, center bases, or inset subplates supporting the workpiece from below (checked for clamp-over-air and cantilever overhang chatter)'),
      p('parallels', 'parallel[]', false, '[parallel(name: "par_bar", center: (0mm, 35mm), size: (120mm, 12mm), z_top: -20mm, height: 25mm, mirror: [y])]', '[parallel(name: "par_bar", center: (0mm, 35mm), size: (120mm, 12mm), z_top: -20mm, height: 25mm)]', 'Ground steel parallels or under-part support bars beneath the workpiece'),
      p('stages', 'stage[]', false, '[stage(name: "Stage 1A", keep_out: [clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)], risers: [support(name: "temp_jack", center: (-180mm, 0mm), size: (40mm, 40mm), z_top: -20mm, height: 25mm)])]', '[stage(name: "1A", keep_out: [...])]', 'Multi-stage clamping and optional per-stage temporary under-part supports'),
      p('from_setup', 'count', false, '1', '1', 'Prior setup index to inherit finished CAD geometry from'),
      p('workpiece', 'enum', false, 'parted', 'parted', 'Lathe post-parting material source: parted (parted-off piece), stock (fresh bar stock), or remaining_stock (bar stub left in chuck)', ['parted', 'stock', 'remaining_stock']),
      p('flip', 'string', false, '"flip_front_to_back"', '"flip_front_to_back"', 'Plain-English 6-sided workpiece orientation move relative to from_setup', [
        '"flip_front_to_back"',
        '"flip_left_to_right"',
        '"stand_right_up"',
        '"stand_left_up"',
        '"stand_front_up"',
        '"stand_back_up"',
        '"none"',
        '"turn_90_cw"',
        '"turn_90_ccw"',
        '"turn_180"',
      ]),
    ]},
    { name: 'datum', flavor: 'core', category: 'safety', summary: 'Part coordinate zero reference (X0, Y0, Z0, C0, corner, pre_machined, work_offset, z_shift, 5-axis anchor)', params: [
      p('work_offset', 'string', false, '"G54"', '"G54"', 'Controller work coordinate offset (G54..G59)'),
      p('corner', 'ident', false, 'front_left', 'front_left', 'Corner G54/G55 datum shorthand on block stock (mill_3axis)', ['front_left', 'rear_left', 'front_right', 'rear_right', 'bottom_left', 'top_left', 'bottom_right', 'top_right']),
      p('x_zero', 'ident', false, 'stock_center', 'stock_center', 'X0 origin reference (stock_center, stock_left, stock_right, part_left, part_right, datum_bore, op1_front_face)', ['stock_center', 'stock_left', 'stock_right', 'part_left', 'part_right', 'part_center', 'center', 'datum_bore', 'op1_front_face']),
      p('y_zero', 'ident', false, 'stock_center', 'stock_center', 'Y0 origin reference (stock_center, stock_front, stock_rear, part_front, part_rear, datum_bore, shaft_centerline)', ['stock_center', 'stock_front', 'stock_rear', 'part_front', 'part_rear', 'part_center', 'center', 'datum_bore', 'shaft_centerline']),
      p('pre_machined', 'bool | ident | ident[]', false, '[left, front]', '[left, front]', 'Optional setup-local override declaring already-machined faces in local setup axes', ['all', '[left, front]', 'xy', 'left', 'right', 'front', 'rear', 'top', 'bottom']),
      p('part_ref', 'ident', false, 'outer_rect', 'outer_rect', 'Single-setup finished-wall contour reference for part_left/part_right/part_front/part_rear or corner datums (mill_3axis)'),
      p('pickup', 'ident', false, 'edge_finder', 'rough_visual', 'Datum pickup mode (edge_finder, probe, rough_visual)', ['edge_finder', 'probe', 'rough_visual']),
      p('visual_margin', 'mm', false, '3.0mm', '3.0mm', 'Visual corner pickup tolerance margin (mm) for pickup: rough_visual'),
      p('anchor', 'enum', false, 'work_offset', 'work_offset', '5-Axis datum anchor: work_offset (default WCS origin) or trunnion_center (rotary table center with riser_height)', ['work_offset', 'trunnion_center']),
      p('z_zero', 'enum', false, 'finished_front_face', 'finished_front_face', 'Lathe Z0 anchor: finished_front_face (part in -Z), raw_front_face, or jaw_stop / back_face / chuck_face (part in +Z)', ['finished_front_face', 'raw_front_face', 'jaw_stop', 'back_face', 'chuck_face', 'stock_top', 'finished_top_face']),
      p('z_shift', 'enum', false, 'auto', 'auto', 'Automatic G52/TRANS Z work shift on remaining_stock setups (auto or manual)', ['auto', 'manual']),
      p('c_zero', 'enum', false, 'arbitrary', 'hex_flat', 'Mill-turn C-axis angular zero anchor (hex_flat, keyway, cross_hole, arbitrary, or feature)', ['hex_flat', 'keyway', 'cross_hole', 'arbitrary', 'feature']),
    ]},
    { name: 'safety', flavor: 'core', category: 'safety', summary: 'Safe index/retract heights, clearance, max RPM cap, and program-level datum pickup mode', params: [
      p('retract_z', 'mm', false, '25mm', '25mm', 'Safe rapid retract height above clamps and part'),
      p('safe_z', 'mm', false, '50mm', '50mm', 'Clearance Z plane for tool changes and rapid transit'),
      p('clearance_z', 'mm', false, '5mm', '5mm', 'Local plunge approach clearance above Z top'),
      p('max_rpm', 'rpm', false, '12000 rpm', '12000 rpm', 'Maximum allowed spindle RPM clamp'),
      p('max_feed', 'mm/min', false, '4000 mm/min', '4000 mm/min', 'Maximum allowed cutting feed rate'),
      p('cut_direction', 'enum', false, 'climb', 'climb', 'Default milling engagement direction', ['climb', 'conventional']),
      p('optional_stop', 'bool', false, 'false', 'false', 'Emit M01 optional stop before tool changes', ['true', 'false']),
      p('tool_order', 'enum', false, 'batched', 'batched', 'Tool-change ordering policy: batched (dependency-safe tool batching, default) or strict (exact written step order)', ['batched', 'strict']),
      p('datum_pickup', 'enum', false, 'auto', 'auto', 'Program-level multi-setup datum pickup strategy: auto (uses declared touch_probe if present, else guided_macro), guided_macro, manual (M00 checklist), or probe', ['auto', 'guided_macro', 'manual', 'probe']),
      p('check_collisions', 'bool', false, 'true', 'true', 'Enable fixture/jaw collision checking', ['true', 'false']),
    ]},
    { name: 'defaults', flavor: 'core', category: 'structure', summary: 'Scoped operation parameter defaults inside a program, setup, or step (coolant, tool, speed, feed, strategy, step_down, ...)', params: [
      p('coolant', 'enum', false, 'flood', 'flood', 'Default coolant delivery mode', COOLANT_CHOICES),
      p('tool', 'tool', false, 'rough_12', 'rough_12', 'Default tool inherited by operations that omit tool'),
      p('speed', 'm/min | rpm', false, '8000 rpm', '8000 rpm', 'Default spindle speed inherited by operations that omit speed'),
      p('feed', 'mm/min | mm/rev', false, '1800 mm/min', '1800 mm/min', 'Default cutting feed rate inherited by operations that omit feed'),
    ]},
    { name: 'apply', flavor: 'mill_3axis', category: 'transform', summary: 'Apply symmetry or pattern transforms (mirror_x, mirror_y, bolt_circle, grid)', params: [] },
    { name: 'repeat', flavor: 'core', category: 'control', summary: 'Bounded deterministic loop (repeat N times as i)', params: [] },
    { name: 'for', flavor: 'core', category: 'control', summary: 'Iterate over an explicit compile-time list of values', params: [] },
    { name: 'assert', flavor: 'core', category: 'safety', summary: 'Compile-time geometric or process invariant check', params: [] },
  ],
  operations: [
    // --- LATHE OPERATIONS ---
    {
      name: 'face',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Face bar front end down to datum Z',
      params: [
        p('tool', 'tool', true, 'od_rough', 'od_rough', 'Facing / OD turning tool'),
        p('from_z', 'mm', true, '1.5mm', '1.5mm', 'Raw stock starting Z coordinate'),
        p('to_z', 'mm', true, '0mm', '0mm', 'Finished face Z coordinate'),
        p('doc', 'mm', true, '1.0mm', '1.0mm', 'Axial depth of cut per pass'),
        p('speed', 'm/min | rpm', true, '180 m/min', '180 m/min', 'Constant surface speed (m/min) or fixed RPM'),
        p('feed', 'mm/rev', true, '0.22 mm/rev', '0.22 mm/rev', 'Facing feed rate per spindle revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'turn_rough',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Rough turn external OD profile with finish allowance',
      params: [
        p('tool', 'tool', true, 'od_rough', 'od_rough', 'OD roughing turning tool'),
        p('profile', 'profile', true, 'od_shaft', 'od_shaft', 'Target OD profile name'),
        p('doc', 'mm', true, '2.0mm', '2.0mm', 'Radial depth of cut per roughing pass'),
        p('leave_dia', 'mm', false, '0.5mm', '0.5mm', 'Diametral stock left for finishing'),
        p('leave_z', 'mm', false, '0.15mm', '0.15mm', 'Axial shoulder stock left for finishing'),
        p('speed', 'm/min | rpm', true, '180 m/min', '180 m/min', 'Cutting surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.28 mm/rev', '0.28 mm/rev', 'Roughing feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'turn_finish',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Finish turn external OD profile to final dimensions',
      params: [
        p('tool', 'tool', true, 'od_finish', 'od_finish', 'OD finishing turning tool'),
        p('profile', 'profile', true, 'od_shaft', 'od_shaft', 'Target OD profile name'),
        p('comp_mode', 'enum', false, 'cam', 'cam', 'Nose-radius compensation mode: cam (G40) or controller (G41/G42 TNRC)', ['cam', 'controller']),
        p('speed', 'm/min | rpm', true, '220 m/min', '220 m/min', 'Finishing surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.12 mm/rev', '0.12 mm/rev', 'Finishing feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'bore_rough',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Rough bore internal ID profile after pilot drill (supports boring bar or slightly offset indexable U-drill)',
      params: [
        p('tool', 'tool', true, 'bore_bar', 'bore_bar', 'Internal boring bar or eccentric indexable U-drill (u_drill / indexable_drill)'),
        p('profile', 'profile', true, 'id_bearing_seat', 'id_bearing_seat', 'Target ID profile name'),
        p('doc', 'mm', true, '1.0mm', '1.0mm', 'Radial depth of cut per pass'),
        p('leave_dia', 'mm', false, '0.3mm', '0.3mm', 'Diametral stock left for finish bore'),
        p('leave_z', 'mm', false, '0.1mm', '0.1mm', 'Axial shoulder stock left for finish bore'),
        p('speed', 'm/min | rpm', true, '140 m/min', '140 m/min', 'Cutting surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.16 mm/rev', '0.16 mm/rev', 'Boring feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'bore_finish',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Finish bore internal ID profile to final tolerance (supports boring bar or eccentric indexable U-drill)',
      params: [
        p('tool', 'tool', true, 'bore_bar', 'bore_bar', 'Internal finishing boring bar or offset indexable U-drill (u_drill / indexable_drill)'),
        p('profile', 'profile', true, 'id_bearing_seat', 'id_bearing_seat', 'Target ID profile name'),
        p('comp_mode', 'enum', false, 'cam', 'cam', 'Nose-radius compensation mode: cam (G40) or controller (G41/G42 TNRC)', ['cam', 'controller']),
        p('speed', 'm/min | rpm', true, '170 m/min', '170 m/min', 'Finishing surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.09 mm/rev', '0.09 mm/rev', 'Finish boring feed per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'groove',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Plunge-cut OD, ID, or face groove with optional edge chamfer',
      params: [
        p('tool', 'tool', true, 'od_groove', 'od_groove', 'Grooving insert tool'),
        p('side', 'enum', true, 'od', 'od', 'Groove orientation side', ['od', 'id', 'face']),
        p('z_start', 'mm', true, '-25mm', '-25mm', 'Axial groove starting Z position'),
        p('width', 'mm', true, '3.5mm', '3.5mm', 'Total groove axial width'),
        p('to_dia', 'dia', true, 'dia 28.0mm', 'dia 28.0mm', 'Target groove root diameter'),
        p('peck', 'mm', false, '1.5mm', '1.5mm', 'Radial chip-breaking peck depth'),
        p('edge_chamfer', 'mm', false, '0.3mm', '0.3mm', 'Optional corner break chamfer at groove entry'),
        p('speed', 'm/min | rpm', true, '110 m/min', '110 m/min', 'Cutting surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.08 mm/rev', '0.08 mm/rev', 'Plunge grooving feed rate'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'thread',
      flavor: 'lathe',
      category: 'threading',
      summary: 'Single-point external or internal lathe thread (fixed RPM required)',
      params: [
        p('tool', 'tool', true, 'od_thread', 'od_thread', 'Threading insert tool'),
        p('side', 'enum', true, 'od', 'od', 'External OD or internal ID thread', ['od', 'id']),
        p('spec', 'string', true, '"M24x2"', '"M24x2"', 'Standard thread designation & pitch'),
        p('class', 'string', false, '"6g"', '"6g"', 'Thread fit class (e.g. 6g external, 6H internal)', ['"6g"', '"6H"', '"4g6g"']),
        p('cycle', 'enum', false, 'g76', 'g76', 'CNC threading cycle output format', ['g76', 'g76_one_line', 'g92']),
        p('z_start', 'mm', true, '0mm', '0mm', 'Thread entry Z coordinate'),
        p('z_end', 'mm', true, '-40mm', '-40mm', 'Thread end Z coordinate'),
        p('run_in', 'mm', false, '6.0mm', '6.0mm', 'Axial Z lead-in distance before z_start for servo sync'),
        p('infeed', 'enum', false, 'flank_29deg', 'flank_29deg', 'Infeed angle strategy', ['flank_29deg', 'radial', 'alternating']),
        p('first_pass', 'mm', false, '0.28mm', '0.28mm', 'Initial threading pass radial depth'),
        p('min_pass', 'mm', false, '0.06mm', '0.06mm', 'Minimum radial cut depth per pass'),
        p('finish_allowance', 'mm', false, '0.05mm', '0.05mm', 'Radial finishing pass allowance (G76 R word)'),
        p('spring_passes', 'count', false, '2', '2', 'Number of zero-infeed spring cleanup passes'),
        p('chamfer', 'count', false, '0', '0', 'Pull-out chamfer in tenths of a pitch (0 for exit into relief groove, 10 = 1.0P)'),
        p('taper', 'mm', false, '0mm', '0mm', 'Radial taper over thread length (0mm for straight threads)'),
        p('infeed_angle', 'deg', false, '60deg', '60deg', 'Included thread form angle for G76 infeed (60deg for ISO metric)'),
        p('speed', 'rpm', true, '800 rpm', '800 rpm', 'Fixed spindle RPM (CSS prohibited for threading)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'center_drill',
      flavor: 'lathe',
      category: 'holemaking',
      summary: 'Center drill on spindle centerline before twist drilling',
      params: [
        p('tool', 'tool', true, 'center_drill_1', 'center_drill_1', 'Center drill tool'),
        p('depth', 'mm', true, '4.0mm', '4.0mm', 'Center drill axial depth from Z0'),
        p('speed', 'rpm', true, '1500 rpm', '1500 rpm', 'Fixed spindle speed (RPM)'),
        p('feed', 'mm/rev', true, '0.08 mm/rev', '0.08 mm/rev', 'Feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'corner_break',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Break sharp turned shoulder or bar edge with chamfer/radius',
      params: [
        p('tool', 'tool', true, 'od_finish', 'od_finish', 'Turning tool for edge break'),
        p('side', 'enum', true, 'od', 'od', 'Edge location (od or id)', ['od', 'id']),
        p('at_z', 'mm', true, '0mm', '0mm', 'Axial Z location of corner'),
        p('dia', 'dia', true, 'dia 24mm', 'dia 24mm', 'Corner diameter'),
        p('size', 'mm', true, '0.5mm', '0.5mm', 'Chamfer leg size'),
        p('speed', 'm/min | rpm', true, '180 m/min', '180 m/min', 'Surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.10 mm/rev', '0.10 mm/rev', 'Feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'part_off',
      flavor: 'lathe',
      category: 'turning',
      summary: 'Part off finished workpiece from bar stock (final lathe op)',
      params: [
        p('tool', 'tool', true, 'cutoff', 'cutoff', 'Part-off blade/insert tool'),
        p('at_z', 'mm', true, '-85mm', '-85mm', 'Axial cutoff Z coordinate'),
        p('to_dia', 'dia', true, 'dia 0mm', 'dia 0mm', 'Final cutoff diameter (or bore ID)'),
        p('back_chamfer', 'mm', false, '0.5mm', '0.5mm', 'Optional back-side edge chamfer before cutoff'),
        p('slow_feed_below', 'dia', false, 'dia 18mm', 'dia 18mm', 'Diameter below which feed reduces for clean drop'),
        p('speed', 'm/min | rpm', true, '120 m/min', '120 m/min', 'Cutoff surface speed or RPM'),
        p('feed', 'mm/rev', true, '0.10 mm/rev', '0.10 mm/rev', 'Part-off feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'bar_stop',
      flavor: 'lathe',
      category: 'workholding',
      summary: 'Position turret bar stop with spindle stopped (M05) and pause (M00) to pull bar stock to exact Z stick-out',
      params: [
        p('tool', 'tool', true, 'stop_bar', 'stop_bar', 'Turret bar stop tool (type: bar_stop)'),
        p('z', 'mm', false, '1.0mm', '1.0mm', 'Target bar front-face Z stop position'),
        p('dia', 'dia', false, 'dia 0mm', 'dia 0mm', 'Radial stop contact diameter (default centerline)'),
        p('feed', 'mm/min', false, '200 mm/min', '200 mm/min', 'Approach feed rate (mm/min with spindle stopped)'),
        p('pause_note', 'string', false, '"PULL BAR AGAINST STOP & CLAMP"', '"PULL BAR AGAINST STOP & CLAMP"', 'Operator M00 instruction'),
      ],
    },
    {
      name: 'check_tool',
      flavor: 'core',
      category: 'workholding',
      summary: 'Inspect tool breakage/length/radius via controller tool-setter (probe mode) or M01 operator check (manual mode) across lathe, 3-axis & 5-axis milling',
      params: [
        p('tool', 'tool', true, 'endmill_10', 'endmill_10', 'Tool to verify after cutting'),
        p('mode', 'enum', true, 'breakage', 'breakage', 'Inspection mode', ['breakage', 'length', 'radius', 'length_and_radius']),
        p('tol', 'mm', false, '0.1mm', '0.1mm', 'Tool-setter measurement tolerance'),
        p('manual_note', 'string', false, '"INSPECT TOOL EDGE"', '"INSPECT TOOL..."', 'Custom M01 operator instruction'),
        p('stage', 'enum', false, 'all', 'all', 'Multi-stage placement: all stages where tool ran (default), first, last, or stage name', ['all', 'first', 'last']),
      ],
      lathe_params: [
        p('tool', 'tool', true, 'cutoff', 'cutoff', 'Tool to verify after cutting'),
        p('mode', 'enum', true, 'breakage', 'breakage', 'Inspection mode', ['breakage', 'length', 'radius', 'length_and_radius']),
        p('tol', 'mm', false, '0.1mm', '0.1mm', 'Tool-setter measurement tolerance'),
        p('manual_note', 'string', false, '"INSPECT PARTING BLADE EDGE"', '"INSPECT TOOL..."', 'Custom M01 operator instruction'),
      ],
    },
    {
      name: 'optional_stop',
      flavor: 'mill_3axis',
      category: 'workholding',
      summary: 'Stop coolant/spindle, retract Z home, and emit M01 optional stop (honors CNC OPT STOP switch)',
      params: [
        p('reason', 'string', false, '"INSPECT FACED SURFACE"', '"INSPECT SURFACE"', 'Optional M01 operator comment'),
        p('stage', 'enum', false, 'all', 'all', 'Optional multi-stage placement (all, first, last, or stage name)', ['all', 'first', 'last']),
      ],
    },

    // --- 3-AXIS MILLING OPERATIONS ---
    {
      name: 'face_mill',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Face mill stock top surface (or a selective boundary contour) down to target Z plane',
      params: [
        p('tool', 'tool', true, 'face_50', 'face_50', 'Face mill cutter'),
        p('boundary', 'contour | contour[]', false, 'face_zone', 'face_zone', 'Optional containment contour or list of contours [c1, c2, ...] to face selective regions (alias: boundaries)'),
        p('boundaries', 'contour[]', false, '[pad_l, pad_r]', '[c1, c2]', 'Plural alias for boundary — list of containment contours [c1, c2, ...] to face in one operation'),
        p('from_z', 'mm', true, '1.5mm', '1.5mm', 'Starting top stock Z height'),
        p('to_z', 'mm', true, '0mm', '0mm', 'Finished face Z height'),
        p('stage_z', 'stage[]', false, '[stage(name: "Stage 1A", skip: true, already_at_z: -1.5mm), stage(name: "Stage 1B", from_z: 0.3mm, to_z: -1.5mm)]', '[stage(name: "1A", skip: true, already_at_z: -1.5mm)]', 'Optional per-stage (from_z, to_z, step_down, skip, already_at_z) overrides for multi-stage setups'),
        p('stages', 'string[]', false, '["1B"]', '["1B"]', 'Optional allow-list of workholding stage names/indices to run this operation in'),
        p('skip_stages', 'string[]', false, '["1A"]', '["1A"]', 'Optional deny-list of workholding stage names/indices to skip for this operation'),
        p('step_down', 'mm', true, '1.5mm', '1.5mm', 'Axial depth of cut per facing level'),
        p('step_over', '% | mm', true, '65%', '65%', 'Radial cutter engagement (% of dia or mm)'),
        p('strategy', 'enum', false, 'auto', 'hem', 'Facing strategy: auto (picks HEM side-facing for deep solid-endmill cuts or conventional shallow passes), conventional (wide 65–75% step-over × shallow depth), or hem (deep-flute side-facing: 12–15% radial step-over × deep axial depth + chip thinning)', ['auto', 'conventional', 'hem']),
        p('pattern', 'enum', false, 'zigzag', 'one_way', 'Facing pass pattern: zigzag (default) or one_way unidirectional climb', ['zigzag', 'one_way']),
        p('speed', 'rpm', true, '4000 rpm', '4000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1600 mm/min', '1600 mm/min', 'Cutting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'level_rough',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Rough 3D cavity or open region by constant Z levels',
      params: [
        p('tool', 'tool', true, 'rough_12', 'rough_12', 'Roughing flat end mill'),
        p('tools', 'auto | tool[]', false, 'auto', 'auto', 'Multi-tool material removal: auto (automatically pick the fastest safe combination from all compatible milling tools) or an explicit list [tool_a, tool_b, ...]', ['auto']),
        p('optimize', 'enum', false, 'balanced', 'balanced', 'Multi-tool optimization objective: balanced (recommended — fastest cycle time while preferring indexable face mills on wide open slabs to save endmill wear), fastest (minimize total cycle time including tool changes), or tool_life (maximize indexable face-mill usage)', ['balanced', 'fastest', 'tool_life']),
        p('finish', 'bool', false, 'false', 'false', 'Auto-emit a final wall/floor finish pass after multi-tool roughing using the smallest dispatched end mill', ['true', 'false']),
        p('boundary', 'contour | contour[]', true, 'main_pocket', 'main_pocket', 'Outer roughing boundary contour or list of contours [c1, c2, ...] (alias: boundaries)'),
        p('boundaries', 'contour[]', false, '[cavity_l, cavity_r]', '[c1, c2]', 'Plural alias for boundary — list of roughing boundary contours [c1, c2, ...] to machine in one operation'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Top Z elevation of roughing region'),
        p('z_bottom', 'mm', true, '-12mm', '-12mm', 'Bottom Z elevation of roughing region'),
        p('step_down', 'mm', true, '2.0mm', '2.0mm', 'Z slice thickness per level'),
        p('step_over', '% | mm', true, '50%', '50%', 'Radial step-over engagement'),
        p('leave_wall', 'mm', false, '0.5mm', '0.5mm', 'Radial finishing stock left on walls'),
        p('leave_floor', 'mm', false, '0.25mm', '0.25mm', 'Axial finishing stock left on floor'),
        p('speed', 'rpm', true, '8000 rpm', '8000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1800 mm/min', '1800 mm/min', 'Cutting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'pocket',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Clear enclosed pocket cavity with optional bosses/islands',
      params: [
        p('tool', 'tool', true, 'rough_12', 'rough_12', 'Flat end mill (requires center_cutting or helix/ramp entry)'),
        p('tools', 'auto | tool[]', false, 'auto', 'auto', 'Multi-tool material removal: auto (automatically pick the fastest safe combination from all compatible milling tools) or an explicit list [tool_a, tool_b, ...]', ['auto']),
        p('optimize', 'enum', false, 'balanced', 'balanced', 'Multi-tool optimization objective: balanced (recommended — fastest cycle time while preferring indexable face mills on wide open slabs to save endmill wear), fastest (minimize total cycle time including tool changes), or tool_life (maximize indexable face-mill usage)', ['balanced', 'fastest', 'tool_life']),
        p('finish', 'bool', false, 'false', 'false', 'Auto-emit a final wall/floor finish pass after multi-tool roughing using the smallest dispatched end mill', ['true', 'false']),
        p('boundary', 'contour | contour[]', true, 'main_pocket', 'main_pocket', 'Outer pocket boundary contour or list of contours [c1, c2, ...] (alias: boundaries)'),
        p('boundaries', 'contour[]', false, '[pocket_l, pocket_r]', '[c1, c2]', 'Plural alias for boundary — list of pocket boundary contours [c1, c2, ...] to clear in one operation'),
        p('islands', 'contour[]', false, '[]', '[center_boss]', 'Optional list of internal island contours to avoid'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Pocket top Z plane'),
        p('z_bottom', 'mm', true, '-10mm', '-10mm', 'Pocket floor Z depth'),
        p('step_down', 'mm', true, '3.0mm', '3.0mm', 'Axial depth per pass'),
        p('step_over', '% | mm', true, '45%', '45%', 'Radial step-over (% of cutter dia)'),
        p('strategy', 'enum', false, 'auto', 'adaptive', 'Clearing strategy: auto, concentric, trochoidal, adaptive, or hem (high-efficiency milling)', ['auto', 'concentric', 'trochoidal', 'adaptive', 'hem']),
        p('open_sides', 'auto | side_list', false, 'auto', '["+x"]', 'Open stock sides for horizontal open-air entry: auto, none, or list from ["+x", "-x", "+y", "-y"]', ['auto', 'none', '["+x"]', '["+x", "+y"]']),
        p('micro_lift', 'mm', false, '0.2mm', '0.2mm', 'Z micro-lift on open-air adaptive/trochoidal return chords (0mm disables)'),
        p('max_engagement', 'deg | %', false, '45deg', '45deg', 'Maximum cutter radial engagement angle (deg) or percentage (%)'),
        p('chip_thinning', 'bool', false, 'true', 'true', 'Enable radial chip-thinning (RCT) feed compensation when ae < 50% D', ['true', 'false']),
        p('entry', 'entry', false, 'helix(dia: 10mm, ramp: 3deg)', 'helix(dia: 10mm, ramp: 3deg)', 'Z entry strategy (helix, ramp, or plunge)'),
        p('leave_wall', 'mm', false, '0.25mm', '0.25mm', 'Wall finishing allowance'),
        p('leave_floor', 'mm', false, '0.15mm', '0.15mm', 'Floor finishing allowance'),
        p('comp_mode', 'enum', false, 'cam', 'cam', 'Cutter radius compensation for finish wall pass: cam (G40), wear (G41/G42 with D=0.000), or controller (nominal contour + G41/G42)', ['cam', 'wear', 'controller']),
        p('speed', 'rpm', true, '8000 rpm', '8000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1800 mm/min', '1800 mm/min', 'Cutting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'rest_pocket',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Rest-machine tight pocket corners left behind by a larger roughing cutter',
      params: [
        p('tool', 'tool', true, 'finish_6', 'finish_6', 'Smaller end mill for corner cleanout'),
        p('boundary', 'contour | contour[]', true, 'main_pocket', 'main_pocket', 'Target pocket boundary contour or list of contours [c1, c2, ...] (alias: boundaries)'),
        p('boundaries', 'contour[]', false, '[pocket_l, pocket_r]', '[c1, c2]', 'Plural alias for boundary — list of pocket boundary contours [c1, c2, ...] to rest-machine in one operation'),
        p('islands', 'contour[]', false, '[]', '[center_boss]', 'Optional islands inside pocket'),
        p('from_tool', 'tool', true, 'rough_12', 'rough_12', 'Previous larger tool whose uncut material is targeted'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Top Z elevation'),
        p('z_bottom', 'mm', true, '-10mm', '-10mm', 'Bottom Z elevation'),
        p('step_down', 'mm', true, '3.0mm', '3.0mm', 'Axial depth per pass'),
        p('leave_wall', 'mm', false, '0.25mm', '0.25mm', 'Remaining wall finish allowance'),
        p('speed', 'rpm', true, '10000 rpm', '10000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1200 mm/min', '1200 mm/min', 'Cutting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'profile_outside',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Mill outside of a closed contour or along an open path',
      params: [
        p('tool', 'tool', true, 'rough_12', 'rough_12', 'End mill for outside contour'),
        p('tools', 'auto | tool[]', false, 'auto', 'auto', 'Multi-tool material removal: auto (automatically pick the fastest safe combination from all compatible milling tools) or an explicit list [tool_a, tool_b, ...]', ['auto']),
        p('optimize', 'enum', false, 'balanced', 'balanced', 'Multi-tool optimization objective: balanced (recommended — fastest cycle time while preferring indexable face mills on wide open slabs to save endmill wear), fastest (minimize total cycle time including tool changes), or tool_life (maximize indexable face-mill usage)', ['balanced', 'fastest', 'tool_life']),
        p('finish', 'bool', false, 'false', 'false', 'Auto-emit a final wall/floor finish pass after multi-tool roughing using the smallest dispatched end mill', ['true', 'false']),
        p('contour', 'contour | contour[]', true, 'outer_profile', 'outer_profile', 'Closed contour or list of contours [c1, c2, ...] to machine outside (alias: contours)'),
        p('contours', 'contour[]', false, '[boss_l, boss_r]', '[c1, c2]', 'Plural alias for contour — list of contours [c1, c2, ...] to machine outside in one operation'),
        p('sides', 'enum', false, 'all', 'x_ends', 'Selected outer walls: all (closed loop), x_ends / left / right (non-jaw ±X ends), or y_ends / front / rear', ['all', 'x_ends', 'left', 'right', 'y_ends', 'front', 'rear']),
        p('z_top', 'mm', true, '0mm', '0mm', 'Top Z elevation'),
        p('z_bottom', 'mm', true, '-20mm', '-20mm', 'Bottom Z depth'),
        p('step_down', 'mm', true, '4.5mm', '4.5mm', 'Axial step-down per pass'),
        p('strategy', 'enum', false, 'auto', 'hem', 'Outside profiling strategy: auto (picks deep-flute HEM outside peel on thick radial stock, or clean contour finish on light skims), conventional (traditional contour profiling with wider radial step-over and shallower axial passes), or hem (deep-flute HEM outside-in peeling: light 10–14% radial step-over × deep axial depth + radial chip thinning)', ['auto', 'conventional', 'hem']),
        p('chip_thinning', 'bool', false, 'true', 'true', 'Enable radial chip-thinning (RCT) feed compensation when ae < 50% D', ['true', 'false']),
        p('leave_wall', 'mm', false, '0mm', '0.25mm', 'Wall finishing stock (0mm for finish pass)'),
        p('comp_mode', 'enum', false, 'cam', 'cam', 'Cutter radius compensation: cam (G40), wear (G41/G42 with D=0.000), or controller (nominal contour + G41/G42)', ['cam', 'wear', 'controller']),
        p('lead_in', 'lead', false, 'arc(rad: 4mm)', 'arc(rad: 4mm)', 'Smooth tangential arc lead-in'),
        p('speed', 'rpm', true, '8000 rpm', '8000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1400 mm/min', '1400 mm/min', 'Cutting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'profile_inside',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Finish-mill the inside wall of a pocket or cutout contour',
      params: [
        p('tool', 'tool', true, 'finish_6', 'finish_6', 'Finishing end mill'),
        p('contour', 'contour | contour[]', true, 'main_pocket', 'main_pocket', 'Closed contour or list of contours [c1, c2, ...] to machine inside (alias: contours)'),
        p('contours', 'contour[]', false, '[pocket_l, pocket_r]', '[c1, c2]', 'Plural alias for contour — list of contours [c1, c2, ...] to machine inside in one operation'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Top Z elevation'),
        p('z_bottom', 'mm', true, '-10mm', '-10mm', 'Bottom Z depth'),
        p('step_down', 'mm', true, '5.0mm', '5.0mm', 'Axial depth per pass'),
        p('strategy', 'enum', false, 'auto', 'hem', 'Inside profiling strategy: auto, conventional (traditional contour profiling passes), or hem (high-efficiency light radial step-over × deep axial depth + radial chip thinning)', ['auto', 'conventional', 'hem']),
        p('chip_thinning', 'bool', false, 'true', 'true', 'Enable radial chip-thinning (RCT) feed compensation when ae < 50% D', ['true', 'false']),
        p('leave_wall', 'mm', false, '0mm', '0mm', 'Remaining radial stock'),
        p('comp_mode', 'enum', false, 'cam', 'cam', 'Cutter radius compensation: cam (G40), wear (G41/G42 with D=0.000), or controller (nominal contour + G41/G42)', ['cam', 'wear', 'controller']),
        p('lead_in', 'lead', false, 'arc(rad: 3mm)', 'arc(rad: 3mm)', 'Tangential arc lead-in'),
        p('speed', 'rpm', true, '10000 rpm', '10000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1100 mm/min', '1100 mm/min', 'Cutting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'slot',
      flavor: 'mill_3axis',
      category: 'milling',
      summary: 'Mill straight or contoured slot (supports entry: auto / tools: auto open-air entry pilot drilling for narrow closed slots)',
      params: [
        p('tool', 'tool', false, 'finish_6', 'finish_6', 'Slotting end mill (omit when using multi-tool tools)'),
        p('tools', 'tool_list | auto', false, 'auto', 'auto', 'Multi-tool slot & entry-pilot pool: list of tool names or auto', ['auto']),
        p('optimize', 'enum', false, 'balanced', 'balanced', 'Multi-tool optimization policy: balanced, fastest, or tool_life', ['balanced', 'fastest', 'tool_life']),
        p('path', 'path', true, 'line from (-20mm, 0mm) to (20mm, 0mm)', 'line from (-20mm, 0mm) to (20mm, 0mm)', 'Slot centerline path'),
        p('width', 'mm', false, '8mm', '8mm', 'Slot width (must be >= tool diameter)'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Slot top Z elevation'),
        p('z_bottom', 'mm', true, '-6mm', '-6mm', 'Slot floor Z depth'),
        p('max_drill_tip_z', 'mm', false, '-20mm', '-20mm', 'Optional hard minimum Z floor enforced on auto-injected entry pilot drill tip'),
        p('step_down', 'mm', true, '2.0mm', '2.0mm', 'Axial depth per pass'),
        p('entry', 'entry_call', false, 'auto', 'auto', 'Z entry mode (auto enables automatic open-air entry pilot drill on narrow closed slots)', ['auto', 'ramp(angle: 3deg)', 'helix(dia: 5mm, ramp: 3deg)', 'plunge']),
        p('speed', 'rpm', true, '8000 rpm', '8000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '900 mm/min', '900 mm/min', 'Slotting feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'spot_drill',
      flavor: 'mill_3axis',
      category: 'holemaking',
      summary: 'Spot-drill and pre-chamfer hole centers prior to twist drilling',
      params: [
        p('tool', 'tool', true, 'spot_10', 'spot_10', 'Spot drill tool'),
        p('at', 'point[]', true, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Hole XY coordinate list or points identifier'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Surface Z elevation'),
        p('depth', 'mm', true, '3.0mm', '3.0mm', 'Spot drill depth below z_top'),
        p('speed', 'rpm', true, '4500 rpm', '4500 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '350 mm/min', '350 mm/min', 'Plunge feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'countersink',
      flavor: 'mill_3axis',
      category: 'holemaking',
      summary: 'Countersink conical bevel at hole entrance',
      params: [
        p('tool', 'tool', true, 'chamfer_10', 'chamfer_10', 'Countersink or chamfer tool'),
        p('at', 'point[]', true, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Hole XY coordinate list'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Surface Z elevation'),
        p('dia', 'mm', false, '10.4mm', '10.4mm', 'Target countersink top diameter'),
        p('depth', 'mm', true, '2.5mm', '2.5mm', 'Countersink plunge depth'),
        p('speed', 'rpm', true, '3000 rpm', '3000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '250 mm/min', '250 mm/min', 'Plunge feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'bore',
      flavor: 'mill_3axis',
      category: 'holemaking',
      summary: 'Precision single-point boring or helical circular boring (supports multi-tool drill-then-enlarge via tools: auto)',
      params: [
        p('tool', 'tool', false, 'bore_head', 'bore_head', 'Precision milling boring head or end mill (omit when using multi-tool tools)'),
        p('tools', 'tool_list | auto', false, 'auto', 'auto', 'Multi-tool drill-then-enlarge pool: list of drill/endmill names or auto', ['auto']),
        p('optimize', 'enum', false, 'balanced', 'balanced', 'Multi-tool optimization policy: balanced, fastest, or tool_life', ['balanced', 'fastest', 'tool_life']),
        p('finish', 'bool', false, 'false', 'true', 'Automatically emit rough + wear-compensated wall finish helical pass', ['false', 'true']),
        p('max_drill_tip_z', 'mm', false, '-22.0mm', '-22.0mm', 'Optional hard minimum Z floor enforced on auto-injected pilot drill tip'),
        p('at', 'point[]', true, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Bore XY coordinate list'),
        p('dia', 'mm', false, '20mm', '20mm', 'Target bore diameter (> tool.dia) for helical circular boring'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Surface Z elevation'),
        p('z_bottom', 'mm', false, '-18mm', '-18mm', 'Final bottom Z level of bore'),
        p('depth', 'mm', false, '18mm', '18mm', 'Bore depth below z_top'),
        p('speed', 'rpm', true, '1800 rpm', '1800 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '150 mm/min', '150 mm/min', 'Boring feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'circle_mill',
      flavor: 'mill_3axis',
      category: 'holemaking',
      summary: 'Helical circular milling of bores directly at XY points (supports multi-tool drill-then-enlarge via tools: auto)',
      params: [
        p('tool', 'tool', false, 'em_6', 'em_6', 'Flat or bull-nose end mill (omit when using multi-tool tools)'),
        p('tools', 'tool_list | auto', false, 'auto', 'auto', 'Multi-tool drill-then-enlarge pool: list of drill/endmill names or auto', ['auto']),
        p('optimize', 'enum', false, 'balanced', 'balanced', 'Multi-tool optimization policy: balanced, fastest, or tool_life', ['balanced', 'fastest', 'tool_life']),
        p('finish', 'bool', false, 'false', 'true', 'Automatically emit rough + wear-compensated wall finish helical pass', ['false', 'true']),
        p('max_drill_tip_z', 'mm', false, '-22.0mm', '-22.0mm', 'Optional hard minimum Z floor enforced on auto-injected pilot drill tip'),
        p('at', 'point[]', true, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Bore XY coordinate list'),
        p('dia', 'mm', true, '20mm', '20mm', 'Target bore diameter (> tool.dia)'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Surface Z elevation'),
        p('z_bottom', 'mm', false, '-18mm', '-18mm', 'Final bottom Z level of bore'),
        p('depth', 'mm', false, '18mm', '18mm', 'Bore depth below z_top'),
        p('speed', 'rpm', true, '3100 rpm', '3100 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '230 mm/min', '230 mm/min', 'Helical milling feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'edge_break',
      flavor: 'mill_3axis',
      category: 'finishing',
      summary: 'Chamfer or corner-round sharp outer or pocket edges at a Z face',
      params: [
        p('tool', 'tool', true, 'chamfer_10', 'chamfer_10', 'Chamfer mill or corner-rounding mill'),
        p('contour', 'contour | contour[]', true, 'outer_profile', 'outer_profile', 'Target edge contour or list of contours [c1, c2, ...] to break/chamfer (alias: contours)'),
        p('contours', 'contour[]', false, '[outer_profile, main_pocket]', '[c1, c2]', 'Plural alias for contour — list of edge contours [c1, c2, ...] to break/chamfer in one operation'),
        p('side', 'enum', false, 'outside', 'outside', 'Machining side of contour', ['outside', 'inside']),
        p('z_face', 'mm', true, '0mm', '0mm', 'Z height of the face whose edge is broken'),
        p('size', 'mm', true, '0.8mm', '0.8mm', 'Chamfer/edge-break width'),
        p('speed', 'rpm', true, '8000 rpm', '8000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '1200 mm/min', '1200 mm/min', 'Edge-break feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'engrave',
      flavor: 'mill_3axis',
      category: 'finishing',
      summary: 'Single-line CNC vector text or 2D contour engraving with minimal pen-lifts',
      params: [
        p('tool', 'tool', true, 'engrave_v', 'engrave_v', 'Engraver, spot drill, chamfer mill, or ball end mill'),
        p('text', 'string', false, '"PART-01 REV A"', '"PART-01 REV A"', 'ASCII text string to engrave (or use contour / contours to trace 2D geometry)'),
        p('contour', 'contour | contour[]', false, 'engrave_path', 'engrave_path', 'Optional 2D contour or list of contours [c1, c2, ...] to engrave/trace (alias: contours)'),
        p('contours', 'contour[]', false, '[logo_l, logo_r]', '[c1, c2]', 'Plural alias for contour — list of 2D contours [c1, c2, ...] to engrave/trace in one operation'),
        p('at', 'point2d', false, '(0mm, 0mm)', '(0mm, 0mm)', 'Anchor XY position on the part face (for text engraving)'),
        p('height', 'mm', false, '6mm', '6mm', 'Character cap height in mm (for text engraving)'),
        p('depth', 'mm', true, '0.25mm', '0.25mm', 'Engraving depth below z_face (typically 0.1–0.5mm)'),
        p('z_face', 'mm', false, '0mm', '0mm', 'Surface Z elevation to engrave on (default 0mm)'),
        p('angle', 'deg', false, '0deg', '0deg', 'Optional counter-clockwise rotation angle around anchor point'),
        p('align', 'enum', false, 'left', 'center', 'Horizontal text alignment relative to anchor point', ['left', 'center', 'right']),
        p('spacing', 'count', false, '1.0', '1.0', 'Optional character spacing multiplier (default 1.0)'),
        p('speed', 'rpm', true, '6000 rpm', '6000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '250 mm/min', '250 mm/min', 'Engraving feed rate (mm/min)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'surface_finish',
      flavor: 'mill_3axis',
      category: 'finishing',
      summary: '3D ball end-mill surface finishing with controlled scallop height',
      params: [
        p('tool', 'tool', true, 'ball_6', 'ball_6', 'Ball end mill cutter'),
        p('boundary', 'contour | contour[]', true, 'main_pocket', 'main_pocket', '3D surface finishing boundary contour or list of contours [c1, c2, ...] (alias: boundaries)'),
        p('boundaries', 'contour[]', false, '[surf_l, surf_r]', '[c1, c2]', 'Plural alias for boundary — list of 3D finishing boundary contours [c1, c2, ...] in one operation'),
        p('z_top', 'mm', true, '0mm', '0mm', 'Top Z elevation'),
        p('z_bottom', 'mm', true, '-10mm', '-10mm', 'Lowest Z elevation'),
        p('scallop', 'mm', false, '0.0125mm', '0.0125mm', 'Target surface cusp/scallop height'),
        p('step_over', 'mm', false, '0.35mm', '0.35mm', 'Row-to-row ball step-over'),
        p('speed', 'rpm', true, '12000 rpm', '12000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '2000 mm/min', '2000 mm/min', 'Finishing feed rate (mm/min)'),
        p('coolant', 'enum', false, 'mist', 'mist', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'sampled_surface',
      flavor: 'mill_3axis',
      category: 'finishing',
      summary: 'Verbatim 3D ball-end-mill or multi-pass sampled toolpath block with optional CNC-GC06 gouge geometry',
      params: [
        p('tool', 'tool', true, 'ball_6', 'ball_6', 'Cutter declared in tools block'),
        p('contour', 'contour', false, 'outer_rect', 'outer_rect', 'Optional target contour for CNC-GC06 gouge verification (defaults to side: outside)'),
        p('boundary', 'contour', false, 'pocket_bnd', 'pocket_bnd', 'Optional boundary contour for CNC-GC06 gouge verification (defaults to side: inside)'),
        p('side', 'enum', false, 'outside', 'outside', 'Side of target contour/boundary for CNC-GC06 verification', ['inside', 'outside']),
        p('islands', 'contour[]', false, '[boss]', '[boss]', 'Optional protected island contours'),
        p('leave_wall', 'mm', false, '0mm', '0.2mm', 'Optional radial stock allowance kept on protected walls'),
        p('leave_floor', 'mm', false, '0mm', '0.1mm', 'Optional axial stock allowance kept above z_bottom'),
        p('z_top', 'mm', false, '0mm', '0mm', 'Upper Z bound of 3D surface'),
        p('z_bottom', 'mm', false, '-8mm', '-8mm', 'Lower Z bound of 3D surface'),
        p('retract_z', 'mm', false, '25mm', '25mm', 'Safe retract plane Z'),
        p('speed', 'rpm | m/min', true, '12000 rpm', '12000 rpm', 'Spindle speed'),
        p('feed', 'mm/min | mm/tooth', true, '1500 mm/min', '1500 mm/min', 'Default cutting feed rate'),
        p('moves', 'move_list', true, '[]', '[]', 'Verbatim rapid/line/arc_cw/arc_ccw/dwell moves'),
        p('coolant', 'enum', false, 'mist', 'mist', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'raw_toolpath',
      flavor: 'mill_3axis',
      category: 'finishing',
      summary: 'Verbatim 3-axis toolpath block (alias of sampled_surface) with optional CNC-GC06 gouge geometry',
      params: [
        p('tool', 'tool', true, 'finish_6', 'finish_6', 'Cutter declared in tools block'),
        p('contour', 'contour', false, 'outer_rect', 'outer_rect', 'Optional target contour for CNC-GC06 gouge verification (defaults to side: outside)'),
        p('boundary', 'contour', false, 'pocket_bnd', 'pocket_bnd', 'Optional boundary contour for CNC-GC06 gouge verification (defaults to side: inside)'),
        p('side', 'enum', false, 'outside', 'outside', 'Side of target contour/boundary for CNC-GC06 verification', ['inside', 'outside']),
        p('islands', 'contour[]', false, '[boss]', '[boss]', 'Optional protected island contours'),
        p('leave_wall', 'mm', false, '0mm', '0.2mm', 'Optional radial stock allowance kept on protected walls'),
        p('leave_floor', 'mm', false, '0mm', '0.1mm', 'Optional axial stock allowance kept above z_bottom'),
        p('z_top', 'mm', false, '0mm', '0mm', 'Upper Z bound'),
        p('z_bottom', 'mm', false, '-8mm', '-8mm', 'Lower Z bound'),
        p('retract_z', 'mm', false, '25mm', '25mm', 'Safe retract plane Z'),
        p('speed', 'rpm | m/min', true, '10000 rpm', '10000 rpm', 'Spindle speed'),
        p('feed', 'mm/min | mm/tooth', true, '1200 mm/min', '1200 mm/min', 'Default cutting feed rate'),
        p('moves', 'move_list', true, '[]', '[]', 'Verbatim rapid/line/arc_cw/arc_ccw/dwell moves'),
        p('coolant', 'enum', false, 'mist', 'mist', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'clamp_swap',
      flavor: 'mill_3axis',
      category: 'workholding',
      summary: 'Emit planned M00 operator pause to move strap clamps and clear keep-out zones',
      params: [
        p('release_clamps', 'string[]', true, '["left_strap", "right_strap"]', '["left_strap"]', 'Names of workholding clamps released after pause'),
        p('pause_reason', 'string', true, '"Move strap clamps to center tapped holes"', '"Move strap clamps..."', 'Operator instruction comment printed at M00'),
      ],
    },
    {
      name: 'reclamp',
      flavor: 'mill_3axis',
      category: 'workholding',
      summary: 'Planned M00 operator reclamping pause (flip, reseat on finished walls, clamp swap, or mount on dowel pins)',
      params: [
        p('action', 'enum', true, 'reseat_on_finished_walls', 'reseat_on_finished_walls', 'Physical workholding action performed at M00', ['flip', 'reseat_on_finished_walls', 'clamp_swap', 'mount_on_pins']),
        p('seats', 'seat[]', false, '[seat(feature: "D_REAR_WALL", against: fixed_jaw)]', '[seat(...)]', 'Finished features seated against physical vise/fixture references'),
        p('release', 'string[]', false, '[]', '["left_strap", "right_strap"]', 'Clamp names released during clamp_swap'),
        p('instruction', 'string', true, '"Open vise, wipe chips, seat finished walls against fixed jaw and vise stop, tighten."', '"Operator reclamp instruction..."', 'Plain-English operator instruction displayed at M00'),
      ],
    },
    {
      name: 'locate_datum',
      flavor: 'core',
      category: 'workholding',
      summary: 'Establish work offset via Touch Probe (G65 P9811 / CYCLE978 / CALL OO10 / G38.2) or Manual Pickup (M00) on mill or lathe',
      params: [
        p('work_offset', 'string', true, '"G55"', '"G55"', 'Work offset register (e.g. G55)'),
        p('method', 'enum', false, 'auto', 'auto', 'Datum pickup execution mode: auto (uses declared touch_probe if present, else guided_macro), guided_macro, manual (M00 checklist), or probe', ['auto', 'guided_macro', 'manual', 'probe']),
        p('seed', 'locator', false, 'known_rough', 'operator_seed(feature: "D_HOLE_A")', 'Bootstrap navigation mode (known_rough, operator_seed, coarse_outer_then_fine)', ['known_rough', 'operator_seed(feature: "D_HOLE_A")', 'coarse_outer_then_fine(contour: outer_profile)']),
        p('xy', 'locator', true, 'bore(datum: "D_CENTER_BORE", dia: 32mm, tol: 0.05mm)', 'two_slots(datum_a: "D_SLOT_L", datum_b: "D_SLOT_R", origin: midpoint)', 'XY origin locator (mill: bore, two_holes, two_slots, rect_web, x_web, end_wall, slot_center, corner, vise_stop)'),
        p('rotation', 'locator', true, 'fixed_jaw(datum: "D_REAR_WALL")', 'two_bores(datum_a: "D_HOLE_A", datum_b: "D_HOLE_B")', 'Z-axis angular alignment lock (mill)'),
        p('z', 'locator', true, 'fresh_faced_top(z: 0mm)', 'parallels(height: part_h)', 'Z0 reference (mill: surface/shelf/fresh_faced_top/parallels/parallels_plus_height; lathe: front_face/shoulder)'),
        p('probe_tool', 'tool', false, 'probe_3d', 'probe_3d', 'Touch probe tool (type: touch_probe); auto-bound to first declared touch_probe when omitted'),
        p('tol', 'mm', false, '0.5mm', '0.5mm', 'Z-surface probing tolerance'),
        p('manual_method', 'ident', false, 'vise_stop_and_edge_finder', 'touch_face', 'Manual shop-floor datum pickup method'),
        p('manual_note', 'string', false, '"Indicate bore/walls and confirm G55 before cutting."', '"Manual pickup instruction..."', 'Detailed manual pickup note for operator'),
      ],
      lathe_params: [
        p('work_offset', 'string', false, '"G54"', '"G54"', 'Work offset register to set (e.g. G54, G55)'),
        p('method', 'enum', false, 'auto', 'auto', 'Datum pickup execution mode: auto (uses declared touch_probe if present, else guided_macro), guided_macro, manual (M00 checklist), or probe', ['auto', 'guided_macro', 'manual', 'probe']),
        p('z', 'locator', true, 'front_face(expected_z: 0mm, tol: 0.5mm)', 'shoulder(at_dia: 30mm, expected_z: -20mm, tol: 0.2mm)', 'Lathe Z0 reference: front_face(expected_z, tol) or shoulder(at_dia, expected_z, tol)'),
        p('probe_tool', 'tool', false, 'z_probe', 'z_probe', 'Turret touch_probe tool; auto-bound to first declared touch_probe when omitted'),
        p('tol', 'mm', false, '0.5mm', '0.5mm', 'Probing tolerance window'),
        p('manual_method', 'ident', false, 'skim_face', 'skim_face', 'Manual Z0 touch-off method'),
        p('manual_note', 'string', false, '"Touch front face & set G54 Z0"', '"Touch front face..."', 'Operator M00 pickup instruction'),
      ],
    },
    {
      name: 'datum_pickup',
      flavor: 'mill_3axis',
      category: 'workholding',
      summary: 'Cross-setup datum handoff: manual operator checklist (M00) or automated 3D touch-probe cycle (G65)',
      params: [
        p('work_offset', 'string', true, '"G55"', '"G55"', 'Work offset register set by this pickup (e.g. G55)'),
        p('method', 'enum', false, 'auto', 'auto', 'Datum pickup execution mode: auto (uses declared touch_probe if present, else guided_macro), guided_macro, manual (M00 checklist), or probe', ['auto', 'guided_macro', 'manual', 'probe']),
        p('flip_note', 'string', true, '"Flip plate 180 deg about X onto parallels"', '"Flip part..."', 'Physical flip and clamping instruction'),
        p('from_datum', 'string', true, '"D_CENTER_BORE"', '"D_CENTER_BORE"', 'Named datum_tag published by an earlier setup'),
        p('feature_type', 'enum', true, 'bore', 'bore', 'Reference feature geometry for pickup', ['bore', 'boss', 'corner', 'web', 'surface_z']),
        p('nominal_dia', 'mm', false, '32mm', '32mm', 'Nominal bore/boss diameter for probing'),
        p('tol_dia', 'mm', false, '0.05mm', '0.05mm', 'Size verification tolerance during probe cycle'),
        p('z_surface', 'mm', false, '4.5mm', '4.5mm', 'Expected Z height of top surface to probe'),
        p('probe_tool', 'tool', false, 'probe_3d', 'probe_3d', '3D touch_probe tool; auto-bound to first declared touch_probe when omitted'),
        p('manual_method', 'string', false, '"dial_indicator_bore_and_parallels_z"', '"dial_indicator..."', 'Shop-floor manual pickup method'),
        p('manual_note', 'string', false, '"Dial-indicate bore -> G55 X0 Y0; touch parallels -> G55 Z0"', '"Dial-indicate..."', 'Detailed manual pickup operator instruction'),
      ],
    },

    // --- 5-AXIS SIMULTANEOUS OPERATIONS ---
    {
      name: 'sampled_5axis',
      flavor: 'mill_5axis',
      category: 'milling',
      summary: 'Simultaneous 5-axis pass-through toolpath with RTCP (G43.4 / TRAORI) and tool-axis orientation vectors',
      params: [
        p('tool', 'tool', true, 'bm8', 'bm8', '5-axis ball or bull end mill'),
        p('rtcp', 'bool', false, 'true', 'true', 'Enable TCPC / RTCP tool-center-point control (G43.4 / TRAORI)', ['true', 'false']),
        p('feed_mode', 'enum', false, 'inverse_time', 'inverse_time', 'Simultaneous feed mode (G93 inverse_time or G94 mm_min)', ['inverse_time', 'mm_min']),
        p('speed', 'rpm', true, '12000 rpm', '12000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min', true, '900 mm/min', '900 mm/min', 'Surface tip feed rate (mm/min)'),
        p('moves', 'move5d[]', true, '[rapid(x: 0mm, y: -40mm, z: 18mm, a: 30deg, c: 0deg), line(x: 0mm, y: -35mm, z: -2mm, a: 30deg, c: 0deg, feed: 600 mm/min)]', '[rapid(...), line(...)]', '5-axis sampled rapid/line moves with X/Y/Z + rotary A/B/C or tx/ty/tz'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },

    // --- MILL-TURN OPERATIONS (MAZAK INTEGREX) ---
    {
      name: 'back_face',
      flavor: 'mill_turn',
      category: 'turning',
      summary: 'Face rear cutoff face in opposing sub-spindle (Op 2 back-working)',
      params: [
        p('tool', 'tool', true, 'od_finish', 'od_finish', 'Facing turning tool'),
        p('from_z', 'mm', true, '-80mm', '-80mm', 'Starting rear Z position'),
        p('to_z', 'mm', true, '-79mm', '-79mm', 'Finished rear face Z position'),
        p('doc', 'mm', true, '1.0mm', '1.0mm', 'Axial depth of cut per pass'),
        p('speed', 'm/min | rpm', true, '200 m/min', '200 m/min', 'Surface speed or fixed RPM'),
        p('feed', 'mm/rev', true, '0.14 mm/rev', '0.14 mm/rev', 'Feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'part_transfer',
      flavor: 'mill_turn',
      category: 'workholding',
      summary: 'Automated synchronized main-to-sub-spindle part transfer & cut-off for Op 2 back-working',
      params: [
        p('sub_grip_len', 'mm', true, '22mm', '22mm', 'Axial grip length inside sub-spindle jaws'),
        p('sync_rpm', 'rpm', true, '600 rpm', '600 rpm', 'Synchronized main + sub-spindle rotation speed during transfer'),
        p('part_off_tool', 'tool', true, 'cutoff', 'cutoff', 'Part-off grooving blade tool'),
        p('at_z', 'mm', true, '-72mm', '-72mm', 'Axial cutoff Z coordinate'),
        p('sub_work_offset', 'string', false, '"G55"', '"G55"', 'Sub-spindle Op 2 work coordinate offset switched to after handoff (default G55)'),
        p('c_phase_sync', 'enum', false, 'auto', 'auto', 'C1↔C2 angular phase synchronization during handoff: auto (ON when Op 2 mills, OFF for pure back-turning), true, or false', ['auto', 'true', 'false']),
        p('seat_mode', 'enum', false, 'grip_len', 'shoulder_seat', 'Sub-spindle seating policy: grip_len (rapid to W depth) or shoulder_seat (torque-skip / shoulder-seated advance)', ['grip_len', 'shoulder_seat']),
        p('speed', 'm/min | rpm', true, '120 m/min', '120 m/min', 'Cutoff cutting speed or RPM'),
        p('feed', 'mm/rev', true, '0.08 mm/rev', '0.08 mm/rev', 'Cutoff feed per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },

    // --- SHARED CORE HOLEMAKING OPERATIONS (flavor-adaptive) ---
    {
      name: 'drill',
      flavor: 'core',
      category: 'holemaking',
      summary: 'Peck or continuous drilling with twist drill or indexable U-drill (axial in lathe, XY points in mill)',
      params: [
        p('tool', 'tool', true, 'drill_5', 'drill_5', 'Twist drill or indexable U-drill (u_drill / indexable_drill)'),
        p('at', 'point[]', false, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Hole XY locations (mill_3axis)'),
        p('z_top', 'mm', false, '0mm', '0mm', 'Starting surface Z plane (mill_3axis)'),
        p('depth', 'mm', true, '18mm', '18mm', 'Total drill depth'),
        p('depth_ref', 'enum', false, 'full_dia', 'full_dia', 'Drill depth reference: full_dia (adds conical point height for twist drills; flat 0mm for u_drill) or tip (exact tip depth)', ['full_dia', 'tip']),
        p('max_drill_tip_z', 'mm', false, '-22.0mm', '-22.0mm', 'Optional hard minimum Z floor enforced on the drill point tip (including cone height)'),
        p('peck', 'mm', false, '5mm', '5mm', 'Peck depth for G83 chip-breaking (omit for indexable u_drill — use continuous feed + through_spindle coolant)'),
        p('speed', 'rpm', true, '4000 rpm', '4000 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min | mm/rev', true, '400 mm/min', '400 mm/min', 'Feed rate (mm/min on mill, mm/rev on lathe)'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
      lathe_params: [
        p('tool', 'tool', true, 'drill_14', 'drill_14', 'Centerline twist drill or indexable U-drill (u_drill / indexable_drill)'),
        p('depth', 'mm', true, '45mm', '45mm', 'Total axial drill depth from Z0'),
        p('depth_ref', 'enum', false, 'full_dia', 'full_dia', 'Drill depth reference: full_dia (adds 118° point cone for twist drills; flat 0mm for u_drill) or tip (exact tip depth)', ['full_dia', 'tip']),
        p('peck', 'mm', false, '6mm', '6mm', 'Peck increment for chip clearing (omit for indexable u_drill — use continuous feed + through_spindle coolant)'),
        p('speed', 'rpm', true, '1100 rpm', '1100 rpm', 'Fixed spindle RPM'),
        p('feed', 'mm/rev', true, '0.16 mm/rev', '0.16 mm/rev', 'Feed rate per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'ream',
      flavor: 'core',
      category: 'holemaking',
      summary: 'Finish-ream pre-drilled precision hole to H7 tolerance',
      params: [
        p('tool', 'tool', true, 'reamer_8', 'reamer_8', 'Precision reamer tool'),
        p('at', 'point[]', false, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Hole XY locations (mill_3axis)'),
        p('z_top', 'mm', false, '0mm', '0mm', 'Surface Z elevation (mill_3axis)'),
        p('depth', 'mm', true, '16mm', '16mm', 'Reaming depth'),
        p('speed', 'rpm', true, '1200 rpm', '1200 rpm', 'Spindle speed (RPM)'),
        p('feed', 'mm/min | mm/rev', true, '220 mm/min', '220 mm/min', 'Reaming feed rate'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
      lathe_params: [
        p('tool', 'tool', true, 'reamer_14', 'reamer_14', 'Centerline reamer tool'),
        p('depth', 'mm', true, '30mm', '30mm', 'Axial reaming depth'),
        p('speed', 'rpm', true, '600 rpm', '600 rpm', 'Fixed spindle RPM'),
        p('feed', 'mm/rev', true, '0.20 mm/rev', '0.20 mm/rev', 'Feed per revolution'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
    {
      name: 'tap',
      flavor: 'core',
      category: 'holemaking',
      summary: 'Synchronized rigid tapping (validates pilot drill diameter and blind clearance)',
      params: [
        p('tool', 'tool', true, 'tap_m6', 'tap_m6', 'Rigid tap tool'),
        p('at', 'point[]', false, '[(0mm, 0mm)]', '[(0mm, 0mm)]', 'Hole XY locations (mill_3axis)'),
        p('z_top', 'mm', false, '0mm', '0mm', 'Surface Z elevation (mill_3axis)'),
        p('depth', 'mm', true, '12mm', '12mm', 'Full thread depth'),
        p('speed', 'rpm', true, '800 rpm', '800 rpm', 'Fixed rigid tapping spindle RPM'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
      lathe_params: [
        p('tool', 'tool', true, 'tap_m10', 'tap_m10', 'Centerline rigid tap tool'),
        p('depth', 'mm', true, '20mm', '20mm', 'Axial thread depth'),
        p('speed', 'rpm', true, '450 rpm', '450 rpm', 'Fixed spindle RPM'),
        p('coolant', 'enum', false, 'flood', 'flood', 'Coolant delivery mode', COOLANT_CHOICES),
      ],
    },
  ],
};

export const NEW_TEMPLATES = {
  mill_3axis: `clearnc v1

program "New_VMC_Part" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

params {
  part_x        = 100mm
  part_y        = 70mm
  part_h        = 20mm
  stock_top_alw = 1.5mm
}

stock {
  form: block
  size: (106mm, 76mm, part_h + stock_top_alw + 4mm)
}

tools {
  tool face_50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 40mm, center_cutting: true }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 6mm
}

contour main_pocket {
  rect center: (0mm, 0mm), size: (60mm, 36mm), corner_rad: 6mm
}

setup "Op 1 - Top Side in Vise" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    4mm
    jaw_top_z: -(part_h + 1mm)
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top surface to Z0" {
    face_mill {
      tool:      face_50
      from_z:    stock_top_alw
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  // Try typing edge_break( or pocket( below to test Tab-Tab-Tab autofill!
  step "Break outer edge" {
    edge_break {
      tool:    chamfer_10
      contour: outer_profile
      side:    outside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}
`,

  mill_5axis: `clearnc v1

program "New_5Axis_Manifold" {
  flavor:   mill_5axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

machine {
  kinematics:           trunnion_ac
  a_limits:             -120deg..120deg
  b_limits:             -30deg..30deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 130mm
}

stock {
  form:            dovetail_block
  size:            (80mm, 64mm, 52mm)
  dovetail_height: 10mm
  dovetail_angle:  45deg
}

tools {
  tool em10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 24mm, reach: 42mm, shank_dia: 10mm, holder_dia: 36mm, holder_len: 44mm, gauge_len: 92mm, center_cutting: true }
  tool em8    { type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm,  holder_dia: 32mm, holder_len: 42mm, gauge_len: 88mm, center_cutting: true }
  tool drill8 { type: twist_drill,   dia: 8mm,  flute_len: 36mm, reach: 48mm, max_depth: 38mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm }
}

contour top_pocket {
  rect center: (0mm, 0mm), size: (46mm, 34mm), corner_rad: 6mm
}

contour side_port {
  circle center: (0mm, 0mm), rad: 10mm
}

setup "Op 1 - 5-Sided Indexed Block" (axis: +Z) {
  workholding {
    type:       dovetail_vise
    grip_z:     -42mm
    vise_top_z: -42mm
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }

  safety {
    retract_z:            30mm
    clearance_z:          2mm
    clearance_sphere_rad: 130mm
    cut_direction:        climb
  }

  step "Top Face Pocket (+Z)" {
    pocket {
      tool:      em10
      boundary:  top_pocket
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      entry:     helix
      speed:     9000 rpm
      feed:      1400 mm/min
      coolant:   flood
    }
  }

  step "Front Side Port (-Y, A=90°, C=0°)" {
    work_plane "Front Port (-Y)" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -32mm, -20mm)) {
      pocket {
        tool:      em8
        boundary:  side_port
        z_top:     0mm
        z_bottom:  -6mm
        step_down: 3mm
        entry:     helix
        speed:     10000 rpm
        feed:      1100 mm/min
        coolant:   flood
      }
      drill {
        tool:    drill8
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   18mm
        peck:    5mm
        speed:   4200 rpm
        feed:    420 mm/min
        coolant: flood
      }
    }
  }
}
`,

  mill_turn: `clearnc v1

program "New_Integrex_MillTurn" {
  flavor:   mill_turn
  units:    metric
  material: "4140" (220 HB)
  author:   engineer
}

machine {
  kinematics:           integrex_mill_turn_bc
  b_limits:             -30deg..210deg
  c_limits:             -360deg..360deg
  has_sub_spindle:      true
  clearance_sphere_rad: 150mm
}

stock {
  form:      round_bar
  dia:       52mm
  stick_out: 92mm
}

tools {
  tool od_rough  { type: od_turn,       insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,       insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool cutoff    { type: part_off,      width: 3.0mm, max_dia: 60mm }
  tool em10      { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 40mm, shank_dia: 10mm, holder_dia: 36mm, holder_len: 44mm, center_cutting: true }
  tool drill_6   { type: twist_drill,   dia: 6mm, flute_len: 32mm, reach: 44mm, max_depth: 36mm, shank_dia: 6mm, holder_dia: 32mm, holder_len: 42mm }
}

profile od_hub (side: od) {
  start dia 0mm,  z 0mm
  line  dia 34mm, z 0mm,   chamfer 1.0mm
  line  dia 34mm, z -28mm
  line  dia 48mm, z -28mm, fillet 1.5mm
  line  dia 48mm, z -70mm
}

contour radial_flat {
  rect center: (0mm, 0mm), size: (18mm, 24mm), corner_rad: 2mm
}

setup "Op 1 & 2 - INTEGREX Turning + B/C Milling" {
  workholding {
    main_chuck:     hard_3jaw
    grip_len:       25mm
    jaw_face_z:     -90mm
    sub_spindle:    true
    sub_jaw_face_z: 115mm
  }

  datum {
    work_offset: G54
  }

  safety {
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    retract_z:     25mm
    max_spindle:   2800 rpm
    jaw_margin:    3mm
    cut_direction: climb
  }

  step "Face & Turn OD Hub Profile" {
    face {
      tool:    od_rough
      from_z:  1.5mm
      to_z:    0mm
      doc:     0.75mm
      speed:   180 m/min
      feed:    0.22 mm/rev
      coolant: flood
    }
    turn_rough {
      tool:      od_rough
      profile:   od_hub
      doc:       2.0mm
      leave_dia: 0.5mm
      leave_z:   0.15mm
      speed:     180 m/min
      feed:      0.26 mm/rev
      coolant:   flood
    }
    turn_finish {
      tool:    od_finish
      profile: od_hub
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }

  step "B=90° Radial Wrench Flat & Cross-Hole (C=0°)" {
    work_plane "OD_Flat_C0" (tilt_b: 90deg, rotate_c: 0deg, origin: (24mm, 0mm, -48mm)) {
      pocket {
        tool:      em10
        boundary:  radial_flat
        z_top:     0mm
        z_bottom:  -3mm
        step_down: 1.5mm
        step_over: 55%
        speed:     4800 rpm
        feed:      780 mm/min
        coolant:   through_spindle
      }
      drill {
        tool:    drill_6
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   14mm
        peck:    4mm
        speed:   3600 rpm
        feed:    320 mm/min
        coolant: through_spindle
      }
    }
  }

  step "Sub-Spindle Sync Transfer & Part-Off" {
    part_transfer {
      sub_grip_len:  20mm
      sync_rpm:      600 rpm
      part_off_tool: cutoff
      at_z:          -70mm
      speed:         120 m/min
      feed:          0.08 mm/rev
      coolant:       flood
    }
  }
}
`,

  lathe: `clearnc v1

program "New_Lathe_Shaft" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   engineer
}

params {
  bar_dia    = 40mm
  part_len   = 65mm
  face_allow = 1.5mm
}

stock {
  form:      round_bar
  dia:       bar_dia
  stick_out: part_len + face_allow + 12mm
}

tools {
  tool od_rough  { type: od_turn,  insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,  insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 10mm }
  tool cutoff    { type: part_off, width: 3.0mm, max_dia: 50mm }
}

profile od_shaft (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm   chamfer 1.0mm
  line  dia 24mm, z -30mm
  line  dia 36mm, z -30mm fillet rad 1.5mm
  line  dia 36mm, z -part_len
}

setup "Op 1 - Main Turning" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -(part_len + 10mm)
  }

  datum {
    z_zero: finished_front_face
  }

  safety {
    safe_index:    (dia 160mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }

  step "Face raw bar end to Z0" {
    face {
      tool:    od_rough
      from_z:  face_allow
      to_z:    0mm
      doc:     1.0mm
      speed:   180 m/min
      feed:    0.22 mm/rev
      coolant: flood
    }
  }

  step "Rough & finish turn OD profile" {
    turn_rough {
      tool:      od_rough
      profile:   od_shaft
      doc:       2.0mm
      leave_dia: 0.5mm
      leave_z:   0.15mm
      speed:     180 m/min
      feed:      0.28 mm/rev
      coolant:   flood
    }

    turn_finish {
      tool:    od_finish
      profile: od_shaft
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }

  step "Part off shaft" {
    part_off {
      tool:            cutoff
      at_z:            -part_len
      to_dia:          dia 0mm
      back_chamfer:    0.5mm
      slow_feed_below: dia 18mm
      speed:           120 m/min
      feed:            0.10 mm/rev
      coolant:         flood
    }
  }
}
`,
};

export const FALLBACK_EXAMPLES = [
  {
    id: 'sensor_bracket_mill3',
    name: 'Sensor Bracket (3-Axis Mill)',
    flavor: 'mill_3axis',
    source: NEW_TEMPLATES.mill_3axis,
  },
  {
    id: 'manifold_5sided_mill5',
    name: '5-Sided Hydraulic Manifold (5-Axis Mill)',
    flavor: 'mill_5axis',
    source: NEW_TEMPLATES.mill_5axis,
  },
  {
    id: 'drive_shaft_lathe',
    name: 'Drive Shaft (Lathe)',
    flavor: 'lathe',
    source: NEW_TEMPLATES.lathe,
  },
  {
    id: 'drive_hub_integrex_i200st',
    name: 'Drive Hub (INTEGREX Mill-Turn)',
    flavor: 'mill_turn',
    source: NEW_TEMPLATES.mill_turn,
  },
];

/**
 * Normalize server /api/schema response and merge gracefully with fallback defaults
 * so UI always has rich descriptions, defaults, choices, and flavor-specific params.
 */
export function normalizeSchema(remote) {
  if (!remote || typeof remote !== 'object') {
    return FALLBACK_SCHEMA;
  }
  const fallbackOpMap = new Map(FALLBACK_SCHEMA.operations.map((o) => [o.name, o]));
  const rawOps = Array.isArray(remote.operations) ? remote.operations : [];
  const mergedOps = [];
  const seenKeys = new Set();
  const seenNames = new Set();

  for (const rop of rawOps) {
    if (!rop || !rop.name) continue;
    const flavor = rop.flavor || 'core';
    const key = `${rop.name}::${flavor}`;
    if (seenKeys.has(key)) continue;
    seenKeys.add(key);
    seenNames.add(rop.name);

    const fb = fallbackOpMap.get(rop.name);
    const fbParams = (flavor === 'lathe' && fb?.lathe_params) ? fb.lathe_params : (fb?.params || []);

    const normParams = (Array.isArray(rop.params) ? rop.params : []).map((rp) => {
      const fbParam = fbParams.find((fp) => fp.name === rp.name);
      const defVal = rp.default_value !== undefined && rp.default_value !== null && rp.default_value !== ''
        ? rp.default_value
        : (rp.placeholder || fbParam?.default_value || fbParam?.placeholder || '');
      const rawUnitType = rp.unit_type || rp.unit || fbParam?.unit_type || 'value';
      const unitType =
        (rp.name === 'contour' || rp.name === 'boundary') &&
        fbParam?.unit_type === 'contour | contour[]' &&
        (rawUnitType === 'contour' || rawUnitType === 'contour_ref')
          ? 'contour | contour[]'
          : rawUnitType;
      return {
        name: rp.name,
        unit_type: unitType,
        required: rp.required !== undefined ? Boolean(rp.required) : Boolean(fbParam?.required),
        default_value: defVal,
        placeholder: rp.placeholder || defVal || fbParam?.placeholder || '',
        description: rp.description || fbParam?.description || '',
        choices: Array.isArray(rp.choices) && rp.choices.length > 0 ? rp.choices : (fbParam?.choices || null),
      };
    });

    if (normParams.length > 0 && fbParams.length > 0) {
      const seenParamNames = new Set(normParams.map((np) => np.name));
      for (const fp of fbParams) {
        if (fp?.name && !seenParamNames.has(fp.name)) {
          normParams.push(fp);
          seenParamNames.add(fp.name);
        }
      }
    }

    mergedOps.push({
      name: rop.name,
      flavor,
      category: rop.category || fb?.category || 'operation',
      summary: rop.summary || rop.description || fb?.summary || '',
      params: normParams.length > 0 ? normParams : fbParams,
      lathe_params: flavor === 'core' ? (fb?.lathe_params || null) : null,
    });
  }

  for (const fb of FALLBACK_SCHEMA.operations) {
    if (!seenNames.has(fb.name)) {
      mergedOps.push(fb);
    }
  }

  const rawBlocks = Array.isArray(remote.blocks) && remote.blocks.length > 0
    ? remote.blocks.map((rb) => {
        const fb = FALLBACK_SCHEMA.blocks.find((b) => b.name === rb.name);
        if (!fb || !Array.isArray(fb.params) || fb.params.length === 0) return rb;
        const rParams = Array.isArray(rb.params) ? rb.params.slice() : [];
        const seenP = new Set(rParams.map((pr) => pr.name));
        for (const fp of fb.params) {
          if (!seenP.has(fp.name)) rParams.push(fp);
        }
        return { ...rb, params: rParams };
      })
    : FALLBACK_SCHEMA.blocks;

  // Normalize controllers map if provided by server
  const controllers = {};
  if (remote.controllers && typeof remote.controllers === 'object') {
    for (const [flv, list] of Object.entries(remote.controllers)) {
      if (Array.isArray(list) && list.length > 0) {
        controllers[flv] = list.map((c) => ({
          id: c.id,
          label: c.name || c.label || c.id,
          default: Boolean(c.default),
        }));
      }
    }
  }

  return {
    version: remote.spec_version || remote.version || FALLBACK_SCHEMA.version,
    engine_version: remote.engine_version || '0.10.0',
    flavors: Array.isArray(remote.flavors) && remote.flavors.length > 0 ? remote.flavors : FALLBACK_SCHEMA.flavors,
    units: Array.isArray(remote.units) && remote.units.length > 0 ? remote.units : FALLBACK_SCHEMA.units,
    controllers: Object.keys(controllers).length > 0 ? controllers : CONTROLLERS_BY_FLAVOR,
    machines: Array.isArray(remote.machines) ? remote.machines : [],
    transforms: Array.isArray(remote.transforms) ? remote.transforms : [],
    blocks: rawBlocks,
    operations: mergedOps,
  };
}

/**
 * Get the ordered operations relevant for a given program flavor ('lathe' | 'mill_3axis' | 'mill_5axis' | 'mill_turn' | null).
 */
export function getOperationsForFlavor(schema, flavor) {
  const ops = schema?.operations || FALLBACK_SCHEMA.operations;
  // Deduplicate by name preferring exact flavor match over 'core'
  const byName = new Map();
  for (const op of ops) {
    const f = op.flavor || 'core';
    const matches =
      !flavor ||
      f === flavor ||
      f === 'core' ||
      f === 'both' ||
      (flavor === 'mill_5axis' && f === 'mill_3axis') ||
      (flavor === 'mill_turn' && (f === 'lathe' || f === 'mill_3axis'));
    if (!matches) {
      continue;
    }
    const existing = byName.get(op.name);
    if (!existing || (flavor && f === flavor && existing.flavor !== flavor)) {
      // If core op has lathe_params override and active flavor is lathe, swap params cleanly
      if (flavor === 'lathe' && op.lathe_params && f === 'core') {
        byName.set(op.name, { ...op, params: op.lathe_params });
      } else {
        byName.set(op.name, op);
      }
    }
  }
  return Array.from(byName.values());
}

export function findOperationSchema(schema, opName, flavor) {
  const flavorOps = getOperationsForFlavor(schema, flavor);
  const exact = flavorOps.find((o) => o.name === opName);
  if (exact) return exact;
  const all = schema?.operations || FALLBACK_SCHEMA.operations;
  return all.find((o) => o.name === opName) || null;
}
