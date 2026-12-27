/**
 * ClearNC Full Structural Scope & Context Help Engine
 * Zero external dependencies. Comment- and string-aware structural scanner covering all
 * ClearNC v1 scopes (root, program, params, stock, tools, tool, contour, profile, setup,
 * workholding, datum, safety, step/macro/apply/for, every operation block, and every
 * constructor/function call).
 */

import {
  getOperationsForFlavor,
  findOperationSchema,
} from './clearnc-schema.js?v=0.29.50';

const STRUCT_BLOCKS = new Set([
  'program', 'machine', 'params', 'stock', 'tools', 'tool',
  'contour', 'profile', 'macro', 'setup',
  'workholding', 'datum', 'safety', 'defaults', 'step', 'work_plane',
  'apply', 'for', 'repeat',
]);

const FEATURE_OPS_WITH_DATUM_TAG = new Set([
  'face_mill', 'level_rough', 'pocket', 'rest_pocket',
  'profile_outside', 'profile_inside', 'slot',
  'drill', 'ream', 'bore', 'tap',
  'turn_finish', 'bore_finish',
]);

const NUMERIC_UNIT_TYPES = new Set([
  'mm', 'dia', 'rad', 'deg', 'rpm', '%',
  'mm/min', 'mm/rev', 'mm/tooth', 'm/min',
  'm/min | rpm', '% | mm', 'mm/min | mm/rev', 'int',
]);

/* ===== STRUCTURAL FIELD & VALUE REGISTRIES ===== */

const PROGRAM_FIELDS = [
  { name: 'flavor', defaultVal: 'mill_3axis', required: true, desc: 'Machine flavor (mill_3axis or lathe)', triggerValues: true },
  { name: 'units', defaultVal: 'mm', required: true, desc: 'Dimensional units (mm)', triggerValues: true },
  { name: 'material', defaultVal: '"6061-T6" (95 HB)', required: true, desc: 'Workpiece alloy & hardness specification', triggerValues: true },
  { name: 'author', defaultVal: 'auto_cam', required: false, desc: 'Program author (auto_cam, engineer, operator)', triggerValues: true },
  { name: 'tool_order', defaultVal: 'batched', required: false, desc: 'Tool-change ordering policy: batched (dependency-safe tool batching, default) or strict (exact written step order)', triggerValues: true },
  { name: 'part_number', defaultVal: '"PN-001"', required: false, desc: 'Drawing / part number identifier' },
  { name: 'revision', defaultVal: '"A"', required: false, desc: 'Part drawing revision' },
];

const MATERIAL_PRESETS = [
  { alloy: '6061-T6', hardness: '95 HB', desc: 'Aluminum 6061-T6 (95 HB) — general CNC alloy' },
  { alloy: '7075-T6', hardness: '150 HB', desc: 'Aluminum 7075-T6 (150 HB) — high-strength aerospace alloy' },
  { alloy: 'EN8', hardness: '180 HB', desc: 'EN8 / 1045 Medium Carbon Steel (180 HB)' },
  { alloy: '304 Stainless', hardness: '200 HB', desc: '304 Austenitic Stainless Steel (200 HB)' },
  { alloy: 'Mild Steel', hardness: '140 HB', desc: 'Mild Steel / 1018 / MS (140 HB)' },
  { alloy: 'C360 Brass', hardness: '120 HB', desc: 'Free-Machining Brass C360 (120 HB)' },
  { alloy: 'POM / Delrin', hardness: '85 Shore D', desc: 'Acetal Copolymer / Delrin engineering plastic (85 Shore D)' },
  { alloy: 'Ti-6Al-4V', hardness: '36 HRC', desc: 'Grade 5 Titanium Alloy (36 HRC)' },
];

const HARDNESS_UNITS = [
  { name: 'HB', desc: 'Brinell hardness number (standard for aluminum & mild/medium steels)' },
  { name: 'HRC', desc: 'Rockwell C hardness (hardened alloy/tool steels & titanium)' },
  { name: 'HRB', desc: 'Rockwell B hardness (softer brass, aluminum & annealed steels)' },
  { name: 'HV', desc: 'Vickers pyramid hardness number' },
  { name: 'Shore D', desc: 'Durometer hardness for engineering plastics (Delrin/POM, Nylon, PEEK)' },
];

const HARDNESS_PRESETS = [
  { name: '95 HB', desc: 'Aluminum 6061-T6 typical hardness' },
  { name: '140 HB', desc: 'Mild Steel / 1018 typical hardness' },
  { name: '150 HB', desc: 'Aluminum 7075-T6 typical hardness' },
  { name: '180 HB', desc: 'EN8 / 1045 medium carbon steel typical hardness' },
  { name: '200 HB', desc: '304 Stainless Steel typical hardness' },
  { name: '280 HB', desc: 'Pre-hardened 4140 / P20 alloy steel' },
  { name: '36 HRC', desc: 'Ti-6Al-4V / hardened stainless typical hardness' },
  { name: '85 Shore D', desc: 'POM / Delrin engineering plastic hardness' },
];

const STOCK_FIELDS_MILL = [
  { name: 'form', defaultVal: 'block', required: true, desc: 'Raw stock shape (block, cylinder, tube, dovetail_block, near_net_shape)', triggerValues: true },
  { name: 'size', defaultVal: '(120mm, 80mm, 25mm)', required: false, desc: 'Block / dovetail_block dimensions (X, Y, Z)' },
  { name: 'dia', defaultVal: '80mm', required: false, desc: 'Solid cylinder outer diameter' },
  { name: 'od', defaultVal: '80mm', required: false, desc: 'Hollow tube outer diameter' },
  { name: 'id', defaultVal: '44mm', required: false, desc: 'Hollow tube inner bore diameter' },
  { name: 'height', defaultVal: '50mm', required: false, desc: 'Cylinder or tube axial height' },
  { name: 'length', defaultVal: '60mm', required: false, desc: 'Tube or cylinder axial length' },
  { name: 'axis', defaultVal: 'z', required: false, desc: 'Cylinder/tube primary axis (z, x, y)', triggerValues: true },
  { name: 'dovetail_height', defaultVal: '10mm', required: false, desc: 'Bottom dovetail grip stub height' },
  { name: 'dovetail_angle', defaultVal: '45deg', required: false, desc: 'Dovetail grip bevel angle' },
  { name: 'allowance', defaultVal: '2mm', required: false, desc: 'Near-net-shape stock allowance' },
  { name: 'z_top', defaultVal: '1.5mm', required: false, desc: 'Top stock allowance above finished Z0' },
  { name: 'allowance_z', defaultVal: '1.5mm', required: false, desc: 'Facing allowance on top face' },
  { name: 'from_program', defaultVal: '"Op1_Program"', required: false, desc: 'Inherit stock geometry from a prior program' },
  { name: 'orientation', defaultVal: 'top_up', required: false, desc: 'Initial stock orientation in fixture', triggerValues: true },
  { name: 'pre_machined', defaultVal: '[left, front]', required: false, desc: 'Workpiece faces already machined in a prior program (all, xy, or list: [left, right, front, rear, top, bottom]) — enables Setup-1 part_left/part_right/part_front/part_rear datums', triggerValues: true },
];

const MACHINE_FIELDS = [
  { name: 'kinematics', defaultVal: 'trunnion_ac', required: true, desc: 'Kinematics (trunnion_ac, trunnion_bc, head_table_bc, integrex_mill_turn_bc)', triggerValues: true },
  { name: 'a_limits', defaultVal: '-120deg..120deg', required: false, desc: 'A-axis tilt travel limits (min..max)' },
  { name: 'b_limits', defaultVal: '-30deg..210deg', required: false, desc: 'B-axis tilt travel limits (min..max)' },
  { name: 'c_limits', defaultVal: '-360deg..360deg', required: false, desc: 'C-axis rotary travel limits (min..max)' },
  { name: 'has_sub_spindle', defaultVal: 'true', required: false, desc: 'Enable opposing sub-spindle for automated part transfer (INTEGREX)', triggerValues: true },
  { name: 'clearance_sphere_rad', defaultVal: '150mm', required: false, desc: 'Safe rotary index clearance sphere radius' },
  { name: 'trunnion_dia', defaultVal: '200mm', required: false, desc: 'Rotary trunnion / chuck diameter' },
];

const STOCK_FIELDS_LATHE = [
  { name: 'form', defaultVal: 'round_bar', required: true, desc: 'Raw bar stock form (round_bar, hex_bar, tube)', triggerValues: true },
  { name: 'dia', defaultVal: 'dia 50mm', required: false, desc: 'Raw round bar outside diameter' },
  { name: 'across_flats', defaultVal: '32mm', required: false, desc: 'Hexagonal bar flat-to-flat width (AF) for form: hex_bar' },
  { name: 'across_corners', defaultVal: '36.95mm', required: false, desc: 'Optional hexagonal bar circumscribed diameter (AC) for form: hex_bar' },
  { name: 'length', defaultVal: '100mm', required: false, desc: 'Total stock length' },
  { name: 'stick_out', defaultVal: '85mm', required: true, desc: 'Length extending from chuck jaw face' },
  { name: 'pre_bore', defaultVal: 'dia 0mm', required: false, desc: 'Pre-existing tube inner bore diameter' },
  { name: 'from_program', defaultVal: '"Op1_Program"', required: false, desc: 'Inherit stock from a prior operation' },
  { name: 'orientation', defaultVal: 'spindle_axis', required: false, desc: 'Bar stock orientation', triggerValues: true },
];

const UDRILL_TYPE_DESC = 'Indexable insert U-drill — flat-bottom, continuous feed + through-coolant, no spot drill; supports slight eccentric boring on lathe';

const TOOL_TYPES_MILL = [
  { name: 'face_mill', desc: 'Indexable face mill for planar surfacing' },
  { name: 'flat_end_mill', desc: 'Square-shoulder flat end mill' },
  { name: 'ball_end_mill', desc: 'Ball-nose end mill for 3D surfacing' },
  { name: 'bull_end_mill', desc: 'Corner-radius bull-nose end mill' },
  { name: 'chamfer_mill', desc: '90-degree chamfer / edge-break mill' },
  { name: 'spot_drill', desc: 'Spotting drill / countersink cone' },
  { name: 'twist_drill', desc: 'Helical twist drill for holes' },
  { name: 'u_drill', desc: UDRILL_TYPE_DESC },
  { name: 'indexable_drill', desc: UDRILL_TYPE_DESC },
  { name: 'reamer', desc: 'Precision H7 finishing reamer' },
  { name: 'tap', desc: 'Rigid thread cutting tap' },
  { name: 'boring_bar', desc: 'Single-point fine boring head' },
  { name: 'touch_probe', desc: '3D ruby-tip spindle touch probe' },
];

const TOOL_TYPES_LATHE = [
  { name: 'od_turn', desc: 'External OD turning tool (CNMG/DNMG)' },
  { name: 'id_bore', desc: 'Internal boring bar' },
  { name: 'od_groove', desc: 'External grooving insert' },
  { name: 'id_groove', desc: 'Internal grooving bar' },
  { name: 'od_thread', desc: 'External 60-degree threading tool' },
  { name: 'id_thread', desc: 'Internal threading bar' },
  { name: 'part_off', desc: 'Parting / cutoff blade' },
  { name: 'center_drill', desc: 'Centerline spotting / center drill' },
  { name: 'twist_drill', desc: 'Centerline twist drill' },
  { name: 'u_drill', desc: UDRILL_TYPE_DESC },
  { name: 'indexable_drill', desc: UDRILL_TYPE_DESC },
  { name: 'reamer', desc: 'Centerline finishing reamer' },
  { name: 'tap', desc: 'Centerline rigid tap' },
  { name: 'touch_probe', desc: 'Turret 3D/Z touch probe — automatically bound by locate_datum in auto mode' },
];

function getToolFieldsForType(toolType, flavor) {
  const isLathe = flavor === 'lathe';
  const base = [
    { name: 'type', defaultVal: isLathe ? 'od_turn' : 'flat_end_mill', required: true, desc: 'Tool category / geometry type', triggerValues: true },
    { name: isLathe ? 'station' : 'pocket', defaultVal: '1', required: false, desc: isLathe ? 'Turret station number' : 'ATC magazine pocket number' },
    { name: 'referenced', defaultVal: 'false', required: false, desc: 'Set false if tool offset is not yet taught on machine (auto-generates a one-time Tool Setup G-code program)', triggerValues: true },
  ];

  if (toolType === 'u_drill' || toolType === 'indexable_drill') {
    return [
      ...base,
      { name: 'dia', defaultVal: '20mm', required: true, desc: 'Indexable U-drill cutting diameter (e.g. 16mm, 20mm, 25mm, 32mm)' },
      { name: 'flutes', defaultVal: '2', required: false, desc: 'Number of indexable carbide inserts (2: inner + peripheral)' },
      { name: 'flute_len', defaultVal: '60mm', required: false, desc: 'Fluted drilling depth capacity (3×D–4×D, max 5×D)' },
      { name: 'reach', defaultVal: '72mm', required: false, desc: 'Total overhang / usable stickout below flange or holder' },
      { name: 'max_depth', defaultVal: '60mm', required: false, desc: 'Maximum axial drilling depth (typically 3×D–5×D)' },
      { name: 'shank_dia', defaultVal: '25mm', required: false, desc: 'Cylindrical / Weldon flanged shank diameter' },
      ...(isLathe
        ? [
            { name: 'max_reach', defaultVal: '72mm', required: false, desc: 'Maximum axial reach for lathe drilling or eccentric boring' },
            { name: 'nose_rad', defaultVal: '0.4mm', required: false, desc: 'Peripheral carbide insert corner nose radius (for eccentric boring)' },
          ]
        : [
            { name: 'holder_dia', defaultVal: '48mm', required: false, desc: 'Flange collar / tool holder outer diameter' },
            { name: 'holder_len', defaultVal: '50mm', required: false, desc: 'Tool holder body length above shank' },
            { name: 'gauge_len', defaultVal: '125mm', required: false, desc: 'Spindle gauge line to flat 180° nose tip length' },
          ]),
      { name: 'material', defaultVal: 'indexable', required: false, desc: 'Tool substrate (indexable carbide inserts)', triggerValues: true },
      { name: 'coolant_type', defaultVal: 'tsc', required: false, desc: 'Coolant delivery capability (tsc through-spindle recommended for U-drills)', triggerValues: true },
    ];
  }

  if (toolType === 'od_thread' || toolType === 'id_thread') {
    return [
      ...base,
      { name: 'form', defaultVal: '"ISO_60"', required: false, desc: 'Threading insert profile standard ("ISO_60", "UN_60", "BSW_55", "ACME_29", "TR_30")', triggerValues: true },
      { name: 'pitch_range', defaultVal: '1.0mm..3.0mm', required: false, desc: 'Supported thread pitch range min..max (validated against thread spec)', triggerValues: true },
      { name: 'tip_offset', defaultVal: toolType === 'id_thread' ? '4.0mm' : '3.0mm', required: false, desc: 'Non-cutting nose distance ahead of cutting tip toward -Z (for shoulder, blind-bore & chuck clearance)' },
      ...(toolType === 'id_thread'
        ? [
            { name: 'min_bore', defaultVal: '16mm', required: false, desc: 'Minimum pre-bored diameter required for internal threading bar' },
            { name: 'max_reach', defaultVal: '50mm', required: false, desc: 'Maximum internal threading bar axial reach' },
          ]
        : []),
      { name: 'hand', defaultVal: 'right', required: false, desc: 'Cutting hand (right, left, neutral)', triggerValues: true },
      { name: 'nose_rad', defaultVal: '0.2mm', required: false, desc: 'Threading insert root nose radius' },
      { name: 'mounting', defaultVal: 'inverted', required: false, desc: 'Turret holder mounting orientation (inverted, upright)', triggerValues: true },
      { name: 'material', defaultVal: 'carbide', required: false, desc: 'Tool substrate material', triggerValues: true },
    ];
  }

  if (toolType === 'od_turn' || toolType === 'id_bore') {
    return [
      ...base,
      { name: 'insert', defaultVal: toolType === 'id_bore' ? '"DCMT11T304"' : '"CNMG120408"', required: false, desc: 'ISO 1832 turning/boring insert designation' },
      { name: 'hand', defaultVal: 'right', required: false, desc: 'Cutting hand (right, left, neutral)', triggerValues: true },
      { name: 'nose_rad', defaultVal: '0.4mm', required: false, desc: 'Insert corner nose radius' },
      { name: 'approach', defaultVal: '95deg', required: false, desc: 'Holder cutting-edge approach angle Kr' },
      ...(toolType === 'id_bore'
        ? [
            { name: 'min_bore', defaultVal: '14mm', required: false, desc: 'Minimum pre-existing bore diameter for boring bar' },
            { name: 'max_reach', defaultVal: '50mm', required: false, desc: 'Maximum axial boring reach' },
          ]
        : []),
      { name: 'tip_direction', defaultVal: toolType === 'id_bore' ? '2' : '3', required: false, desc: 'ISO imaginary tool-tip quadrant 1–8 (3=RH OD, 2=RH ID)', triggerValues: true },
      { name: 'nose_comp', defaultVal: 'true', required: false, desc: 'Enable G40 imaginary-tip nose radius compensation', triggerValues: true },
      { name: 'comp_mode', defaultVal: 'toolpath', required: false, desc: 'Nose radius compensation mode (toolpath, wear, controller)', triggerValues: true },
      { name: 'mounting', defaultVal: 'inverted', required: false, desc: 'Turret holder mounting orientation (inverted, upright)', triggerValues: true },
      { name: 'material', defaultVal: 'carbide', required: false, desc: 'Tool substrate material', triggerValues: true },
    ];
  }

  if (toolType === 'od_groove' || toolType === 'id_groove' || toolType === 'part_off') {
    return [
      ...base,
      { name: 'width', defaultVal: '3.0mm', required: true, desc: 'Groove or part-off insert blade width' },
      ...(toolType === 'part_off'
        ? [{ name: 'max_dia', defaultVal: '50mm', required: false, desc: 'Maximum bar diameter capacity for part-off blade' }]
        : [{ name: 'max_depth', defaultVal: '10mm', required: false, desc: 'Maximum radial grooving depth' }]),
      ...(toolType === 'id_groove'
        ? [
            { name: 'min_bore', defaultVal: '16mm', required: false, desc: 'Minimum pre-bored diameter required for internal grooving bar' },
            { name: 'max_reach', defaultVal: '45mm', required: false, desc: 'Maximum internal grooving bar axial reach' },
          ]
        : []),
      { name: 'ref_edge', defaultVal: 'front_edge', required: false, desc: 'Touch-off reference edge of blade (front_edge, back_edge, center)', triggerValues: true },
      { name: 'hand', defaultVal: 'right', required: false, desc: 'Cutting hand (right, left, neutral)', triggerValues: true },
      { name: 'nose_rad', defaultVal: '0.2mm', required: false, desc: 'Corner radius on grooving insert' },
      { name: 'material', defaultVal: 'carbide', required: false, desc: 'Tool substrate material', triggerValues: true },
    ];
  }

  if (toolType === 'touch_probe') {
    return [
      ...base,
      { name: 'stylus_dia', defaultVal: '6mm', required: false, desc: 'Ruby stylus ball tip diameter (mm; fallback/alias: dia)' },
      { name: 'stylus_len', defaultVal: '50mm', required: false, desc: 'Stylus length / usable reach below probe body (mm; alias: reach)' },
      { name: 'probe_protocol', defaultVal: '"auto"', required: false, desc: 'Probe macro protocol family ("auto", "renishaw", "mitsubishi", "fanuc", "haas", "heidenhain", "siemens")', triggerValues: true },
      { name: 'approach_feed', defaultVal: '1500 mm/min', required: false, desc: 'Protected positioning approach feed rate (mm/min)' },
      { name: 'measure_feed', defaultVal: '150 mm/min', required: false, desc: 'Slow measurement probing touch feed rate (mm/min)' },
      { name: 'overtravel', defaultVal: '3mm', required: false, desc: 'Maximum safe stylus overtravel distance (mm)' },
      { name: 'dia', defaultVal: '6mm', required: false, desc: 'Ruby stylus ball tip diameter (alias for stylus_dia)' },
      { name: 'reach', defaultVal: '50mm', required: false, desc: 'Stylus reach below probe body (alias for stylus_len)' },
      ...(!isLathe ? [{ name: 'holder_dia', defaultVal: '52mm', required: false, desc: 'Probe receiver body / holder outer diameter (collision check)' }] : []),
    ];
  }

  if (isLathe) {
    return [
      ...base,
      { name: 'insert', defaultVal: '"CNMG120408"', required: false, desc: 'ISO 1832 turning insert designation' },
      { name: 'form', defaultVal: '"ISO_60"', required: false, desc: 'Threading insert profile standard (od_thread / id_thread)', triggerValues: true },
      { name: 'pitch_range', defaultVal: '1.0mm..3.0mm', required: false, desc: 'Supported thread pitch range min..max (od_thread / id_thread)', triggerValues: true },
      { name: 'tip_offset', defaultVal: '3.0mm', required: false, desc: 'Non-cutting insert nose distance ahead of threading tip toward -Z' },
      { name: 'nose_rad', defaultVal: '0.4mm', required: false, desc: 'Insert corner nose radius' },
      { name: 'approach', defaultVal: '95deg', required: false, desc: 'Holder cutting-edge approach angle Kr' },
      { name: 'width', defaultVal: '3.0mm', required: false, desc: 'Groove or part-off blade width' },
      { name: 'max_depth', defaultVal: '10mm', required: false, desc: 'Maximum radial groove or drill depth' },
      { name: 'max_dia', defaultVal: '50mm', required: false, desc: 'Maximum bar diameter for part-off blade' },
      { name: 'min_bore', defaultVal: '14mm', required: false, desc: 'Minimum bore diameter for internal bars' },
      { name: 'max_reach', defaultVal: '50mm', required: false, desc: 'Maximum axial reach for internal bars' },
      { name: 'hand', defaultVal: 'right', required: false, desc: 'Cutting hand (right, left, neutral)', triggerValues: true },
      { name: 'tip_direction', defaultVal: '3', required: false, desc: 'ISO imaginary tool-tip quadrant 1–8', triggerValues: true },
      { name: 'nose_comp', defaultVal: 'true', required: false, desc: 'Enable G40 imaginary-tip nose radius compensation', triggerValues: true },
      { name: 'ref_edge', defaultVal: 'front_edge', required: false, desc: 'Touch-off reference edge (front_edge, back_edge, center)', triggerValues: true },
      { name: 'comp_mode', defaultVal: 'toolpath', required: false, desc: 'Compensation mode (toolpath, wear, controller)', triggerValues: true },
      { name: 'dia', defaultVal: '12mm', required: false, desc: 'Shank / drill diameter' },
      { name: 'reach', defaultVal: '45mm', required: false, desc: 'Usable overhang / boring reach' },
      { name: 'material', defaultVal: 'carbide', required: false, desc: 'Tool substrate material', triggerValues: true },
    ];
  }

  if (toolType === 'twist_drill' || toolType === 'spot_drill' || toolType === 'tap' || toolType === 'reamer') {
    return [
      ...base,
      { name: 'dia', defaultVal: '8mm', required: true, desc: 'Tool cutting diameter' },
      { name: 'flute_len', defaultVal: '36mm', required: false, desc: 'Fluted cutting length' },
      { name: 'reach', defaultVal: '48mm', required: false, desc: 'Total stickout below holder' },
      { name: 'angle', defaultVal: toolType === 'spot_drill' ? '90deg' : '118deg', required: false, desc: 'Drill point angle (90deg / 118deg / 135deg / 140deg)' },
      ...(toolType === 'tap' ? [{ name: 'pitch', defaultVal: '1.25mm', required: true, desc: 'Thread pitch for rigid tapping' }] : []),
      { name: 'material', defaultVal: 'carbide', required: false, desc: 'Tool substrate material (hss, hss_oxide, hss_co, carbide, coated_carbide, indexable)', triggerValues: true },
      { name: 'coolant_type', defaultVal: 'external', required: false, desc: 'Coolant delivery capability (external, tsc, mql, air, dry)', triggerValues: true },
    ];
  }

  return [
    ...base,
    { name: 'dia', defaultVal: '12mm', required: true, desc: 'Cutter outside diameter' },
    { name: 'flutes', defaultVal: '3', required: false, desc: 'Number of cutting flutes' },
    { name: 'flute_len', defaultVal: '28mm', required: false, desc: 'Flute cutting length (LOC)' },
    { name: 'reach', defaultVal: '40mm', required: false, desc: 'Total protrusion below collet/holder' },
    { name: 'shank_dia', defaultVal: '12mm', required: false, desc: 'Tool shank diameter above flutes' },
    { name: 'holder_dia', defaultVal: '40mm', required: false, desc: 'Collet / tool holder outer diameter (5-axis collision check)' },
    { name: 'holder_len', defaultVal: '50mm', required: false, desc: 'Tool holder body length above shank' },
    { name: 'gauge_len', defaultVal: '110mm', required: false, desc: 'Spindle gauge line to tool tip length' },
    { name: 'center_cutting', defaultVal: 'true', required: false, desc: 'Whether end mill supports plunge/helix entry', triggerValues: true },
    { name: 'corner_rad', defaultVal: '0mm', required: false, desc: 'Corner radius (bull/ball end mill)' },
    { name: 'angle', defaultVal: '90deg', required: false, desc: 'Included angle (chamfer mill)' },
    { name: 'max_step_over', defaultVal: '75%', required: false, desc: 'Maximum radial engagement (% of cutter diameter)' },
    { name: 'material', defaultVal: 'carbide', required: false, desc: 'Tool substrate material (hss, hss_oxide, hss_co, carbide, coated_carbide, indexable)', triggerValues: true },
    { name: 'coolant_type', defaultVal: 'external', required: false, desc: 'Coolant delivery capability (external, tsc, mql, air, dry)', triggerValues: true },
  ];
}

const WORKHOLDING_FIELDS_MILL = [
  { name: 'type', defaultVal: 'vise', required: true, desc: 'Workholding fixture type (vise, strap_clamps, toe_clamps, dowel_subplate, soft_jaws)', triggerValues: true },
  { name: 'jaw_top_z', defaultVal: '-12mm', required: false, desc: 'Z height of vise jaw top surface (collision boundary)' },
  { name: 'parallels_top_z', defaultVal: '-20mm', required: false, desc: 'Default top Z seating plane for under-part parallels and risers' },
  { name: 'parallels_height', defaultVal: '20mm', required: false, desc: 'Height of ground steel parallels supporting workpiece' },
  { name: 'risers', defaultVal: '[riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)]', required: false, desc: 'Under-part risers, center bases, or inset subplates supporting the workpiece from below (visualized in 3D & checked for clamp-over-air CNC-M23 and cantilever overhang chatter CNC-M24)' },
  { name: 'parallels', defaultVal: '[parallel(name: "par_bar", center: (0mm, 35mm), size: (120mm, 12mm), z_top: -20mm, height: 25mm, mirror: [y])]', required: false, desc: 'Ground steel parallels or under-part support bars beneath the workpiece (visualized in 3D & checked for through-cut clearance and plate support)' },
  { name: 'stages', defaultVal: '[stage(name: "2A", keep_out: [clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)], risers: [support(name: "wing_jack", center: (-180mm, 0mm), size: (40mm, 40mm), z_top: -20mm, height: 25mm)])]', required: false, desc: 'Multi-stage clamping configurations with optional per-stage temporary risers, parallels, or screw jacks' },
  { name: 'vise_stop_x', defaultVal: '-50mm', required: false, desc: 'X position of reusable vise work stop' },
  { name: 'from_setup', defaultVal: '1', required: false, desc: 'Prior setup index (1-based) to carry finished part geometry from' },
  { name: 'flip', defaultVal: '"flip_front_to_back"', required: false, desc: 'Plain-English 6-sided workpiece move from previous setup (e.g. flip_front_to_back, flip_left_to_right, stand_right_up, turn_90_cw)', triggerValues: true },
  { name: 'pocket_shape', defaultVal: 'outer_profile', required: false, desc: 'Op 1 contour milled into custom soft jaws', triggerValues: true },
  { name: 'pocket_depth', defaultVal: '5mm', required: false, desc: 'Stepped pocket grip depth in soft jaws' },
  { name: 'keep_out', defaultVal: '[clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)]', required: false, desc: 'List of strap clamps / fixture keep-out zones' },
  { name: 'toe_clamps', defaultVal: '[clamp(name: "left_toe", at: (-58mm, 0mm), size: (14mm, 24mm), height: 12mm)]', required: false, desc: 'Low-profile end toe clamps leaving sidewalls open' },
  { name: 'pins', defaultVal: '[pin(name: "pin_a", at: (-30mm, 0mm), dia: 8mm, height: 14mm)]', required: false, desc: 'Ground cylindrical dowel locating pins on subplate' },
  { name: 'only_stage', defaultVal: '"Stage 1A"', required: false, desc: 'Compile ONLY this single workholding stage (name or 1-based index)' },
  { name: 'resume_from_stage', defaultVal: '"Stage 1B"', required: false, desc: 'Skip earlier stages and resume directly from this workholding stage' },
  { name: 'subplate_size', defaultVal: '(180mm, 120mm, 16mm)', required: false, desc: 'Machined grid fixture subplate dimensions' },
];

const WORKHOLDING_FIELDS_LATHE = [
  { name: 'chuck', defaultVal: 'hard_3jaw', required: true, desc: 'Spindle workholding chuck or collet type', triggerValues: true },
  { name: 'grip_len', defaultVal: '25mm', required: true, desc: 'Axial length of bar gripped inside jaws' },
  { name: 'jaw_face_z', defaultVal: '-85mm', required: false, desc: 'Z coordinate of chuck jaw front face (collision limit)' },
  { name: 'from_setup', defaultVal: '1', required: false, desc: 'Prior setup index (1-based) to continue from' },
  { name: 'workpiece', defaultVal: 'remaining_stock', required: false, desc: 'Workpiece carried from prior setup (parted, remaining_stock, stock)', triggerValues: true },
  { name: 'pause', defaultVal: 'm00', required: false, desc: 'Inter-setup stop for remaining_stock chains (m00 = stop, m01 = optional stop, none = continuous run)', triggerValues: true },
  { name: 'tailstock', defaultVal: 'false', required: false, desc: 'Whether live tailstock center is engaged', triggerValues: true },
];

const DATUM_FIELDS = [
  { name: 'work_offset', defaultVal: '"G54"', required: true, desc: 'CNC work coordinate offset register (G54..G59)', triggerValues: true },
  { name: 'corner', defaultVal: 'front_left', required: false, desc: 'Corner G54/G55 datum shorthand on mill_3axis block stock (front_left, rear_left, front_right, rear_right)', triggerValues: true },
  { name: 'x_zero', defaultVal: 'stock_center', required: false, desc: 'X0 physical origin reference (stock_center, stock_left, stock_right, part_left, part_right, datum_bore)', triggerValues: true },
  { name: 'y_zero', defaultVal: 'stock_center', required: false, desc: 'Y0 physical origin reference (stock_center, stock_front, stock_rear, part_front, part_rear, datum_bore)', triggerValues: true },
  { name: 'z_zero', defaultVal: 'finished_front_face', required: false, desc: 'Z0 height origin reference', triggerValues: true },
  { name: 'pre_machined', defaultVal: '[left, front]', required: false, desc: 'Setup-local pre-machined faces override (all, xy, or [left, right, front, rear, top, bottom])', triggerValues: true },
  { name: 'pickup', defaultVal: 'edge_finder', required: false, desc: 'Datum pickup mode (edge_finder, probe, rough_visual)', triggerValues: true },
  { name: 'visual_margin', defaultVal: '3.0mm', required: false, desc: 'Rough-visual corner pickup uncertainty margin (mm)' },
  { name: 'z_shift', defaultVal: 'auto', required: false, desc: 'Lathe remaining_stock work-shift mode (auto = cumulative G52/TRANS, manual = suppress)', triggerValues: true },
  { name: 'xy_from_datum', defaultVal: '"D_CENTER_BORE"', required: false, desc: 'Inherit XY datum from an earlier setup datum_tag', triggerValues: true },
  { name: 'z_from_datum', defaultVal: '"D_TOP_FACE"', required: false, desc: 'Inherit Z datum from an earlier setup datum_tag', triggerValues: true },
  { name: 'note', defaultVal: '"Origin at part center, Z0 at finished top face"', required: false, desc: 'Setup sheet datum note for operator' },
];

const SAFETY_FIELDS_MILL = [
  { name: 'retract_z', defaultVal: '25mm', required: true, desc: 'Safe rapid retract height above clamps and part' },
  { name: 'safe_z', defaultVal: '50mm', required: false, desc: 'Clearance Z plane for tool changes and rapid transit' },
  { name: 'clearance_z', defaultVal: '5mm', required: false, desc: 'Local plunge approach clearance above Z top' },
  { name: 'max_rpm', defaultVal: '12000 rpm', required: false, desc: 'Maximum allowed spindle RPM clamp' },
  { name: 'max_feed', defaultVal: '4000 mm/min', required: false, desc: 'Maximum allowed cutting feed rate' },
  { name: 'cut_direction', defaultVal: 'climb', required: false, desc: 'Default milling engagement direction (climb or conventional)', triggerValues: true },
  { name: 'optional_stop', defaultVal: 'false', required: false, desc: 'Emit M01 optional stop at safe Z home before each tool change (mill_3axis)', triggerValues: true },
  { name: 'tool_order', defaultVal: 'batched', required: false, desc: 'Tool-change ordering policy: batched (dependency-safe tool batching, default) or strict (exact written step order)', triggerValues: true },
  { name: 'datum_pickup', defaultVal: 'auto', required: false, desc: 'Program-level multi-setup datum pickup strategy: auto (uses declared touch_probe if present, else guided_macro), guided_macro, manual (M00 checklist), or probe', triggerValues: true },
  { name: 'max_drill_tip_z', defaultVal: '-22.0mm', required: false, desc: 'Hard minimum Z floor enforced on drill point tips (including cone height)' },
  { name: 'check_collisions', defaultVal: 'true', required: false, desc: 'Enable fixture/jaw collision checking', triggerValues: true },
];

const SAFETY_FIELDS_LATHE = [
  { name: 'max_rpm', defaultVal: '3500 rpm', required: true, desc: 'G50 constant surface speed RPM ceiling' },
  { name: 'max_spindle', defaultVal: '3500 rpm', required: false, desc: 'Maximum spindle RPM clamp (G50)' },
  { name: 'safe_index', defaultVal: '(dia 180mm, z 50mm)', required: false, desc: 'Safe turret tool-index position (dia, z)' },
  { name: 'clearance_x', defaultVal: 'dia 56mm', required: false, desc: 'Safe radial rapid clearance diameter' },
  { name: 'clearance_z', defaultVal: '5mm', required: false, desc: 'Safe axial clearance in front of Z0 face' },
  { name: 'retract_x', defaultVal: 'dia 120mm', required: false, desc: 'Safe turret index X diameter' },
  { name: 'retract_z', defaultVal: '80mm', required: false, desc: 'Safe turret index Z position' },
  { name: 'tool_order', defaultVal: 'batched', required: false, desc: 'Tool-change ordering policy: batched (dependency-safe tool batching, default) or strict (exact written step order)', triggerValues: true },
  { name: 'datum_pickup', defaultVal: 'auto', required: false, desc: 'Program-level datum pickup strategy: auto (uses declared touch_probe if present, else guided_macro), guided_macro, manual (M00 checklist), or probe', triggerValues: true },
  { name: 'check_collisions', defaultVal: 'true', required: false, desc: 'Enable chuck jaw collision checking', triggerValues: true },
];

const DEFAULTS_FIELDS_MILL = [
  { name: 'coolant', defaultVal: 'flood', required: false, desc: 'Default coolant delivery mode (flood, through_spindle, mist, air, off)', triggerValues: true },
  { name: 'tool', defaultVal: 'rough_12', required: false, desc: 'Default cutting tool inherited by operations that omit tool', triggerValues: true },
  { name: 'speed', defaultVal: '8000 rpm', required: false, desc: 'Default spindle speed (RPM or m/min)' },
  { name: 'feed', defaultVal: '1800 mm/min', required: false, desc: 'Default cutting feed rate (mm/min or mm/tooth)' },
  { name: 'plunge_feed', defaultVal: '400 mm/min', required: false, desc: 'Default axial plunge/ramp feed rate' },
  { name: 'step_down', defaultVal: '3.0mm', required: false, desc: 'Default axial step-down per Z pass' },
  { name: 'step_over', defaultVal: '45%', required: false, desc: 'Default radial step-over (% of tool diameter or mm)' },
  { name: 'strategy', defaultVal: 'auto', required: false, desc: 'Default clearing/facing strategy (auto, concentric, conventional, trochoidal, adaptive, hem)', triggerValues: true },
  { name: 'comp_mode', defaultVal: 'cam', required: false, desc: 'Default cutter radius compensation mode (cam, wear, controller)', triggerValues: true },
  { name: 'entry', defaultVal: 'helix(dia: 10mm, ramp: 3deg)', required: false, desc: 'Default Z entry strategy (helix, ramp, plunge)', triggerValues: true },
  { name: 'lead_in', defaultVal: 'arc(rad: 4mm)', required: false, desc: 'Default tangential lead-in move', triggerValues: true },
  { name: 'lead_out', defaultVal: 'arc(rad: 4mm)', required: false, desc: 'Default tangential lead-out move', triggerValues: true },
  { name: 'leave_wall', defaultVal: '0.25mm', required: false, desc: 'Default radial wall finishing stock allowance' },
  { name: 'leave_floor', defaultVal: '0.15mm', required: false, desc: 'Default axial floor finishing stock allowance' },
  { name: 'chip_thinning', defaultVal: 'true', required: false, desc: 'Default radial chip-thinning (RCT) feed compensation', triggerValues: true },
  { name: 'micro_lift', defaultVal: '0.2mm', required: false, desc: 'Default open-air adaptive/trochoidal return chord Z micro-lift' },
  { name: 'peck', defaultVal: '3.0mm', required: false, desc: 'Default peck drilling depth increment' },
];

const DEFAULTS_FIELDS_LATHE = [
  { name: 'coolant', defaultVal: 'flood', required: false, desc: 'Default coolant delivery mode (flood, through_spindle, mist, air, off)', triggerValues: true },
  { name: 'tool', defaultVal: 'od_rough', required: false, desc: 'Default turning tool inherited by operations that omit tool', triggerValues: true },
  { name: 'speed', defaultVal: '180 m/min', required: false, desc: 'Default cutting surface speed (m/min) or RPM' },
  { name: 'feed', defaultVal: '0.22 mm/rev', required: false, desc: 'Default feed rate per spindle revolution' },
  { name: 'doc', defaultVal: '2.0mm', required: false, desc: 'Default radial/axial depth of cut per roughing pass' },
  { name: 'leave_dia', defaultVal: '0.5mm', required: false, desc: 'Default diametral stock left for finishing' },
  { name: 'leave_z', defaultVal: '0.15mm', required: false, desc: 'Default axial shoulder stock left for finishing' },
  { name: 'comp_mode', defaultVal: 'cam', required: false, desc: 'Default nose radius compensation mode (cam, controller)', triggerValues: true },
  { name: 'peck', defaultVal: '3.0mm', required: false, desc: 'Default radial/axial chip-breaking peck depth' },
];

/* ===== UNIVERSAL CONSTRUCTOR / CALL PARAMETER SCHEMAS ===== */

const CALL_SCHEMAS = {
  // Universal locate_datum XY locators
  bore: {
    desc: 'Probe or indicate an internal circular bore center',
    params: [
      { name: 'datum', defaultVal: '"D_CENTER_BORE"', required: true, desc: 'Published datum_tag of the bore', sym: 'datumTag' },
      { name: 'dia', defaultVal: '32mm', required: true, desc: 'Nominal bore diameter' },
      { name: 'tol', defaultVal: '0.05mm', required: false, desc: 'Diameter tolerance check (±)' },
    ],
  },
  boss: {
    desc: 'Probe or indicate an external circular boss center',
    params: [
      { name: 'datum', defaultVal: '"D_BOSS"', required: true, desc: 'Published datum_tag of the boss', sym: 'datumTag' },
      { name: 'dia', defaultVal: '24mm', required: true, desc: 'Nominal boss diameter' },
      { name: 'tol', defaultVal: '0.05mm', required: false, desc: 'Diameter tolerance check (±)' },
    ],
  },
  two_holes: {
    desc: 'Probe two holes for XY origin (midpoint or hole_a) + span verification',
    params: [
      { name: 'datum_a', defaultVal: '"D_HOLE_A"', required: true, desc: 'First hole datum_tag', sym: 'datumTag' },
      { name: 'datum_b', defaultVal: '"D_HOLE_B"', required: true, desc: 'Second hole datum_tag', sym: 'datumTag' },
      { name: 'origin', defaultVal: 'midpoint', required: false, desc: 'XY origin placement (midpoint or hole_a)', choices: ['midpoint', 'hole_a'] },
      { name: 'dia_a', defaultVal: '16mm', required: true, desc: 'Nominal diameter of Hole A' },
      { name: 'dia_b', defaultVal: '16mm', required: true, desc: 'Nominal diameter of Hole B' },
      { name: 'tol', defaultVal: '0.05mm', required: false, desc: 'Bore & span tolerance check' },
    ],
  },
  two_bosses: {
    desc: 'Probe two external bosses for XY origin and/or angular axis',
    params: [
      { name: 'datum_a', defaultVal: '"D_BOSS_A"', required: true, desc: 'First boss datum_tag', sym: 'datumTag' },
      { name: 'datum_b', defaultVal: '"D_BOSS_B"', required: true, desc: 'Second boss datum_tag', sym: 'datumTag' },
      { name: 'origin', defaultVal: 'midpoint', required: false, desc: 'XY origin placement (midpoint or boss_a)', choices: ['midpoint', 'boss_a'] },
      { name: 'dia_a', defaultVal: '20mm', required: false, desc: 'Nominal diameter of Boss A' },
      { name: 'dia_b', defaultVal: '20mm', required: false, desc: 'Nominal diameter of Boss B' },
      { name: 'tol', defaultVal: '0.05mm', required: false, desc: 'Size & span tolerance check' },
    ],
  },
  two_bores: {
    desc: 'Compute G68 Z-axis rotation angle from two probed bores',
    params: [
      { name: 'datum_a', defaultVal: '"D_HOLE_A"', required: true, desc: 'First bore datum_tag', sym: 'datumTag' },
      { name: 'datum_b', defaultVal: '"D_HOLE_B"', required: true, desc: 'Second bore datum_tag', sym: 'datumTag' },
    ],
  },
  two_features: {
    desc: 'Compute G68 Z-axis rotation angle from any two published datum features',
    params: [
      { name: 'datum_a', defaultVal: '"D_FEAT_A"', required: true, desc: 'First feature datum_tag', sym: 'datumTag' },
      { name: 'datum_b', defaultVal: '"D_FEAT_B"', required: true, desc: 'Second feature datum_tag', sym: 'datumTag' },
    ],
  },
  arc_three_point: {
    desc: 'Find center of a partial circular arc via 3-point probing (G65 P9823)',
    params: [
      { name: 'datum', defaultVal: '"D_ARC"', required: true, desc: 'Published datum_tag of the arc', sym: 'datumTag' },
      { name: 'dia', defaultVal: '40mm', required: true, desc: 'Nominal arc diameter' },
      { name: 'start_deg', defaultVal: '-60deg', required: false, desc: 'Start angle of probed arc segment' },
      { name: 'sweep_deg', defaultVal: '120deg', required: false, desc: 'Angular sweep across the 3 touch points' },
      { name: 'tol', defaultVal: '0.05mm', required: false, desc: 'Radius tolerance check' },
    ],
  },
  rect_web: {
    desc: 'Probe outside of a rectangular web/part in X and Y (G65 P9812)',
    params: [
      { name: 'datum', defaultVal: '"D_OUTER_WEB"', required: true, desc: 'Published datum_tag of the web', sym: 'datumTag' },
      { name: 'w', defaultVal: '100mm', required: true, desc: 'Nominal X width' },
      { name: 'h', defaultVal: '60mm', required: true, desc: 'Nominal Y width' },
      { name: 'tol', defaultVal: '0.10mm', required: false, desc: 'Width tolerance check' },
    ],
  },
  rect_pocket: {
    desc: 'Probe inside walls of a rectangular pocket in X and Y (G65 P9812)',
    params: [
      { name: 'datum', defaultVal: '"D_POCKET"', required: true, desc: 'Published datum_tag of the pocket', sym: 'datumTag' },
      { name: 'w', defaultVal: '60mm', required: true, desc: 'Nominal X pocket width' },
      { name: 'h', defaultVal: '40mm', required: true, desc: 'Nominal Y pocket width' },
      { name: 'tol', defaultVal: '0.08mm', required: false, desc: 'Pocket width tolerance check' },
    ],
  },
  corner: {
    desc: 'Probe or edge-find an external rectangular part corner',
    params: [
      { name: 'datum', defaultVal: '"D_OUTER"', required: true, desc: 'Published datum_tag of outer profile', sym: 'datumTag' },
      { name: 'corner', defaultVal: 'back_left', required: true, desc: 'Corner quadrant to locate', choices: ['back_left', 'back_right', 'front_left', 'front_right'] },
    ],
  },
  slot_center: {
    desc: 'Probe across opposing walls of a machined slot to find its centerline',
    params: [
      { name: 'datum', defaultVal: '"D_SLOT"', required: true, desc: 'Published datum_tag of the slot', sym: 'datumTag' },
      { name: 'width', defaultVal: '12mm', required: true, desc: 'Nominal slot width' },
      { name: 'axis', defaultVal: 'x', required: true, desc: 'Axis along which the slot runs (x or y)', choices: ['x', 'y'] },
      { name: 'tol', defaultVal: '0.05mm', required: false, desc: 'Slot width tolerance check' },
    ],
  },
  slot_angle: {
    desc: 'Probe 2 points along a slot wall to establish G68 angular alignment',
    params: [
      { name: 'datum', defaultVal: '"D_SLOT"', required: true, desc: 'Published datum_tag of the slot', sym: 'datumTag' },
      { name: 'span', defaultVal: '40mm', required: true, desc: 'Distance between the two angular probe touches' },
    ],
  },
  edge_two_point: {
    desc: 'Probe 2 points along a straight wall to compute G68 Z-axis rotation (G65 P9843)',
    params: [
      { name: 'datum', defaultVal: '"D_REAR_WALL"', required: true, desc: 'Published datum_tag of the reference wall', sym: 'datumTag' },
      { name: 'span', defaultVal: '160mm', required: true, desc: 'Distance between the two probe touch points' },
    ],
  },
  fixed_jaw: {
    desc: 'Lock Z rotation mechanically against the hardened fixed vise jaw',
    params: [
      { name: 'datum', defaultVal: '"D_REAR_WALL"', required: true, desc: 'Published datum_tag seated against fixed jaw', sym: 'datumTag' },
    ],
  },
  vise_stop: {
    desc: 'Establish XY mechanically from reusable vise work stop + fixed jaw',
    params: [
      { name: 'x_datum', defaultVal: '"D_LEFT_WALL"', required: true, desc: 'Published datum_tag contacting the vise stop', sym: 'datumTag' },
      { name: 'y_datum', defaultVal: '"D_REAR_WALL"', required: true, desc: 'Published datum_tag contacting the fixed jaw', sym: 'datumTag' },
    ],
  },
  dowel_pins: {
    desc: 'Lock XY and Z-rotation mechanically on two ground fixture subplate dowel pins',
    params: [
      { name: 'datum_a', defaultVal: '"D_PIN_A"', required: true, desc: 'First reamed hole / dowel pin datum_tag', sym: 'datumTag' },
      { name: 'datum_b', defaultVal: '"D_PIN_B"', required: true, desc: 'Second reamed hole / dowel pin datum_tag', sym: 'datumTag' },
    ],
  },
  soft_jaw_pocket: {
    desc: 'Lock XY and rotation in custom milled stepped soft jaws',
    params: [
      { name: 'contour', defaultVal: 'outer_profile', required: true, desc: 'Contour pocket machined into soft jaws', sym: 'contour' },
    ],
  },
  // Universal locate_datum Z locators
  surface: {
    desc: 'Probe or touch off a flat top Z surface (G65 P9811)',
    params: [
      { name: 'at', defaultVal: '(0mm, 0mm)', required: true, desc: 'XY coordinate of safe Z touch point' },
      { name: 'expected_z', defaultVal: '0mm', required: true, desc: 'Expected Z elevation of surface' },
      { name: 'tol', defaultVal: '0.3mm', required: false, desc: 'Allowed Z height deviation' },
    ],
  },
  shelf: {
    desc: 'Probe a stepped shelf / shoulder Z face from an earlier setup',
    params: [
      { name: 'datum', defaultVal: '"D_SHELF"', required: true, desc: 'Published datum_tag of the shelf face', sym: 'datumTag' },
      { name: 'at', defaultVal: '(0mm, 0mm)', required: true, desc: 'XY coordinate on the shelf' },
      { name: 'expected_z', defaultVal: '-5mm', required: true, desc: 'Expected Z elevation of shelf' },
      { name: 'tol', defaultVal: '0.15mm', required: false, desc: 'Allowed Z deviation' },
    ],
  },
  fresh_faced_top: {
    desc: 'Reference Z0 directly from the surface just faced in this setup',
    params: [
      { name: 'z', defaultVal: '0mm', required: true, desc: 'Finished Z elevation of faced top' },
    ],
  },
  parallels_plus_height: {
    desc: 'Calculate Z0 from precision vise parallels plus finished part height',
    params: [
      { name: 'height', defaultVal: '20mm', required: true, desc: 'Finished part thickness above parallels' },
    ],
  },
  subplate_face: {
    desc: 'Calculate Z0 from machined fixture subplate top face plus part height',
    params: [
      { name: 'height', defaultVal: '16mm', required: true, desc: 'Finished part thickness above subplate' },
    ],
  },
  // Bootstrap seed modes
  operator_seed: {
    desc: 'Pause for operator to jog probe roughly over first feature before automatic probing',
    params: [
      { name: 'feature', defaultVal: '"D_HOLE_A"', required: true, desc: 'Datum tag of first feature to jog probe over', sym: 'datumTag' },
      { name: 'note', defaultVal: '"Jog probe roughly over Hole A (±2mm) and press Cycle Start"', required: false, desc: 'Operator instruction shown on controller & studio' },
    ],
  },
  coarse_outer_then_fine: {
    desc: 'Probe outer stock envelope coarsely first, then locate fine internal datum',
    params: [
      { name: 'contour', defaultVal: 'outer_profile', required: true, desc: 'Outer contour used for coarse acquisition', sym: 'contour' },
    ],
  },
  // Fixture & reclamp calls
  clamp: {
    desc: 'Define a strap clamp or toe clamp physical keep-out zone',
    params: [
      { name: 'name', defaultVal: '"left_strap"', required: true, desc: 'Unique clamp identifier (referenced by release)' },
      { name: 'at', defaultVal: '(-50mm, 0mm)', required: true, desc: 'Clamp center XY position' },
      { name: 'size', defaultVal: '(24mm, 18mm)', required: true, desc: 'Clamp footprint width (X, Y)' },
      { name: 'height', defaultVal: '14mm', required: true, desc: 'Clamp height above workpiece/table' },
    ],
  },
  pin: {
    desc: 'Define a ground steel cylindrical dowel pin on a fixture subplate',
    params: [
      { name: 'name', defaultVal: '"pin_a"', required: true, desc: 'Dowel pin label' },
      { name: 'at', defaultVal: '(-30mm, 0mm)', required: true, desc: 'Pin center XY position' },
      { name: 'dia', defaultVal: '8mm', required: true, desc: 'Dowel pin nominal diameter' },
      { name: 'height', defaultVal: '14mm', required: true, desc: 'Pin protrusion above subplate face' },
    ],
  },
  riser: {
    desc: 'Declare an under-part riser block, center base, or inset subplate supporting the workpiece from below (visualized in 3D & checked for clamp-over-air CNC-M23, cantilever overhang chatter CNC-M24, and through-cut clearance CNC-SIM02)',
    params: [
      { name: 'name', defaultVal: '"center_base"', required: false, desc: 'Unique riser/subplate label shown in 3D view and diagnostics' },
      { name: 'center', defaultVal: '(0mm, 0mm)', required: true, desc: 'Riser center XY position in setup coordinates' },
      { name: 'size', defaultVal: '(265mm, 250mm)', required: true, desc: 'Riser rectangular XY footprint (width X, depth Y)' },
      { name: 'z_top', defaultVal: '-20mm', required: false, desc: 'Top seating plane Z of the riser (defaults to parallels_top_z or workpiece bottom)' },
      { name: 'height', defaultVal: '25mm', required: false, desc: 'Vertical height of the riser below z_top (defaults to 25mm)' },
      { name: 'mirror', defaultVal: '[x]', required: false, desc: 'Optional symmetry mirroring across X and/or Y ([x], [y], or [x, y])' },
      { name: 'x', defaultVal: '0mm', required: false, desc: 'Alternate explicit center X coordinate (when center tuple omitted)' },
      { name: 'y', defaultVal: '0mm', required: false, desc: 'Alternate explicit center Y coordinate (when center tuple omitted)' },
      { name: 'width', defaultVal: '265mm', required: false, desc: 'Alternate explicit X width (when size tuple omitted)' },
      { name: 'length', defaultVal: '250mm', required: false, desc: 'Alternate explicit Y length (when size tuple omitted)' },
      { name: 'depth', defaultVal: '250mm', required: false, desc: 'Alternate explicit Y depth (alias for length)' },
    ],
  },
  parallel: {
    desc: 'Declare a ground steel parallel bar supporting the workpiece from below (supports mirror: [x] | [y] | [x, y] for matched pairs)',
    params: [
      { name: 'name', defaultVal: '"par_bar"', required: false, desc: 'Parallel bar label shown in 3D view and diagnostics' },
      { name: 'center', defaultVal: '(0mm, 35mm)', required: true, desc: 'Parallel center XY position in setup coordinates' },
      { name: 'size', defaultVal: '(120mm, 12mm)', required: true, desc: 'Parallel bar XY dimensions (length X, thickness Y)' },
      { name: 'z_top', defaultVal: '-20mm', required: false, desc: 'Top seating plane Z of the parallel (defaults to parallels_top_z or workpiece bottom)' },
      { name: 'height', defaultVal: '25mm', required: false, desc: 'Vertical height of the parallel bar below z_top (defaults to 25mm)' },
      { name: 'mirror', defaultVal: '[y]', required: false, desc: 'Mirror across axis to declare a matched pair ([x], [y], or [x, y])' },
      { name: 'x', defaultVal: '0mm', required: false, desc: 'Alternate explicit center X coordinate' },
      { name: 'y', defaultVal: '35mm', required: false, desc: 'Alternate explicit center Y coordinate' },
      { name: 'width', defaultVal: '120mm', required: false, desc: 'Alternate explicit X width' },
      { name: 'length', defaultVal: '12mm', required: false, desc: 'Alternate explicit Y length' },
      { name: 'depth', defaultVal: '12mm', required: false, desc: 'Alternate explicit Y depth' },
    ],
  },
  support: {
    desc: 'Declare a support block or temporary machinist screw jack beneath overhanging plate wings (use in workholding.risers for permanent support, or inside stage(..., risers/supports: [...]) for temporary facing-stage jacks removed before side-milling)',
    params: [
      { name: 'name', defaultVal: '"wing_jack"', required: false, desc: 'Support block or screw jack label' },
      { name: 'center', defaultVal: '(-180mm, 0mm)', required: true, desc: 'Support center XY position under the plate wing or clamp' },
      { name: 'size', defaultVal: '(40mm, 40mm)', required: true, desc: 'Support pad XY footprint (width X, depth Y)' },
      { name: 'z_top', defaultVal: '-20mm', required: false, desc: 'Top seating plane Z touching the workpiece bottom' },
      { name: 'height', defaultVal: '25mm', required: false, desc: 'Vertical height below z_top (defaults to 25mm)' },
      { name: 'mirror', defaultVal: '[x]', required: false, desc: 'Mirror symmetrically under both left/right or front/back wings ([x], [y], [x, y])' },
      { name: 'x', defaultVal: '-180mm', required: false, desc: 'Alternate explicit center X coordinate' },
      { name: 'y', defaultVal: '0mm', required: false, desc: 'Alternate explicit center Y coordinate' },
      { name: 'width', defaultVal: '40mm', required: false, desc: 'Alternate explicit X width' },
      { name: 'length', defaultVal: '40mm', required: false, desc: 'Alternate explicit Y length' },
      { name: 'depth', defaultVal: '40mm', required: false, desc: 'Alternate explicit Y depth' },
    ],
  },
  block: {
    desc: 'Declare an under-part spacer or support block beneath the workpiece (alias of riser/support)',
    params: [
      { name: 'name', defaultVal: '"support_block"', required: false, desc: 'Support block label' },
      { name: 'center', defaultVal: '(0mm, 0mm)', required: true, desc: 'Block center XY position' },
      { name: 'size', defaultVal: '(60mm, 60mm)', required: true, desc: 'Block XY footprint (width X, depth Y)' },
      { name: 'z_top', defaultVal: '-20mm', required: false, desc: 'Top seating plane Z touching the workpiece bottom' },
      { name: 'height', defaultVal: '25mm', required: false, desc: 'Vertical height below z_top (defaults to 25mm)' },
      { name: 'mirror', defaultVal: '[x]', required: false, desc: 'Optional symmetry mirror ([x], [y], [x, y])' },
    ],
  },
  stage: {
    desc: 'Declare a multi-stage workholding stage (clamps + optional per-stage temporary risers/parallels/supports) or per-stage recovery Z override',
    params: [
      { name: 'name', defaultVal: '"2A"', required: true, desc: 'Workholding stage identifier (e.g. "1A", "2A", "2B")' },
      { name: 'keep_out', defaultVal: '[clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)]', required: false, desc: 'Active clamps installed during this workholding stage' },
      { name: 'risers', defaultVal: '[riser(name: "temp_riser", center: (-180mm, 0mm), size: (45mm, 45mm), z_top: -20mm, height: 25mm, mirror: [x])]', required: false, desc: 'Temporary per-stage under-part risers active only during this stage (removed at clamp swap)' },
      { name: 'parallels', defaultVal: '[parallel(name: "temp_par", center: (0mm, 35mm), size: (120mm, 12mm), z_top: -20mm, height: 25mm, mirror: [y])]', required: false, desc: 'Temporary per-stage steel parallels active only during this stage' },
      { name: 'supports', defaultVal: '[support(name: "wing_jack", center: (-180mm, 0mm), size: (40mm, 40mm), z_top: -20mm, height: 25mm, mirror: [x])]', required: false, desc: 'Temporary per-stage machinist screw jacks or support blocks active only during this stage' },
      { name: 'note', defaultVal: '"Install outer wing jacks before facing"', required: false, desc: 'Operator setup/swap note displayed for this stage' },
      { name: 'skip', defaultVal: 'true', required: false, desc: 'Skip this stage during recovery re-run (stage_z override)' },
      { name: 'already_at_z', defaultVal: '-1.5mm', required: false, desc: 'Pre-machined Z level already reached in this stage (stage_z override)' },
      { name: 'from_z', defaultVal: '0.3mm', required: false, desc: 'Override starting Z level for this stage (stage_z override)' },
      { name: 'to_z', defaultVal: '-1.5mm', required: false, desc: 'Override target Z level for this stage (stage_z override)' },
      { name: 'step_down', defaultVal: '0.8mm', required: false, desc: 'Override axial step-down for this stage (stage_z override)' },
    ],
  },
  seat: {
    desc: 'Declare a finished Op 1 feature seated against a physical fixture reference',
    params: [
      { name: 'feature', defaultVal: '"D_REAR_WALL"', required: true, desc: 'Published datum_tag being seated', sym: 'datumTag' },
      { name: 'against', defaultVal: 'fixed_jaw', required: true, desc: 'Physical fixture element', choices: ['fixed_jaw', 'vise_stop', 'dowel_pin', 'parallels', 'soft_jaw'] },
    ],
  },
  // Entry / lead-in / pattern transforms
  helix: {
    desc: 'Helical ramp entry into pocket without center plunging',
    params: [
      { name: 'dia', defaultVal: '10mm', required: true, desc: 'Helix centerline diameter' },
      { name: 'ramp', defaultVal: '3deg', required: true, desc: 'Helical ramp angle (degrees)' },
    ],
  },
  ramp: {
    desc: 'Linear zig-zag ramp entry into pocket or slot',
    params: [
      { name: 'angle', defaultVal: '3deg', required: true, desc: 'Ramp descent angle (degrees)' },
    ],
  },
  arc: {
    desc: 'Tangential circular arc lead-in / lead-out',
    params: [
      { name: 'rad', defaultVal: '4mm', required: true, desc: 'Arc lead radius' },
    ],
  },
  tangent: {
    desc: 'Straight tangential lead-in / lead-out extension',
    params: [
      { name: 'len', defaultVal: '5mm', required: true, desc: 'Tangent approach length' },
    ],
  },
  touch_center: {
    desc: 'Touch-probe circular center locator',
    params: [
      { name: 'dia', defaultVal: '20mm', required: true, desc: 'Nominal feature diameter' },
    ],
  },
  bolt_circle: {
    desc: 'Repeat operations around a circular bolt hole pattern',
    params: [
      { name: 'center', defaultVal: '(0mm, 0mm)', required: true, desc: 'Pattern center XY' },
      { name: 'dia', defaultVal: '60mm', required: true, desc: 'Bolt circle pitch diameter (PCD)' },
      { name: 'count', defaultVal: '6', required: true, desc: 'Number of equally spaced instances' },
      { name: 'start_deg', defaultVal: '0deg', required: false, desc: 'Starting angle of first instance' },
    ],
  },
  grid: {
    desc: 'Repeat operations across a 2D rectangular X × Y grid',
    params: [
      { name: 'origin', defaultVal: '(0mm, 0mm)', required: true, desc: 'Bottom-left grid start point' },
      { name: 'cols', defaultVal: '3', required: true, desc: 'Number of X columns' },
      { name: 'rows', defaultVal: '2', required: true, desc: 'Number of Y rows' },
      { name: 'dx', defaultVal: '25mm', required: true, desc: 'X spacing between columns' },
      { name: 'dy', defaultVal: '25mm', required: true, desc: 'Y spacing between rows' },
    ],
  },
  linear: {
    desc: 'Repeat operations along a linear vector',
    params: [
      { name: 'count', defaultVal: '4', required: true, desc: 'Number of instances' },
      { name: 'dx', defaultVal: '20mm', required: false, desc: 'X step per instance' },
      { name: 'dy', defaultVal: '0mm', required: false, desc: 'Y step per instance' },
    ],
  },
  rotate: {
    desc: 'Rotate child operations about an XY center',
    params: [
      { name: 'center', defaultVal: '(0mm, 0mm)', required: false, desc: 'Rotation pivot XY' },
      { name: 'angle', defaultVal: '90deg', required: true, desc: 'Rotation angle (degrees)' },
      { name: 'count', defaultVal: '2', required: false, desc: 'Number of rotated copies' },
    ],
  },
};

const UNDER_SUPPORT_ITEMS = {
  riser: {
    kind: 'call',
    name: 'riser',
    badge: 'riser',
    insertText: 'riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)',
    description: 'Add a center base, riser block, or inset subplate under the workpiece',
  },
  parallel: {
    kind: 'call',
    name: 'parallel',
    badge: 'parallel',
    insertText: 'parallel(name: "par_bar", center: (0mm, 35mm), size: (120mm, 12mm), z_top: -20mm, height: 25mm, mirror: [y])',
    description: 'Add a ground steel parallel bar under the workpiece',
  },
  support: {
    kind: 'call',
    name: 'support',
    badge: 'support',
    insertText: 'support(name: "wing_jack", center: (-180mm, 0mm), size: (40mm, 40mm), z_top: -20mm, height: 25mm, mirror: [x])',
    description: 'Add a temporary support block or machinist screw jack beneath overhanging plate wings',
  },
  stage: {
    kind: 'call',
    name: 'stage',
    badge: 'stage',
    insertText: 'stage(name: "2A", keep_out: [clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)], risers: [support(name: "wing_jack", center: (-180mm, 0mm), size: (40mm, 40mm), z_top: -20mm, height: 25mm)])',
    description: 'Add a workholding stage with clamps and optional per-stage temporary supports',
  },
};

function getUnderSupportListItems(listKey) {
  if (listKey === 'parallels') return [UNDER_SUPPORT_ITEMS.parallel, UNDER_SUPPORT_ITEMS.riser, UNDER_SUPPORT_ITEMS.support];
  if (listKey === 'supports') return [UNDER_SUPPORT_ITEMS.support, UNDER_SUPPORT_ITEMS.riser, UNDER_SUPPORT_ITEMS.parallel];
  return [UNDER_SUPPORT_ITEMS.riser, UNDER_SUPPORT_ITEMS.support, UNDER_SUPPORT_ITEMS.parallel];
}

/* ===== UNIVERSAL LOCATE_DATUM VALUE CONSTRUCTORS ===== */

const XY_LOCATOR_ITEMS = [
  { kind: 'call', name: 'bore', badge: 'xy locator', insertText: 'bore(datum: "$1", dia: 32mm, tol: 0.05mm)', description: 'Probe/indicate internal circular bore center' },
  { kind: 'call', name: 'boss', badge: 'xy locator', insertText: 'boss(datum: "$1", dia: 24mm, tol: 0.05mm)', description: 'Probe/indicate external circular boss center' },
  { kind: 'call', name: 'two_holes', badge: 'xy locator', insertText: 'two_holes(datum_a: "$1", datum_b: "$2", origin: midpoint, dia_a: 16mm, dia_b: 16mm, tol: 0.05mm)', description: 'Probe two holes for midpoint/hole_a XY origin + span check' },
  { kind: 'call', name: 'two_bosses', badge: 'xy locator', insertText: 'two_bosses(datum_a: "$1", datum_b: "$2", origin: midpoint, dia_a: 20mm, dia_b: 20mm, tol: 0.05mm)', description: 'Probe two external bosses for XY origin + span check' },
  { kind: 'call', name: 'arc_three_point', badge: 'xy locator', insertText: 'arc_three_point(datum: "$1", dia: 40mm, start_deg: -60deg, sweep_deg: 120deg, tol: 0.05mm)', description: '3-point circular arc center probing (G65 P9823)' },
  { kind: 'call', name: 'rect_web', badge: 'xy locator', insertText: 'rect_web(datum: "$1", w: 100mm, h: 60mm, tol: 0.10mm)', description: 'Probe outside of a rectangular web in X and Y' },
  { kind: 'call', name: 'rect_pocket', badge: 'xy locator', insertText: 'rect_pocket(datum: "$1", w: 60mm, h: 40mm, tol: 0.08mm)', description: 'Probe inside walls of a rectangular pocket in X and Y' },
  { kind: 'call', name: 'corner', badge: 'xy locator', insertText: 'corner(datum: "$1", corner: back_left)', description: 'Probe/edge-find an external rectangular corner' },
  { kind: 'call', name: 'slot_center', badge: 'xy locator', insertText: 'slot_center(datum: "$1", width: 12mm, axis: x, tol: 0.05mm)', description: 'Probe across slot walls for centerline' },
  { kind: 'call', name: 'vise_stop', badge: 'xy locator', insertText: 'vise_stop(x_datum: "$1", y_datum: "$2")', description: 'Mechanical XY from reusable vise stop + fixed jaw' },
  { kind: 'call', name: 'dowel_pins', badge: 'xy locator', insertText: 'dowel_pins(datum_a: "$1", datum_b: "$2")', description: 'Mechanical XY from two subplate dowel pins' },
  { kind: 'call', name: 'soft_jaw_pocket', badge: 'xy locator', insertText: 'soft_jaw_pocket(contour: $C)', description: 'Mechanical XY from custom milled stepped soft jaws' },
];

const ROTATION_LOCATOR_ITEMS = [
  { kind: 'call', name: 'two_bores', badge: 'g68 rotation', insertText: 'two_bores(datum_a: "$1", datum_b: "$2")', description: 'Compute G68 Z-axis rotation from two probed bores' },
  { kind: 'call', name: 'two_bosses', badge: 'g68 rotation', insertText: 'two_bosses(datum_a: "$1", datum_b: "$2")', description: 'Compute G68 Z-axis rotation from two external bosses' },
  { kind: 'call', name: 'two_features', badge: 'g68 rotation', insertText: 'two_features(datum_a: "$1", datum_b: "$2")', description: 'Compute G68 Z-axis rotation from any two published features' },
  { kind: 'call', name: 'edge_two_point', badge: 'g68 rotation', insertText: 'edge_two_point(datum: "$1", span: 160mm)', description: '2-point straight wall angle probe (G65 P9843 + G68)' },
  { kind: 'call', name: 'slot_angle', badge: 'g68 rotation', insertText: 'slot_angle(datum: "$1", span: 40mm)', description: '2-point slot wall angle probe + G68 rotation' },
  { kind: 'call', name: 'fixed_jaw', badge: 'mechanical', insertText: 'fixed_jaw(datum: "$1")', description: 'Angular lock against hardened fixed vise jaw' },
  { kind: 'call', name: 'dowel_pins', badge: 'mechanical', insertText: 'dowel_pins(datum_a: "$1", datum_b: "$2")', description: 'Angular lock on two fixture subplate dowel pins' },
  { kind: 'call', name: 'soft_jaw_pocket', badge: 'mechanical', insertText: 'soft_jaw_pocket(contour: $C)', description: 'Angular lock inside milled stepped soft jaws' },
  { kind: 'choice', name: 'none_axisymmetric', badge: 'axisymmetric', insertText: 'none_axisymmetric', description: 'Axisymmetric part requiring no Z-axis angular lock' },
];

const Z_LOCATOR_ITEMS = [
  { kind: 'call', name: 'surface', badge: 'z locator', insertText: 'surface(at: (0mm, 0mm), expected_z: 0mm, tol: 0.3mm)', description: 'Probe/touch flat top Z surface (G65 P9811)' },
  { kind: 'call', name: 'shelf', badge: 'z locator', insertText: 'shelf(datum: "$1", at: (0mm, 0mm), expected_z: -5mm, tol: 0.15mm)', description: 'Probe stepped Z shelf / shoulder face' },
  { kind: 'call', name: 'fresh_faced_top', badge: 'z locator', insertText: 'fresh_faced_top(z: 0mm)', description: 'Use surface just faced in this setup as Z0' },
  { kind: 'call', name: 'parallels_plus_height', badge: 'z locator', insertText: 'parallels_plus_height(height: 20mm)', description: 'Set Z0 from vise parallels + finished part height' },
  { kind: 'call', name: 'subplate_face', badge: 'z locator', insertText: 'subplate_face(height: 16mm)', description: 'Set Z0 from fixture subplate face + part height' },
];

const SEED_LOCATOR_ITEMS = [
  { kind: 'choice', name: 'known_rough', badge: 'seed mode', insertText: 'known_rough', description: 'Part is seated in known rough position (vise/stop/pins); probe immediately' },
  { kind: 'call', name: 'operator_seed', badge: 'seed mode', insertText: 'operator_seed(feature: "$1", note: "Jog probe roughly over feature (±2mm) and press Cycle Start")', description: 'Pause for operator to jog probe roughly over first feature before automatic probing' },
  { kind: 'call', name: 'coarse_outer_then_fine', badge: 'seed mode', insertText: 'coarse_outer_then_fine(contour: $C)', description: 'Probe outer stock coarsely first, then refine internal datum' },
];

function hydrateTemplate(tpl, ctx) {
  const tag1 = ctx?.datumTags?.[0] || 'D_DATUM_A';
  const tag2 = ctx?.datumTags?.[1] || ctx?.datumTags?.[0] || 'D_DATUM_B';
  const cont = ctx?.contours?.[0] || 'outer_profile';
  return tpl
    .replace(/\$1/g, tag1)
    .replace(/\$2/g, tag2)
    .replace(/\$C/g, cont);
}

/* ===== STRUCTURAL SCANNER ===== */

const KNOWN_UNITS = ['mm', 'deg', 'rpm', 'm/min', 'mm/min', 'mm/rev', 'mm/tooth', '%', 'rad', 'dia'];

function isKnownUnitPrefix(str) {
  if (!str) return false;
  const q = str.toLowerCase();
  return KNOWN_UNITS.some((u) => u.startsWith(q));
}

function maskInlineBlockComments(text) {
  let out = '';
  let i = 0;
  let inStr = false;
  while (i < text.length) {
    const ch = text[i];
    const next = text[i + 1];
    if (inStr) {
      out += ch;
      if (ch === '\\' && i + 1 < text.length) {
        out += next;
        i += 2;
        continue;
      }
      if (ch === '"') inStr = false;
      i++;
      continue;
    }
    if (ch === '"') {
      inStr = true;
      out += ch;
      i++;
      continue;
    }
    if (ch === '/' && next === '*') {
      out += '  ';
      i += 2;
      while (i < text.length) {
        if (text[i] === '*' && text[i + 1] === '/') {
          out += '  ';
          i += 2;
          break;
        }
        out += text[i] === '\n' ? '\n' : ' ';
        i++;
      }
      continue;
    }
    out += ch;
    i++;
  }
  return out;
}

/**
 * Split `text` at the last top-level `,` or `;` (ignoring separators inside strings,
 * block comments, or nested `()`, `[]`, `{}`).
 */
function splitLastTopLevelSegment(text) {
  let lastSep = -1;
  let depth = 0;
  let inStr = false;
  let inBlockComment = false;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    const next = text[i + 1];
    if (inBlockComment) {
      if (ch === '*' && next === '/') { inBlockComment = false; i++; }
      continue;
    }
    if (inStr) {
      if (ch === '\\') { i++; continue; }
      if (ch === '"') inStr = false;
      continue;
    }
    if (ch === '/' && next === '*') { inBlockComment = true; i++; continue; }
    if (ch === '"') { inStr = true; continue; }
    if (ch === '(' || ch === '[' || ch === '{') depth++;
    else if (ch === ')' || ch === ']' || ch === '}') depth = Math.max(0, depth - 1);
    else if ((ch === ',' || ch === ';') && depth === 0) lastSep = i;
  }
  return {
    fragment: text.slice(lastSep + 1),
    fragmentOffset: lastSep + 1,
    hasPriorSeparator: lastSep !== -1,
  };
}

function computeTokenTailEnd(source, safeCaret, charRe) {
  let end = safeCaret;
  while (end < source.length && charRe.test(source[end])) end++;
  return end;
}

/**
 * Determine `replaceEnd` and whether a real closing `"` exists on the same line
 * when the cursor is inside a string literal. Uses quote parity on the remainder
 * of the line so an unclosed `"G5|, note: "abc"` never eats across `, note: "`.
 */
function analyzeStringReplaceEnd(source, safeCaret, prefixLen) {
  const lineEndRaw = source.indexOf('\n', safeCaret);
  const lineEnd = lineEndRaw === -1 ? source.length : lineEndRaw;
  let quoteCount = 0;
  let firstQuoteIdx = -1;
  for (let k = safeCaret; k < lineEnd; k++) {
    const c = source[k];
    if (c === '\\') { k++; continue; }
    if (c === '"') {
      if (firstQuoteIdx === -1) firstQuoteIdx = k;
      quoteCount++;
    }
  }
  if (quoteCount % 2 === 1 && firstQuoteIdx !== -1) {
    return { replaceEnd: firstQuoteIdx, hasClosingQuoteAfter: true };
  }
  const replaceEnd = prefixLen > 0
    ? computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_.\-]/)
    : safeCaret;
  return { replaceEnd, hasClosingQuoteAfter: false };
}

/**
 * Match a complete ClearNC value followed by horizontal whitespace and an optional
 * new partial identifier (e.g. `b str`, `0mm str`, `8000 rpm str`, `"G54" x_`,
 * `helix(dia: 10mm) str`, `[boss] str`) indicating a missing comma before a new key.
 */
function matchCompleteValuePlusTrailingKey(rawVal) {
  const n = rawVal.length;
  if (n === 0) return null;
  let i = 0;

  // Helper to skip balanced delimiter pair starting at rawVal[i]
  const skipBalanced = (openCh, closeCh) => {
    let d = 0;
    let q = false;
    while (i < n) {
      const c = rawVal[i];
      if (q) {
        if (c === '\\') { i += 2; continue; }
        if (c === '"') q = false;
        i++;
        continue;
      }
      if (c === '"') { q = true; i++; continue; }
      if (c === openCh) d++;
      else if (c === closeCh) {
        d--;
        i++;
        if (d === 0) return true;
        continue;
      }
      i++;
    }
    return false;
  };

  if (rawVal[i] === '"') {
    i++;
    let closed = false;
    while (i < n) {
      if (rawVal[i] === '\\') { i += 2; continue; }
      if (rawVal[i] === '"') { i++; closed = true; break; }
      i++;
    }
    if (!closed) return null;
  } else if (rawVal[i] === '(') {
    if (!skipBalanced('(', ')')) return null;
  } else if (rawVal[i] === '[') {
    if (!skipBalanced('[', ']')) return null;
  } else if (rawVal[i] === '{') {
    if (!skipBalanced('{', '}')) return null;
  } else {
    const numM = rawVal.match(/^(?:(?:dia|rad)[ \t]+)?[-+]?\d+(?:\.\d+)?(?:[ \t]*(?:mm\/tooth|mm\/rev|mm\/min|m\/min|mm|deg|rpm|%))?/);
    if (numM) {
      i = numM[0].length;
    } else {
      const idM = rawVal.match(/^[A-Za-z_][A-Za-z0-9_]*/);
      if (!idM) return null;
      // `dia ` or `rad ` expects a number next, not a new key
      if (idM[0] === 'dia' || idM[0] === 'rad') return null;
      i = idM[0].length;
      let j = i;
      while (j < n && (rawVal[j] === ' ' || rawVal[j] === '\t')) j++;
      if (rawVal[j] === '(') {
        i = j;
        if (!skipBalanced('(', ')')) return null;
      }
    }
  }

  // Require at least one horizontal space after the complete value
  const wsStart = i;
  while (i < n && (rawVal[i] === ' ' || rawVal[i] === '\t')) i++;
  if (i === wsStart) return null;

  const rest = rawVal.slice(i);
  if (rest === '') return { trailingIdent: '' };
  if (/^[A-Za-z_][A-Za-z0-9_]*$/.test(rest)) return { trailingIdent: rest };
  return null;
}

/**
 * Parse a single top-level field/argument fragment (after `{`, `(`, `\n`, `,`, or `;`)
 * into `{ mode, activeKey, prefix, replaceStart, replaceEnd, needsLeadingComma }`.
 */
function parseFieldFragment(rawFrag, safeCaret, source, { isCall = false } = {}) {
  const cleanFrag = maskInlineBlockComments(rawFrag);
  const keyMode = isCall ? 'call_key' : 'key';
  const valMode = isCall ? 'call_value' : 'value';

  // 1. Pure key prefix or empty slot (e.g. ``, `  `, `str`, `st|r`)
  const keyOnlyM = cleanFrag.match(/^\s*([A-Za-z_][A-Za-z0-9_]*)$/);
  if (keyOnlyM) {
    const prefix = keyOnlyM[1];
    return {
      mode: keyMode,
      activeKey: null,
      prefix,
      replaceStart: safeCaret - prefix.length,
      replaceEnd: computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/),
      needsLeadingComma: false,
    };
  }
  if (/^\s*$/.test(cleanFrag)) {
    return {
      mode: keyMode,
      activeKey: null,
      prefix: '',
      replaceStart: safeCaret,
      replaceEnd: safeCaret,
      needsLeadingComma: false,
    };
  }

  // 2. `key: ...` pair
  const headKvM = cleanFrag.match(/^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:\s*([\s\S]*)$/);
  if (!headKvM) {
    return {
      mode: 'other',
      activeKey: null,
      prefix: '',
      replaceStart: safeCaret,
      replaceEnd: safeCaret,
      needsLeadingComma: false,
    };
  }

  const kName = headKvM[1];
  const rawVal = headKvM[2];

  // 2a. Empty value after `:` (e.g. `strategy: |` or `strategy:|`)
  if (rawVal === '') {
    return {
      mode: valMode,
      activeKey: kName,
      prefix: '',
      replaceStart: safeCaret,
      replaceEnd: safeCaret,
      needsLeadingComma: false,
    };
  }

  // 2b. Numeric + optional unit (distinguishing `speed: 8000 rp|` vs missing-comma `a: 1 str|`)
  const numUnitM = rawVal.match(/^(?:dia\s+|rad\s+)?[-+]?\d+(?:\.\d+)?([ \t]*)([A-Za-z/%]*)$/);
  if (numUnitM) {
    const wsBetween = numUnitM[1];
    const unitPrefix = numUnitM[2];
    if (wsBetween.length > 0 && unitPrefix.length > 0 && !isKnownUnitPrefix(unitPrefix)) {
      return {
        mode: keyMode,
        activeKey: null,
        prefix: unitPrefix,
        replaceStart: safeCaret - unitPrefix.length,
        replaceEnd: computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/),
        needsLeadingComma: true,
      };
    }
    return {
      mode: 'unit',
      activeKey: kName,
      prefix: unitPrefix,
      replaceStart: safeCaret - unitPrefix.length,
      replaceEnd: unitPrefix.length > 0 ? computeTokenTailEnd(source, safeCaret, /[A-Za-z/%]/) : safeCaret,
      needsLeadingComma: false,
    };
  }

  // 2c. Value token (axis +/-Z, unary-signed param `-slo|`, or identifier `ad|`, `base_|`, `G5|`)
  if (kName === 'axis') {
    const axM = rawVal.match(/^([+-]?[A-Za-z0-9_]*)$/);
    if (axM) {
      const prefix = axM[1];
      return {
        mode: valMode,
        activeKey: kName,
        prefix,
        replaceStart: safeCaret - prefix.length,
        replaceEnd: prefix.length > 0 ? computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/) : safeCaret,
        needsLeadingComma: false,
      };
    }
  } else {
    const signedIdM = rawVal.match(/^([+-])([A-Za-z_][A-Za-z0-9_]*)$/);
    if (signedIdM) {
      const prefix = signedIdM[2];
      return {
        mode: valMode,
        activeKey: kName,
        prefix,
        replaceStart: safeCaret - prefix.length,
        replaceEnd: computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/),
        needsLeadingComma: false,
      };
    }
    if (/^[+-]$/.test(rawVal)) {
      return {
        mode: valMode,
        activeKey: kName,
        prefix: '',
        replaceStart: safeCaret,
        replaceEnd: safeCaret,
        needsLeadingComma: false,
      };
    }
    const idValM = rawVal.match(/^([A-Za-z_][A-Za-z0-9_]*)$/);
    if (idValM) {
      const prefix = idValM[1];
      return {
        mode: valMode,
        activeKey: kName,
        prefix,
        replaceStart: safeCaret - prefix.length,
        replaceEnd: computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/),
        needsLeadingComma: false,
      };
    }
  }

  // 2d. Arithmetic expression RHS (`z_bottom: -part_h - slo|`)
  const arithM = rawVal.match(/[+\-*/]\s*([A-Za-z_][A-Za-z0-9_]*)$/);
  if (arithM) {
    const prefix = arithM[1];
    return {
      mode: valMode,
      activeKey: kName,
      prefix,
      replaceStart: safeCaret - prefix.length,
      replaceEnd: computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/),
      needsLeadingComma: false,
    };
  }

  // 2e. Complete value followed by whitespace + new partial key (inline missing comma: `boundary: b str|`)
  if (kName !== 'path') {
    const missingComma = matchCompleteValuePlusTrailingKey(rawVal);
    if (missingComma) {
      const prefix = missingComma.trailingIdent;
      return {
        mode: keyMode,
        activeKey: null,
        prefix,
        replaceStart: safeCaret - prefix.length,
        replaceEnd: prefix.length > 0 ? computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/) : safeCaret,
        needsLeadingComma: true,
      };
    }
  }

  return {
    mode: 'other',
    activeKey: kName,
    prefix: '',
    replaceStart: safeCaret,
    replaceEnd: safeCaret,
    needsLeadingComma: false,
  };
}

/**
 * Scan forward inside an open `{ ... }` or `( ... )` frame from `openOffset + 1`
 * to its matching closing delimiter to collect all top-level keys (and `type:` value).
 */
function scanFrameMembers(source, openOffset, openChar, closeChar) {
  const keys = new Set();
  let typeValue = null;
  const n = source.length;
  let i = openOffset + 1;
  let depth = 0;
  let inStr = false;
  let inLineComment = false;
  let inBlockComment = false;

  while (i < n) {
    const ch = source[i];
    const next = source[i + 1];

    if (inLineComment) {
      if (ch === '\n') inLineComment = false;
      i++;
      continue;
    }
    if (inBlockComment) {
      if (ch === '*' && next === '/') { inBlockComment = false; i += 2; continue; }
      i++;
      continue;
    }
    if (inStr) {
      if (ch === '\\') { i += 2; continue; }
      if (ch === '"') inStr = false;
      i++;
      continue;
    }

    if (ch === '/' && next === '/') { inLineComment = true; i += 2; continue; }
    if (ch === '/' && next === '*') { inBlockComment = true; i += 2; continue; }
    if (ch === '"') { inStr = true; i++; continue; }

    if (ch === closeChar && depth === 0) break;
    if (ch === '{' || ch === '(' || ch === '[') { depth++; i++; continue; }
    if (ch === '}' || ch === ')' || ch === ']') { depth = Math.max(0, depth - 1); i++; continue; }

    if (depth === 0 && /[A-Za-z_]/.test(ch)) {
      const start = i;
      while (i < n && /[A-Za-z0-9_]/.test(source[i])) i++;
      const ident = source.slice(start, i);
      let j = i;
      while (j < n && (source[j] === ' ' || source[j] === '\t')) j++;
      if (source[j] === ':') {
        keys.add(ident);
        if (ident === 'type') {
          let k = j + 1;
          while (k < n && (source[k] === ' ' || source[k] === '\t')) k++;
          const vs = k;
          while (k < n && /[A-Za-z0-9_]/.test(source[k])) k++;
          if (k > vs) typeValue = source.slice(vs, k);
        }
      }
      continue;
    }

    i++;
  }

  return { keys, typeValue };
}

/**
 * Compute exact nesting stack, active position mode, key/call context, and breadcrumb
 * at `caret` in `source`.
 */
export function analyzeCursorScope(source, caret, schema = null, flavor = null) {
  const safeCaret = Math.max(0, Math.min(caret, source.length));
  const frames = [
    { kind: 'root', openChar: '', openOffset: -1, stmtTokens: [], name: null },
  ];

  let inStr = false;
  let strStart = -1;
  let inLineComment = false;
  let inBlockComment = false;
  let i = 0;

  const topBraceFrame = () => {
    for (let k = frames.length - 1; k >= 0; k--) {
      if (frames[k].openChar === '{' || frames[k].kind === 'root') return frames[k];
    }
    return frames[0];
  };

  while (i < safeCaret) {
    const ch = source[i];
    const next = source[i + 1];

    if (inLineComment) {
      if (ch === '\n') inLineComment = false;
      i++;
      continue;
    }
    if (inBlockComment) {
      if (ch === '*' && next === '/') { inBlockComment = false; i += 2; continue; }
      i++;
      continue;
    }
    if (inStr) {
      if (ch === '\\') { i += 2; continue; }
      if (ch === '\n') {
        inStr = false;
        strStart = -1;
        i++;
        continue;
      }
      if (ch === '"') {
        const strText = source.slice(strStart + 1, i);
        const top = frames[frames.length - 1];
        if (top.openChar === '{' || top.kind === 'root') {
          top.stmtTokens.push({ type: 'str', text: strText, start: strStart, end: i + 1 });
        }
        inStr = false;
        strStart = -1;
      }
      i++;
      continue;
    }

    if (ch === '/' && next === '/') { inLineComment = true; i += 2; continue; }
    if (ch === '/' && next === '*') { inBlockComment = true; i += 2; continue; }
    if (ch === '"') { inStr = true; strStart = i; i++; continue; }

    if (ch === '\n' || ch === ';') {
      const top = frames[frames.length - 1];
      if (top.openChar === '{' || top.kind === 'root') {
        top.stmtTokens = [];
      }
      i++;
      continue;
    }

    if (ch === '{') {
      const parent = topBraceFrame();
      const toks = parent.stmtTokens || [];
      const firstWord = toks.find((t) => t.type === 'word')?.text || '';
      const secondTok = toks.length > 1 ? toks[1] : null;
      let kind = 'block';
      let name = secondTok ? secondTok.text : null;
      let opName = null;

      if (STRUCT_BLOCKS.has(firstWord)) {
        kind = firstWord === 'repeat' ? 'for' : firstWord;
      } else if (firstWord) {
        const opSchema = findOperationSchema(schema, firstWord, flavor);
        if (opSchema || ['step', 'work_plane', 'macro', 'apply', 'for'].includes(parent.kind)) {
          kind = 'op';
          opName = firstWord;
          name = firstWord;
        }
      }

      parent.stmtTokens = [];
      frames.push({ kind, openChar: '{', openOffset: i, stmtTokens: [], name, opName });
      i++;
      continue;
    }

    if (ch === '}') {
      while (frames.length > 1 && frames[frames.length - 1].openChar !== '{') frames.pop();
      if (frames.length > 1) frames.pop();
      const parent = topBraceFrame();
      parent.stmtTokens = [];
      i++;
      continue;
    }

    if (ch === '(') {
      const before = source.slice(Math.max(0, i - 64), i);
      const parenLineStart = source.lastIndexOf('\n', i - 1) + 1;
      const lineBeforeParen = source.slice(parenLineStart, i);
      const idMatch = before.match(/([A-Za-z_][A-Za-z0-9_]*)\s*$/);
      const parentBrace = topBraceFrame();
      const headWord = parentBrace.stmtTokens?.[0]?.text || '';
      const inCallOrVal = frames[frames.length - 1].openChar === '(' || frames[frames.length - 1].openChar === '[' || /:\s*$/.test(before.slice(0, before.length - (idMatch ? idMatch[0].length : 0)));

      let kind = 'tuple';
      let callName = null;
      let tupleKind = 'expr_tuple';
      let ownerKey = null;

      if (!inCallOrVal && headWord === 'setup' && /"\s*$/.test(before)) {
        kind = 'setup_header';
      } else if (!inCallOrVal && headWord === 'profile' && idMatch && idMatch[1] !== 'profile') {
        kind = 'profile_header';
      } else if (!inCallOrVal && headWord === 'macro' && idMatch && idMatch[1] !== 'macro') {
        kind = 'macro_header';
      } else if (parentBrace.kind === 'program' && /\bmaterial\s*:\s*"[^"]*"\s*$/.test(lineBeforeParen)) {
        kind = 'tuple';
        tupleKind = 'material_hardness';
        ownerKey = 'material';
      } else if (idMatch && idMatch[1] === 'assert') {
        kind = 'tuple';
        tupleKind = 'assert';
        ownerKey = 'assert';
      } else if (idMatch && ['from', 'to', 'start'].includes(idMatch[1])) {
        kind = 'tuple';
        tupleKind = 'coord_tuple';
        ownerKey = idMatch[1];
      } else if (idMatch) {
        kind = 'call';
        callName = idMatch[1];
      } else {
        // Unnamed tuple: detect owning key or list (e.g. safe_index: (, size: (, center: (, at: [( )])
        const keyM = lineBeforeParen.match(/([A-Za-z_][A-Za-z0-9_]*)\s*:\s*$/);
        if (keyM) {
          tupleKind = 'key_tuple';
          ownerKey = keyM[1];
        } else if (frames[frames.length - 1].kind === 'list') {
          tupleKind = 'key_tuple';
          ownerKey = frames[frames.length - 1].listKey || 'list';
        } else {
          const lineKeyM = lineBeforeParen.match(/^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:/);
          if (lineKeyM) ownerKey = lineKeyM[1];
        }
      }

      frames.push({ kind, openChar: '(', openOffset: i, callName, name: callName || ownerKey, tupleKind, ownerKey });
      i++;
      continue;
    }

    if (ch === ')') {
      if (frames.length > 1 && frames[frames.length - 1].openChar === '(') frames.pop();
      i++;
      continue;
    }

    if (ch === '[') {
      const before = source.slice(Math.max(0, i - 64), i);
      const keyMatch = before.match(/([A-Za-z_][A-Za-z0-9_]*)\s*:\s*$/);
      frames.push({
        kind: 'list',
        openChar: '[',
        openOffset: i,
        listKey: keyMatch ? keyMatch[1] : null,
        name: keyMatch ? keyMatch[1] : 'list',
      });
      i++;
      continue;
    }

    if (ch === ']') {
      if (frames.length > 1 && frames[frames.length - 1].openChar === '[') frames.pop();
      i++;
      continue;
    }

    if (/[A-Za-z_]/.test(ch)) {
      const s = i;
      while (i < safeCaret && /[A-Za-z0-9_]/.test(source[i])) i++;
      const top = frames[frames.length - 1];
      if (top.openChar === '{' || top.kind === 'root') {
        top.stmtTokens.push({ type: 'word', text: source.slice(s, i), start: s, end: i });
      }
      continue;
    }

    i++;
  }

  if (inLineComment || inBlockComment) {
    return {
      inComment: true,
      inString: false,
      frames,
      activeFrame: frames[frames.length - 1],
      mode: 'comment',
      breadcrumb: 'Comment',
      replaceStart: safeCaret,
      replaceEnd: safeCaret,
      prefix: '',
    };
  }

  // Enrich active brace / call frames with existing keys and `type:` hints
  const activeFrame = frames[frames.length - 1];
  const braceFrame = topBraceFrame();
  if (braceFrame.openChar === '{') {
    const info = scanFrameMembers(source, braceFrame.openOffset, '{', '}');
    braceFrame.existingKeys = info.keys;
    braceFrame.typeValue = info.typeValue;
  } else {
    braceFrame.existingKeys = new Set();
  }
  if (activeFrame.openChar === '(') {
    const info = scanFrameMembers(source, activeFrame.openOffset, '(', ')');
    activeFrame.existingKeys = info.keys;
  }

  // Determine exact position mode (key / value / call_key / call_value / list_item / stmt / param_rhs)
  const lineStart = source.lastIndexOf('\n', safeCaret - 1) + 1;
  const segStart = Math.max(lineStart, activeFrame.openOffset + 1);
  const segText = source.slice(segStart, safeCaret);
  let hasClosingQuoteAfter = false;

  let mode = 'stmt';
  let activeKey = null;
  let prefix = '';
  let replaceStart = safeCaret;
  let replaceEnd = safeCaret;
  let needsLeadingComma = false;

  if (inStr) {
    prefix = source.slice(strStart + 1, safeCaret);
    replaceStart = strStart + 1;
    const strEndInfo = analyzeStringReplaceEnd(source, safeCaret, prefix.length);
    replaceEnd = strEndInfo.replaceEnd;
    hasClosingQuoteAfter = strEndInfo.hasClosingQuoteAfter;
    const beforeStr = source.slice(Math.max(0, strStart - 80), strStart);
    const kvM = beforeStr.match(/([A-Za-z_][A-Za-z0-9_]*)\s*:\s*$/);
    if (activeFrame.kind === 'list') {
      mode = 'list_item';
      activeKey = activeFrame.listKey;
    } else if (kvM) {
      mode = (activeFrame.kind === 'call' || activeFrame.kind === 'setup_header' || activeFrame.kind === 'profile_header')
        ? 'call_value'
        : 'value';
      activeKey = kvM[1];
    } else {
      mode = 'string_other';
    }
  } else if (activeFrame.kind === 'tuple') {
    const insideBefore = source.slice(activeFrame.openOffset + 1, safeCaret);
    const closeIdx = source.indexOf(')', safeCaret);
    const afterInParen = closeIdx !== -1 ? source.slice(safeCaret, closeIdx) : '';

    if (activeFrame.tupleKind === 'material_hardness') {
      const numUnitM = insideBefore.match(/^\s*\d+(?:\.\d+)?\s+([A-Za-z ]*)$/);
      const numTightM = insideBefore.match(/^\s*\d+(?:\.\d+)?([A-Za-z]*)$/);
      const aheadUnitM = afterInParen.match(/^(Shore\s+D|HB|HRC|HRB|HV)\b/i);
      const aheadFullM = afterInParen.match(/^\d+(?:\.\d+)?\s*(?:Shore\s+D|HB|HRC|HRB|HV)?/i);

      if (numUnitM) {
        mode = 'hardness_unit';
        activeKey = 'hardness';
        prefix = numUnitM[1].trimStart();
        replaceStart = safeCaret - numUnitM[1].length;
        if (prefix.length === 0 && aheadUnitM) {
          replaceEnd = safeCaret + aheadUnitM[0].length;
        } else if (prefix.length > 0) {
          replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z]/);
        }
      } else if (numTightM) {
        mode = 'hardness_unit';
        activeKey = 'hardness';
        prefix = numTightM[1];
        replaceStart = safeCaret - prefix.length;
        if (prefix.length === 0 && aheadUnitM) {
          replaceEnd = safeCaret + aheadUnitM[0].length;
        } else if (prefix.length > 0) {
          replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z]/);
        }
      } else {
        mode = 'hardness_any';
        activeKey = 'hardness';
        const wm = insideBefore.match(/([A-Za-z0-9_]*)$/);
        prefix = wm ? wm[1] : '';
        replaceStart = safeCaret - prefix.length;
        if (prefix.length === 0 && aheadUnitM) {
          mode = 'hardness_unit';
          replaceEnd = safeCaret + aheadUnitM[0].length;
        } else if (prefix.length === 0 && aheadFullM && aheadFullM[0].length > 0) {
          replaceEnd = safeCaret + aheadFullM[0].length;
        } else if (prefix.length > 0) {
          replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
        }
      }
    } else {
      // safe_index, size, center, at, from/to/start, assert, or generic expression parens
      const afterComma = splitLastTopLevelSegment(insideBefore).fragment;
      const numUnitM = afterComma.match(/(?:^|[\s(,+-])\d+(?:\.\d+)?\s*([A-Za-z/%]*)$/);
      if (numUnitM) {
        mode = 'tuple_unit';
        activeKey = activeFrame.ownerKey;
        prefix = numUnitM[1];
        replaceStart = safeCaret - prefix.length;
        if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z/%]/);
      } else {
        const wm = afterComma.match(/([A-Za-z_][A-Za-z0-9_]*)$/);
        mode = 'tuple_expr';
        activeKey = activeFrame.ownerKey;
        prefix = wm ? wm[1] : '';
        replaceStart = safeCaret - prefix.length;
        if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
      }
    }
  } else if (activeFrame.kind === 'list') {
    const afterComma = splitLastTopLevelSegment(segText).fragment;
    const wm = afterComma.match(/([A-Za-z_][A-Za-z0-9_]*)$/);
    prefix = wm ? wm[1] : '';
    replaceStart = safeCaret - prefix.length;
    replaceEnd = prefix.length > 0 ? computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/) : safeCaret;
    mode = 'list_item';
    activeKey = activeFrame.listKey;
  } else if (activeFrame.kind === 'call' || activeFrame.kind === 'setup_header' || activeFrame.kind === 'profile_header') {
    // Find text after last top-level ',' inside this paren frame
    const rawInside = source.slice(activeFrame.openOffset + 1, safeCaret);
    const argFrag = splitLastTopLevelSegment(rawInside).fragment;
    const parsed = parseFieldFragment(argFrag, safeCaret, source, { isCall: true });
    mode = parsed.mode;
    activeKey = parsed.activeKey;
    prefix = parsed.prefix;
    replaceStart = parsed.replaceStart;
    replaceEnd = parsed.replaceEnd;
    needsLeadingComma = parsed.needsLeadingComma;
  } else if (activeFrame.kind === 'params') {
    const eqIdx = segText.indexOf('=');
    if (eqIdx !== -1) {
      const rhs = segText.slice(eqIdx + 1);
      const wm = rhs.match(/([A-Za-z_][A-Za-z0-9_]*)$/);
      mode = 'param_rhs';
      prefix = wm ? wm[1] : '';
      replaceStart = safeCaret - prefix.length;
      if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
    } else {
      const wm = segText.match(/^\s*([A-Za-z_][A-Za-z0-9_]*)$/);
      mode = 'stmt';
      prefix = wm ? wm[1] : '';
      replaceStart = safeCaret - prefix.length;
      if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
    }
  } else if (activeFrame.kind === 'contour' || activeFrame.kind === 'profile') {
    const trimmed = segText.trimStart();
    const stmtM = trimmed.match(/^(rect|circle|slot|polygon|start|line|arc|arc_cw|arc_ccw)\b(.*)$/);
    if (stmtM && stmtM[2].length > 0) {
      const tail = stmtM[2];
      const numUnitM = tail.match(/(?:^|[\s,:])[-+]?\d+(?:\.\d+)?\s*([A-Za-z/%]*)$/);
      const kvM = tail.match(/([A-Za-z_][A-Za-z0-9_]*)\s*:\s*([A-Za-z0-9_+-]*)$/);
      if (numUnitM) {
        mode = 'unit';
        activeKey = stmtM[1];
        prefix = numUnitM[1];
        replaceStart = safeCaret - prefix.length;
        if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z/%]/);
      } else if (kvM) {
        mode = 'value';
        activeKey = kvM[1];
        prefix = kvM[2];
        replaceStart = safeCaret - prefix.length;
        if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
      } else {
        const wm = tail.match(/([A-Za-z_][A-Za-z0-9_]*)$/);
        mode = 'inline_key';
        activeKey = stmtM[1];
        prefix = wm ? wm[1] : '';
        replaceStart = safeCaret - prefix.length;
        if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
      }
    } else {
      const wm = segText.match(/^\s*([A-Za-z_][A-Za-z0-9_]*)$/);
      mode = 'stmt';
      prefix = wm ? wm[1] : '';
      replaceStart = safeCaret - prefix.length;
      if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
    }
  } else if (['program', 'machine', 'stock', 'tool', 'workholding', 'datum', 'safety', 'defaults', 'op'].includes(activeFrame.kind)) {
    const fieldFrag = splitLastTopLevelSegment(segText).fragment;
    const parsed = parseFieldFragment(fieldFrag, safeCaret, source, { isCall: false });
    mode = parsed.mode;
    activeKey = parsed.activeKey;
    prefix = parsed.prefix;
    replaceStart = parsed.replaceStart;
    replaceEnd = parsed.replaceEnd;
    needsLeadingComma = parsed.needsLeadingComma;
  } else {
    // root, tools, setup, step, work_plane, macro, apply, for
    const toolsRefM = activeFrame.kind === 'tools'
      ? segText.match(/^\s*(referenced)\s*:\s*([A-Za-z0-9_]*)$/)
      : null;
    if (toolsRefM) {
      mode = 'value';
      activeKey = toolsRefM[1];
      prefix = toolsRefM[2];
      replaceStart = safeCaret - prefix.length;
      if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
    } else {
      const multiM = segText.match(/(?:^|[\s;{}])((?:apply|clearnc|tool)\s+[A-Za-z0-9_]*)$/);
      if (multiM) {
        mode = 'stmt';
        prefix = multiM[1];
        replaceStart = safeCaret - prefix.length;
        replaceEnd = /[A-Za-z0-9_]$/.test(prefix)
          ? computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/)
          : safeCaret;
      } else {
        const wm = segText.match(/([A-Za-z_][A-Za-z0-9_]*)$/);
        mode = 'stmt';
        prefix = wm ? wm[1] : '';
        replaceStart = safeCaret - prefix.length;
        if (prefix.length > 0) replaceEnd = computeTokenTailEnd(source, safeCaret, /[A-Za-z0-9_]/);
      }
    }
  }

  // Build readable breadcrumb
  const crumbs = [];
  for (const f of frames) {
    if (f.kind === 'root') continue;
    if (f.kind === 'tuple') {
      if (f.tupleKind === 'material_hardness') crumbs.push('material › hardness');
      else if (f.tupleKind === 'assert') crumbs.push('assert(…)');
      else if (f.ownerKey) crumbs.push(`${f.ownerKey}(…)`);
      else crumbs.push('(…)');
      continue;
    }
    if (f.kind === 'setup_header') { crumbs.push('setup(…)'); continue; }
    if (f.kind === 'profile_header') { crumbs.push('profile(…)'); continue; }
    if (f.kind === 'macro_header') { crumbs.push('macro(…)'); continue; }
    if (f.kind === 'call') { crumbs.push(`${f.callName}(…)`); continue; }
    if (f.kind === 'list') { crumbs.push(`${f.listKey || 'list'}[…]`); continue; }
    if (f.kind === 'op') { crumbs.push(f.opName || 'op'); continue; }
    if (f.kind === 'tool' && f.name) { crumbs.push(`tool ${f.name}`); continue; }
    crumbs.push(f.kind);
  }
  if (activeKey && (mode === 'value' || mode === 'call_value' || mode === 'unit')) {
    crumbs.push(`${activeKey}:`);
  }
  const breadcrumb = crumbs.length > 0 ? crumbs.join(' › ') : 'root';

  return {
    inComment: false,
    inString: inStr,
    hasClosingQuoteAfter,
    needsLeadingComma,
    segStart,
    frames,
    activeFrame,
    braceFrame,
    mode,
    activeKey,
    prefix,
    replaceStart,
    replaceEnd,
    breadcrumb,
  };
}

/* ===== COMPLETION BUILDERS ===== */

function filterAndRank(items, prefix) {
  const q = (prefix || '').toLowerCase();
  const filtered = q
    ? items.filter((it) =>
      it.name.toLowerCase().includes(q) ||
      (it.rawValue && it.rawValue.toLowerCase().includes(q)) ||
      (it.keywords && it.keywords.toLowerCase().includes(q))
    )
    : items.slice();

  if (!q) return filtered;
  return filtered.sort((a, b) => {
    const aNorm = (a.rawValue || a.name).replace(/^"/, '').toLowerCase();
    const bNorm = (b.rawValue || b.name).replace(/^"/, '').toLowerCase();
    const aExact = aNorm === q ? 0 : 1;
    const bExact = bNorm === q ? 0 : 1;
    if (aExact !== bExact) return aExact - bExact;
    const aStart = (aNorm.startsWith(q) || a.name.toLowerCase().startsWith(q)) ? 0 : 1;
    const bStart = (bNorm.startsWith(q) || b.name.toLowerCase().startsWith(q)) ? 0 : 1;
    if (aStart !== bStart) return aStart - bStart;
    return 0;
  });
}

function makeFieldItems(fieldDefs, existingKeys) {
  const unsetReq = [];
  const unsetOpt = [];
  const alreadySet = [];

  for (const f of fieldDefs) {
    const isSet = existingKeys?.has(f.name);
    const item = {
      kind: 'field',
      name: f.name,
      badge: isSet ? '✓ set' : (f.required ? 'required' : 'optional'),
      isSet: Boolean(isSet),
      description: f.desc || f.description || '',
      defaultVal: f.defaultVal ?? f.default_value ?? '',
      triggerValues: Boolean(f.triggerValues),
      insertText: f.triggerValues ? `${f.name}: ` : `${f.name}: ${f.defaultVal ?? f.default_value ?? ''}`,
    };
    if (isSet) alreadySet.push(item);
    else if (f.required) unsetReq.push(item);
    else unsetOpt.push(item);
  }
  return [...unsetReq, ...unsetOpt, ...alreadySet];
}

function liveSymbolItems(kind, ctx, inQuotes = false) {
  const wrapStr = (s) => (inQuotes ? s : `"${s}"`);
  if (kind === 'datumTag') {
    return (ctx?.datumTags || []).map((t) => ({
      kind: 'symbol',
      name: wrapStr(t),
      rawValue: t,
      badge: 'datum_tag',
      description: 'Published cross-setup datum tag',
    }));
  }
  if (kind === 'contour') {
    return (ctx?.contours || []).map((c) => ({
      kind: 'symbol',
      name: c,
      badge: 'contour',
      description: 'Declared 2D milling contour',
    }));
  }
  if (kind === 'profile') {
    return (ctx?.profiles || []).map((p) => ({
      kind: 'symbol',
      name: p,
      badge: 'profile',
      description: 'Declared lathe profile',
    }));
  }
  if (kind === 'clamp') {
    return (ctx?.clamps || []).map((c) => ({
      kind: 'symbol',
      name: wrapStr(c),
      rawValue: c,
      badge: 'clamp',
      description: 'Declared fixture clamp name',
    }));
  }
  if (kind === 'pin') {
    return (ctx?.pins || []).map((p) => ({
      kind: 'symbol',
      name: wrapStr(p),
      rawValue: p,
      badge: 'pin',
      description: 'Declared dowel pin name',
    }));
  }
  if (kind === 'tool' || kind === 'probe_tool') {
    const tools = (ctx?.tools || []).slice();
    if (kind === 'probe_tool') {
      tools.sort((a, b) => (a.type === 'touch_probe' ? 0 : 1) - (b.type === 'touch_probe' ? 0 : 1));
    }
    return tools.map((t) => ({
      kind: 'symbol',
      name: t.name,
      badge: t.type,
      description: `Declared tool (${t.type})`,
    }));
  }
  if (kind === 'param') {
    return (ctx?.params || []).map((p) => ({
      kind: 'param',
      name: p,
      badge: 'param',
      description: 'Declared program parameter',
    }));
  }
  return [];
}

const MILLING_MULTI_TOOL_TYPES = new Set([
  'face_mill',
  'flat_end_mill',
  'bull_end_mill',
  'ball_end_mill',
]);

function getMillingToolListCompletions(ctx) {
  const millingTools = (ctx?.tools || []).filter((t) => MILLING_MULTI_TOOL_TYPES.has(t.type));
  const listNames = millingTools.length > 0
    ? millingTools.map((t) => t.name)
    : ['rough_12', 'finish_6'];
  const listSnippet = `[${listNames.join(', ')}]`;
  return [
    {
      kind: 'choice',
      name: 'auto',
      badge: 'auto',
      description: 'Automatically pick the fastest safe combination from all compatible milling tools in this program',
    },
    {
      kind: 'choice',
      name: listSnippet,
      rawValue: listSnippet,
      insertText: listSnippet,
      badge: 'tool list',
      description:
        millingTools.length > 0
          ? `Explicit milling tool list populated from this program (${millingTools.length} compatible milling tool${millingTools.length === 1 ? '' : 's'})`
          : 'Explicit list of milling tools for multi-tool material removal',
    },
  ];
}

function getContourValueCompletions(ctx, inQuotes = false, { preferList = false } = {}) {
  const singles = liveSymbolItems('contour', ctx, inQuotes);
  const contours = Array.isArray(ctx?.contours) ? ctx.contours : [];
  const listNames = contours.length >= 2
    ? contours
    : contours.length === 1
      ? [contours[0]]
      : ['c1', 'c2'];
  const listSnippet = `[${listNames.join(', ')}]`;
  const listItem = {
    kind: 'choice',
    name: listSnippet,
    rawValue: listSnippet,
    insertText: listSnippet,
    badge: 'contour list',
    description:
      contours.length >= 2
        ? `Multi-contour list populated from this program (${contours.length} declared contours)`
        : 'Multi-contour list [c1, c2, ...] to machine multiple contours in one operation',
  };
  return preferList ? [listItem, ...singles] : [...singles, listItem];
}

/**
 * Scan top-level identifiers already present inside a `[...]` list starting at `openOffset`,
 * excluding the token currently being typed/replaced at `[replaceStart, replaceEnd]`.
 * Works across single-line, multi-line, closed `]`, and unclosed `[` lists while skipping
 * comments, strings, nested delimiters, and following `key:` parameters.
 */
function collectExistingListIdentifiers(source, openOffset, replaceStart, replaceEnd) {
  const existing = new Set();
  if (!source || openOffset < 0 || openOffset >= source.length) return existing;

  const n = source.length;
  let i = openOffset + 1;
  let depth = 0;
  let inStr = false;
  let inLineComment = false;
  let inBlockComment = false;

  while (i < n) {
    const ch = source[i];
    const next = source[i + 1];

    if (inLineComment) {
      if (ch === '\n') inLineComment = false;
      i++;
      continue;
    }
    if (inBlockComment) {
      if (ch === '*' && next === '/') { inBlockComment = false; i += 2; continue; }
      i++;
      continue;
    }
    if (inStr) {
      if (ch === '\\') { i += 2; continue; }
      if (ch === '"') inStr = false;
      i++;
      continue;
    }

    if (ch === '/' && next === '/') { inLineComment = true; i += 2; continue; }
    if (ch === '/' && next === '*') { inBlockComment = true; i += 2; continue; }
    if (ch === '"') { inStr = true; i++; continue; }

    if (depth === 0 && (ch === ']' || ch === '}')) break;
    if (ch === '[' || ch === '(' || ch === '{') { depth++; i++; continue; }
    if (ch === ']' || ch === ')' || ch === '}') { depth = Math.max(0, depth - 1); i++; continue; }

    if (depth === 0 && /[A-Za-z_]/.test(ch)) {
      const tokStart = i;
      while (i < n && /[A-Za-z0-9_]/.test(source[i])) i++;
      const tokEnd = i;

      // Guard unclosed `[` from bleeding into a subsequent `key: value` parameter
      let j = i;
      while (j < n && (source[j] === ' ' || source[j] === '\t')) j++;
      if (j < n && source[j] === ':' && source[j + 1] !== ':') break;

      const overlapsActive =
        replaceStart === replaceEnd
          ? (tokStart <= replaceStart && replaceStart <= tokEnd)
          : (tokStart < replaceEnd && tokEnd > replaceStart);
      if (!overlapsActive) {
        existing.add(source.slice(tokStart, tokEnd));
      }
      continue;
    }

    i++;
  }

  return existing;
}

const PRE_MACHINED_FACE_ITEMS = [
  { name: 'left', badge: '-X face', description: 'Left (-X / x_min) workpiece wall already machined', aliases: ['left', 'x_min'] },
  { name: 'right', badge: '+X face', description: 'Right (+X / x_max) workpiece wall already machined', aliases: ['right', 'x_max'] },
  { name: 'front', badge: '-Y face', description: 'Front (-Y / y_min) workpiece wall already machined', aliases: ['front', 'y_min'] },
  { name: 'rear', badge: '+Y face', description: 'Rear (+Y / back / y_max) workpiece wall already machined', aliases: ['rear', 'back', 'y_max'] },
  { name: 'top', badge: '+Z face', description: 'Top (+Z / z_max) workpiece face already machined', aliases: ['top', 'z_max'] },
  { name: 'bottom', badge: '-Z face', description: 'Bottom (-Z / z_min) workpiece face already machined', aliases: ['bottom', 'z_min'] },
];

function getPreMachinedValueItems() {
  return [
    { kind: 'choice', name: 'all', badge: 'faces', description: 'All 6 workpiece faces already machined (pre-squared blank)' },
    { kind: 'choice', name: '[left, front]', badge: 'faces', description: 'Pre-machined left (-X) and front (-Y) datum walls' },
    { kind: 'choice', name: 'xy', badge: 'faces', description: 'All 4 perimeter walls pre-machined (left, right, front, rear)' },
    { kind: 'choice', name: 'true', badge: 'bool', description: 'All 6 workpiece faces already machined (alias for all)' },
    ...PRE_MACHINED_FACE_ITEMS.map(({ name, badge, description }) => ({
      kind: 'choice',
      name,
      badge,
      description,
    })),
  ];
}

function getValueItemsForScope(scopeKind, key, ctx, schema, inQuotes, opName = null) {
  const wrapStr = (s) => (inQuotes ? s : `"${s}"`);
  const flavor = ctx?.flavor || 'mill_3axis';

  // Program block
  if (scopeKind === 'program') {
    if (key === 'flavor') {
      return [
        { kind: 'choice', name: 'mill_3axis', badge: 'flavor', description: '3-Axis vertical milling (VMC)' },
        { kind: 'choice', name: 'mill_5axis', badge: 'flavor', description: '5-Axis milling (3+2 indexed & simultaneous RTCP)' },
        { kind: 'choice', name: 'mill_turn', badge: 'flavor', description: 'Multi-tasking Mill-Turn (Mazak INTEGREX B/C + Sub-Spindle)' },
        { kind: 'choice', name: 'lathe', badge: 'flavor', description: '2-Axis CNC turning center (Lathe)' },
      ];
    }
    if (key === 'units') {
      return [{ kind: 'choice', name: 'mm', badge: 'units', description: 'Metric millimeters' }];
    }
    if (key === 'material') {
      return MATERIAL_PRESETS.map((m) => ({
        kind: 'choice',
        name: inQuotes ? m.alloy : `"${m.alloy}" (${m.hardness})`,
        insertText: inQuotes ? m.alloy : `"${m.alloy}" (${m.hardness})`,
        rawValue: m.alloy,
        badge: m.hardness,
        description: m.desc,
      }));
    }
    if (key === 'author') {
      return [
        { kind: 'choice', name: 'auto_cam', badge: 'author', description: 'Automated CAM generator' },
        { kind: 'choice', name: 'engineer', badge: 'author', description: 'Manufacturing / CNC engineer' },
        { kind: 'choice', name: 'operator', badge: 'author', description: 'Shop-floor CNC operator' },
      ];
    }
    if (key === 'tool_order') {
      return [
        { kind: 'choice', name: 'batched', badge: 'order', description: 'Dependency-safe tool batching to minimize tool changes (default)' },
        { kind: 'choice', name: 'strict', badge: 'order', description: 'Preserve exact written feature-by-feature step order' },
      ];
    }
  }

  // Machine block (5-axis / Mill-Turn)
  if (scopeKind === 'machine') {
    if (key === 'kinematics') {
      return [
        { kind: 'choice', name: 'trunnion_ac', badge: '5-axis', description: 'A-tilt + C-rotary table trunnion (Haas UMC / Mazak / Fanuc)' },
        { kind: 'choice', name: 'trunnion_bc', badge: '5-axis', description: 'B-tilt + C-rotary table trunnion' },
        { kind: 'choice', name: 'head_table_bc', badge: '5-axis', description: 'B-swivel spindle head + C-rotary table' },
        { kind: 'choice', name: 'integrex_mill_turn_bc', badge: 'mill-turn', description: 'Mazak INTEGREX i-200ST horizontal Z-spindle + B-axis head + sub-spindle' },
      ];
    }
    if (key === 'has_sub_spindle') {
      return ['true', 'false'].map((v) => ({ kind: 'choice', name: v, badge: 'bool', description: `Sub-spindle active: ${v}` }));
    }
    return liveSymbolItems('param', ctx, inQuotes);
  }

  // Stock block
  if (scopeKind === 'stock') {
    if (key === 'form') {
      const vals = flavor === 'lathe' || flavor === 'mill_turn'
        ? ['round_bar', 'hex_bar', 'bar', 'tube']
        : flavor === 'mill_5axis'
          ? ['block', 'dovetail_block', 'cylinder', 'tube', 'near_net_shape']
          : ['block', 'cylinder', 'tube', 'dovetail_block', 'near_net_shape'];
      return vals.map((v) => ({ kind: 'choice', name: v, badge: 'form', description: `Raw stock form: ${v}` }));
    }
    if (key === 'axis') {
      return ['z', 'x', 'y'].map((v) => ({ kind: 'choice', name: v, badge: 'axis', description: `Cylinder/tube axis: ${v}` }));
    }
    if (key === 'orientation') {
      return ['top_up', 'flipped_x', 'flipped_y'].map((v) => ({
        kind: 'choice', name: v, badge: 'orientation', description: `Stock orientation: ${v}`,
      }));
    }
    if (key === 'pre_machined') {
      return getPreMachinedValueItems();
    }
    return liveSymbolItems('param', ctx, inQuotes);
  }

  // Tool block
  if (scopeKind === 'tool') {
    if (key === 'type') {
      const list = flavor === 'lathe' ? TOOL_TYPES_LATHE : TOOL_TYPES_MILL;
      return list.map((t) => ({ kind: 'choice', name: t.name, badge: 'tool type', description: t.desc }));
    }
    if (key === 'form') {
      const forms = [
        { v: 'ISO_60', desc: 'ISO 60° Metric thread profile (M-series)' },
        { v: 'UN_60', desc: 'Unified 60° thread profile (UNC/UNF)' },
        { v: 'BSW_55', desc: 'Whitworth / BSP 55° thread profile' },
        { v: 'ACME_29', desc: '29° ACME trapezoidal power thread' },
        { v: 'TR_30', desc: 'ISO 30° Metric trapezoidal thread' },
      ];
      return forms.map((f) => ({
        kind: 'choice',
        name: inQuotes ? f.v : `"${f.v}"`,
        badge: 'thread form',
        description: f.desc,
      }));
    }
    if (key === 'pitch_range') {
      return [
        { v: '0.5mm..1.5mm', desc: 'Fine-pitch partial-profile threading insert' },
        { v: '1.0mm..3.0mm', desc: 'General-purpose partial-profile metric threading insert (AG60)' },
        { v: '1.5mm..3.0mm', desc: 'Medium/coarse-pitch metric threading insert' },
        { v: '2.0mm..4.0mm', desc: 'Heavy coarse-pitch metric threading insert' },
      ].map((p) => ({ kind: 'choice', name: p.v, badge: 'range', description: p.desc }));
    }
    if (key === 'hand') {
      return ['right', 'left', 'neutral'].map((v) => ({ kind: 'choice', name: v, badge: 'hand', description: `Cutting hand: ${v}` }));
    }
    if (key === 'tip_direction') {
      return [
        { v: '3', desc: 'Quadrant 3 — Right-hand OD turning (standard)' },
        { v: '2', desc: 'Quadrant 2 — Right-hand ID boring (standard)' },
        { v: '4', desc: 'Quadrant 4 — Left-hand OD turning' },
        { v: '1', desc: 'Quadrant 1 — Left-hand ID boring' },
        { v: '8', desc: 'Quadrant 8 — Neutral OD grooving/threading' },
        { v: '6', desc: 'Quadrant 6 — Neutral ID grooving/threading' },
      ].map((q) => ({ kind: 'choice', name: q.v, badge: 'ISO tip', description: q.desc }));
    }
    if (key === 'nose_comp' || key === 'center_cutting' || key === 'referenced') {
      return ['false', 'true'].map((v) => ({
        kind: 'choice',
        name: v,
        badge: 'bool',
        description:
          key === 'referenced'
            ? (v === 'false'
                ? 'Unreferenced tool — auto-generate companion one-time Tool Setup G-code program'
                : 'Tool offset is already taught in the controller (default)')
            : key === 'nose_comp'
              ? `G40 imaginary-tip nose compensation: ${v}`
              : `Center-cutting plunge capable: ${v}`,
      }));
    }
    if (key === 'ref_edge') {
      return ['front_edge', 'back_edge', 'center'].map((v) => ({ kind: 'choice', name: v, badge: 'ref edge', description: `Blade touch-off reference edge: ${v}` }));
    }
    if (key === 'comp_mode') {
      return ['toolpath', 'wear', 'controller'].map((v) => ({ kind: 'choice', name: v, badge: 'comp mode', description: `Compensation mode: ${v}` }));
    }
    if (key === 'mounting') {
      return ['inverted', 'upright'].map((v) => ({ kind: 'choice', name: v, badge: 'mounting', description: `Turret insert mounting: ${v}` }));
    }
    if (key === 'material') {
      return ['carbide', 'coated_carbide', 'hss', 'hss_oxide', 'hss_co', 'cobalt', 'indexable', 'ceramic'].map((v) => ({ kind: 'choice', name: v, badge: 'substrate', description: `Tool substrate: ${v}` }));
    }
    if (key === 'probe_protocol') {
      const protos = [
        { v: 'auto', desc: 'Automatically match target CNC controller probe dialect (default)' },
        { v: 'renishaw', desc: 'Renishaw Inspection Plus macros (G65 P9810 / P9811 / P9814)' },
        { v: 'mitsubishi', desc: 'Mitsubishi M80 / M700 probing cycles' },
        { v: 'fanuc', desc: 'Fanuc Macro B probing cycles' },
        { v: 'haas', desc: 'Haas WIPS / Renishaw probing macros' },
        { v: 'heidenhain', desc: 'Heidenhain TCH PROBE native cycles' },
        { v: 'siemens', desc: 'Siemens Sinumerik CYCLE977 / CYCLE978 cycles' },
      ];
      return protos.map((pr) => ({
        kind: 'choice',
        name: wrapStr(pr.v),
        rawValue: pr.v,
        badge: 'protocol',
        description: pr.desc,
      }));
    }
    if (key === 'coolant_type') {
      return [
        { v: 'tsc', desc: 'Through-spindle / internal coolant (recommended for indexable U-drills)' },
        { v: 'external', desc: 'External flood coolant nozzles' },
        { v: 'mql', desc: 'Minimum quantity lubrication mist' },
        { v: 'air', desc: 'Compressed air blast' },
        { v: 'dry', desc: 'Dry machining (no coolant)' },
      ].map((c) => ({ kind: 'choice', name: c.v, badge: 'coolant', description: c.desc }));
    }
    return liveSymbolItems('param', ctx, inQuotes);
  }

  // Workholding block
  if (scopeKind === 'workholding') {
    if (key === 'type') {
      return [
        { kind: 'choice', name: 'dovetail_vise', badge: '5-axis', description: '5-axis dovetail workholding vise gripping bottom dovetail stub' },
        { kind: 'choice', name: 'five_axis_vise', badge: '5-axis', description: 'Self-centering 5-axis precision riser vise' },
        { kind: 'choice', name: 'riser', badge: '5-axis', description: '5-axis pedestal riser block on trunnion platter' },
        { kind: 'choice', name: 'pyramid', badge: '5-axis', description: '5-axis multi-part pyramid fixture' },
        { kind: 'choice', name: 'zero_point_chuck', badge: '5-axis', description: 'Pneumatic zero-point clamping chuck' },
        { kind: 'choice', name: 'vise', badge: 'fixture', description: 'Hard precision machine vise with parallels' },
        { kind: 'choice', name: 'strap_clamps', badge: 'fixture', description: 'Table strap clamps with keep-out zones' },
        { kind: 'choice', name: 'toe_clamps', badge: 'fixture', description: 'Low-profile end toe clamps leaving sidewalls open' },
        { kind: 'choice', name: 'dowel_subplate', badge: 'fixture', description: 'Grid fixture subplate with ground steel dowel pins' },
        { kind: 'choice', name: 'soft_jaws', badge: 'fixture', description: 'Custom stepped soft jaws cradling Op 1 contour' },
        { kind: 'choice', name: 'vise_v_block', badge: 'fixture', description: 'Vise with V-block for round stock' },
      ];
    }
    if (key === 'chuck' || key === 'main_chuck') {
      return ['hard_3jaw', 'soft_3jaw', 'three_jaw_hard', 'three_jaw_soft', 'collet_hex', 'collet_er32', 'collet_5c', 'four_jaw'].map((v) => ({
        kind: 'choice', name: v, badge: 'chuck', description: `Lathe chuck type: ${v}`,
      }));
    }
    if (key === 'workpiece') {
      return [
        { name: 'remaining_stock', desc: 'Continue machining the bar stub left behind after prior part_off (auto cumulative G52/TRANS)' },
        { name: 'parted', desc: 'Re-chuck or flip the parted-off component from the prior setup' },
        { name: 'stock', desc: 'Start fresh from raw bar stock' },
      ].map((w) => ({ kind: 'choice', name: w.name, badge: 'workpiece', description: w.desc }));
    }
    if (key === 'pause') {
      return [
        { name: 'm00', desc: 'Mandatory operator stop (M00) before setup (default)' },
        { name: 'm01', desc: 'Optional stop (M01) for remaining_stock — honors CNC OPT STOP switch' },
        { name: 'none', desc: 'No stop between remaining_stock setups — continuous multi-part bar run' },
      ].map((p) => ({ kind: 'choice', name: p.name, badge: 'pause', description: p.desc }));
    }
    if (key === 'flip') {
      const FLIP_CHOICES = [
        { v: 'flip_front_to_back', badge: '-Z up', desc: 'Roll top → bottom front-over-back (BOTTOM up; X stays, Front goes to Fixed Jaw)' },
        { v: 'flip_left_to_right', badge: '-Z up', desc: 'Flip top → bottom left-over-right like a book page (BOTTOM up; Back stays on Fixed Jaw, X flips)' },
        { v: 'stand_right_up', badge: '+X up', desc: 'Tilt block so Right side (+X) points up to spindle (Back stays on Fixed Jaw, Op 1 Top faces Left)' },
        { v: 'stand_left_up', badge: '-X up', desc: 'Tilt block so Left side (-X) points up to spindle (Back stays on Fixed Jaw, Op 1 Top faces Right)' },
        { v: 'stand_front_up', badge: '-Y up', desc: 'Tilt block so Front side (-Y) points up to spindle (Op 1 Top sits against Fixed Jaw, X stays)' },
        { v: 'stand_back_up', badge: '+Y up', desc: 'Tilt block so Back side (+Y) points up to spindle (Op 1 Bottom sits against Fixed Jaw, X stays)' },
        { v: 'none', badge: '+Z up', desc: 'Keep same orientation (+Z stays up, no rotation — e.g. reclamp or clamp swap)' },
        { v: 'turn_90_cw', badge: '+Z up', desc: 'Spin flat 90° clockwise on table (+Z stays up; Op 1 Left moves to Fixed Jaw)' },
        { v: 'turn_90_ccw', badge: '+Z up', desc: 'Spin flat 90° counter-clockwise on table (+Z stays up; Op 1 Right moves to Fixed Jaw)' },
        { v: 'turn_180', badge: '+Z up', desc: 'Spin flat 180° end-for-end in vise (+Z stays up; Op 1 Front moves to Fixed Jaw)' },
      ];
      return FLIP_CHOICES.map((c) => ({
        kind: 'choice',
        name: wrapStr(c.v),
        rawValue: c.v,
        badge: c.badge,
        description: c.desc,
      }));
    }
    if (key === 'pocket_shape') return liveSymbolItems('contour', ctx, inQuotes);
    if (key === 'tailstock') return ['true', 'false'].map((v) => ({ kind: 'choice', name: v, badge: 'bool', description: `Tailstock engaged: ${v}` }));
    if (key === 'keep_out' || key === 'toe_clamps') {
      return [{ kind: 'call', name: 'clamp', badge: 'fixture', insertText: 'clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)', description: 'Add fixture clamp keep-out zone' }];
    }
    if (key === 'risers' || key === 'parallels' || key === 'supports') {
      return getUnderSupportListItems(key);
    }
    if (key === 'stages') {
      return [UNDER_SUPPORT_ITEMS.stage];
    }
    if (key === 'pins') {
      return [{ kind: 'call', name: 'pin', badge: 'fixture', insertText: 'pin(name: "pin_a", at: (-30mm, 0mm), dia: 8mm, height: 14mm)', description: 'Add cylindrical dowel locating pin' }];
    }
    return liveSymbolItems('param', ctx, inQuotes);
  }

  // Datum block
  if (scopeKind === 'datum') {
    if (key === 'work_offset') {
      return ['G54', 'G55', 'G56', 'G57', 'G58', 'G59'].map((g) => ({
        kind: 'choice', name: wrapStr(g), rawValue: g, badge: 'offset', description: `Work coordinate system ${g}`,
      }));
    }
    if (key === 'corner') {
      const CORNER_CHOICES = [
        { v: 'front_left', desc: 'Front-Left (-X, -Y) corner — raw stock corner (Op 1) or finished-wall corner (Op 2 / pre_machined)' },
        { v: 'rear_left', desc: 'Rear-Left (-X, +Y) corner — fixed-jaw left corner' },
        { v: 'front_right', desc: 'Front-Right (+X, -Y) corner' },
        { v: 'rear_right', desc: 'Rear-Right (+X, +Y) corner — fixed-jaw right corner' },
        { v: 'bottom_left', desc: 'Alias for front_left (-X, -Y)' },
        { v: 'top_left', desc: 'Alias for rear_left (-X, +Y)' },
        { v: 'bottom_right', desc: 'Alias for front_right (+X, -Y)' },
        { v: 'top_right', desc: 'Alias for rear_right (+X, +Y)' },
      ];
      return CORNER_CHOICES.map((c) => ({
        kind: 'choice', name: c.v, badge: 'corner', description: c.desc,
      }));
    }
    if (key === 'x_zero') {
      const X_ZERO_CHOICES = [
        { v: 'stock_center', desc: 'X0 at raw stock X centerline (default)' },
        { v: 'stock_left', desc: 'X0 at raw stock left (-X) wall' },
        { v: 'stock_right', desc: 'X0 at raw stock right (+X) wall' },
        { v: 'part_left', desc: 'X0 at finished left (-X) part wall (prior setup or pre_machined)' },
        { v: 'part_right', desc: 'X0 at finished right (+X) part wall (prior setup or pre_machined)' },
        { v: 'part_center', desc: 'X0 at finished part X center' },
        { v: 'center', desc: 'X0 at workpiece centerline' },
        { v: 'datum_bore', desc: 'X0 at indicated datum bore center' },
        ...(flavor === 'lathe' || flavor === 'mill_turn'
          ? [{ v: 'op1_front_face', desc: 'X0 referenced to Op 1 front face (lathe / mill-turn)' }]
          : []),
      ];
      return X_ZERO_CHOICES.map((c) => ({
        kind: 'choice', name: c.v, badge: 'x origin', description: c.desc,
      }));
    }
    if (key === 'y_zero') {
      const Y_ZERO_CHOICES = [
        { v: 'stock_center', desc: 'Y0 at raw stock Y centerline (default)' },
        { v: 'stock_front', desc: 'Y0 at raw stock front (-Y) wall' },
        { v: 'stock_rear', desc: 'Y0 at raw stock rear (+Y, fixed jaw) wall' },
        { v: 'part_front', desc: 'Y0 at finished front (-Y) part wall (prior setup or pre_machined)' },
        { v: 'part_rear', desc: 'Y0 at finished rear (+Y, fixed jaw) part wall (prior setup or pre_machined)' },
        { v: 'part_center', desc: 'Y0 at finished part Y center' },
        { v: 'center', desc: 'Y0 at workpiece centerline' },
        { v: 'datum_bore', desc: 'Y0 at indicated datum bore center' },
        ...(flavor === 'mill_turn'
          ? [{ v: 'shaft_centerline', desc: 'Y0 on spindle / shaft centerline (mill-turn)' }]
          : []),
      ];
      return Y_ZERO_CHOICES.map((c) => ({
        kind: 'choice', name: c.v, badge: 'y origin', description: c.desc,
      }));
    }
    if (key === 'pre_machined') {
      return getPreMachinedValueItems();
    }
    if (key === 'pickup') {
      return [
        { kind: 'choice', name: 'edge_finder', badge: 'pickup', description: 'Standard edge-finder corner/edge pickup' },
        { kind: 'choice', name: 'probe', badge: 'pickup', description: '3D touch-probe corner/edge pickup' },
        { kind: 'choice', name: 'rough_visual', badge: 'pickup', description: 'Fast eyeballed Op 1 corner setup on generous raw stock (requires visual_margin clearance)' },
      ];
    }
    if (key === 'z_zero') {
      return ['finished_top', 'stock_top', 'finished_face', 'parallels', 'subplate_top', 'chuck_face'].map((v) => ({
        kind: 'choice', name: v, badge: 'z origin', description: `Z0 height reference: ${v}`,
      }));
    }
    if (key === 'z_shift') {
      return [
        { kind: 'choice', name: 'auto', badge: 'z_shift', description: 'Automatically accumulate cumulative G52 / TRANS work shift across remaining_stock setups (default)' },
        { kind: 'choice', name: 'manual', badge: 'z_shift', description: 'Suppress automatic work shift (operator uses manual bar-puller or separate work offset)' },
      ];
    }
    if (key === 'xy_from_datum' || key === 'z_from_datum') {
      return liveSymbolItems('datumTag', ctx, inQuotes);
    }
  }

  // Safety block
  if (scopeKind === 'safety') {
    if (key === 'cut_direction') {
      return [
        { kind: 'choice', name: 'climb', badge: 'milling', description: 'Climb milling (down-milling, preferred on CNC)' },
        { kind: 'choice', name: 'conventional', badge: 'milling', description: 'Conventional up-milling' },
      ];
    }
    if (key === 'tool_order') {
      return [
        { kind: 'choice', name: 'batched', badge: 'order', description: 'Dependency-safe tool batching to minimize tool changes (default)' },
        { kind: 'choice', name: 'strict', badge: 'order', description: 'Preserve exact written feature-by-feature step order' },
      ];
    }
    if (key === 'datum_pickup') {
      return [
        { kind: 'choice', name: 'auto', badge: 'pickup', description: 'Automatic: uses declared touch_probe if present, otherwise guided_macro (default)' },
        { kind: 'choice', name: 'guided_macro', badge: 'pickup', description: 'Controller guided jog & work-offset capture macro (#3006 / #5021-#5023 -> G10 L2)' },
        { kind: 'choice', name: 'manual', badge: 'pickup', description: 'Plain M00 manual operator datum pickup checklist (edge-finder / dial indicator)' },
        { kind: 'choice', name: 'probe', badge: 'pickup', description: 'Automated 3D touch-probe macro cycle (requires a declared type: touch_probe tool)' },
      ];
    }
    if (key === 'check_collisions' || key === 'optional_stop') {
      return ['true', 'false'].map((v) => ({ kind: 'choice', name: v, badge: 'bool', description: `${key}: ${v}` }));
    }
    return liveSymbolItems('param', ctx, inQuotes);
  }

  // Defaults block (program / setup / step defaults)
  if (scopeKind === 'defaults') {
    if (key === 'coolant') {
      return ['flood', 'through_spindle', 'mist', 'air', 'off'].map((v) => ({
        kind: 'choice', name: v, badge: 'coolant', description: `Default coolant delivery: ${v}`,
      }));
    }
    if (key === 'tool') return liveSymbolItems('tool', ctx, inQuotes);
    if (key === 'strategy') {
      return ['auto', 'concentric', 'conventional', 'trochoidal', 'adaptive', 'hem'].map((v) => ({
        kind: 'choice', name: v, badge: 'strategy', description: `Default clearing/facing strategy: ${v}`,
      }));
    }
    if (key === 'comp_mode') {
      const vals = flavor === 'lathe' ? ['cam', 'controller'] : ['cam', 'wear', 'controller'];
      return vals.map((v) => ({ kind: 'choice', name: v, badge: 'comp mode', description: `Default compensation mode: ${v}` }));
    }
    if (key === 'entry') {
      return [
        { kind: 'call', name: 'helix', badge: 'entry', insertText: 'helix(dia: 10mm, ramp: 3deg)', description: 'Helical ramp entry (recommended for pockets)' },
        { kind: 'call', name: 'ramp', badge: 'entry', insertText: 'ramp(angle: 3deg)', description: 'Linear zig-zag ramp entry' },
        { kind: 'choice', name: 'plunge', badge: 'entry', description: 'Direct vertical Z plunge (center-cutting tool required)' },
      ];
    }
    if (key === 'lead_in' || key === 'lead_out') {
      return [
        { kind: 'call', name: 'arc', badge: 'lead', insertText: 'arc(rad: 4mm)', description: 'Smooth tangential arc lead-in/out' },
        { kind: 'call', name: 'tangent', badge: 'lead', insertText: 'tangent(len: 5mm)', description: 'Straight tangential lead extension' },
        { kind: 'choice', name: 'none', badge: 'lead', description: 'No lead-in/out move' },
      ];
    }
    if (key === 'chip_thinning') {
      return ['true', 'false'].map((v) => ({ kind: 'choice', name: v, badge: 'bool', description: `Radial chip-thinning compensation: ${v}` }));
    }
    return liveSymbolItems('param', ctx, inQuotes);
  }

  // Contour inline values
  if (scopeKind === 'contour') {
    if (key === 'dir') {
      return ['ccw', 'cw'].map((v) => ({ kind: 'choice', name: v, badge: 'arc', description: `Arc direction: ${v}` }));
    }
    return [
      ...liveSymbolItems('param', ctx, inQuotes),
      { kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' },
    ];
  }

  // Operation block values
  if (scopeKind === 'op') {
    if (opName === 'locate_datum' || opName === 'datum_pickup') {
      if (key === 'method') {
        return [
          { kind: 'choice', name: 'auto', badge: 'pickup', description: 'Automatic: uses declared touch_probe if present, otherwise guided_macro (default)' },
          { kind: 'choice', name: 'guided_macro', badge: 'pickup', description: 'Controller guided jog & work-offset capture macro (#3006 / #5021-#5023 -> G10 L2)' },
          { kind: 'choice', name: 'manual', badge: 'pickup', description: 'Plain M00 manual operator datum pickup checklist (overrides declared probe for this op)' },
          { kind: 'choice', name: 'probe', badge: 'pickup', description: 'Automated 3D touch-probe cycle (requires a declared type: touch_probe tool)' },
        ];
      }
      if (key === 'probe_tool') return liveSymbolItems('probe_tool', ctx, inQuotes);
    }

    if (opName === 'locate_datum') {
      if (key === 'xy') return XY_LOCATOR_ITEMS.map((it) => ({ ...it, insertText: hydrateTemplate(it.insertText, ctx) }));
      if (key === 'rotation') return ROTATION_LOCATOR_ITEMS.map((it) => ({ ...it, insertText: hydrateTemplate(it.insertText, ctx) }));
      if (key === 'z') return Z_LOCATOR_ITEMS.map((it) => ({ ...it, insertText: hydrateTemplate(it.insertText, ctx) }));
      if (key === 'seed') return SEED_LOCATOR_ITEMS.map((it) => ({ ...it, insertText: hydrateTemplate(it.insertText, ctx) }));
      if (key === 'work_offset') {
        return ['G54', 'G55', 'G56', 'G57', 'G58', 'G59'].map((g) => ({
          kind: 'choice', name: wrapStr(g), rawValue: g, badge: 'offset', description: `Target work offset register ${g}`,
        }));
      }
      if (key === 'probe_tool') return liveSymbolItems('probe_tool', ctx, inQuotes);
      if (key === 'manual_method') {
        return ['dial_indicator_bore', 'vise_stop_and_edge_finder', 'two_hole_indicator_and_g68', 'dowel_pin_drop_in', 'soft_jaw_seat'].map((v) => ({
          kind: 'choice', name: v, badge: 'method', description: `Shop-floor manual pickup method: ${v}`,
        }));
      }
    }

    if (opName === 'reclamp') {
      if (key === 'action') {
        return [
          { kind: 'choice', name: 'reseat_on_finished_walls', badge: 'action', description: 'Open vise, wipe chips, re-seat on exposed Op 1 finished walls' },
          { kind: 'choice', name: 'flip', badge: 'action', description: 'Flip workpiece onto opposite side' },
          { kind: 'choice', name: 'clamp_swap', badge: 'action', description: 'Release specified strap/toe clamps and move to cleared zones' },
          { kind: 'choice', name: 'mount_on_pins', badge: 'action', description: 'Seat workpiece onto subplate locating dowel pins' },
        ];
      }
      if (key === 'seats') {
        const tag = ctx?.datumTags?.[0] || 'D_REAR_WALL';
        return [{ kind: 'call', name: 'seat', badge: 'seat', insertText: `seat(feature: "${tag}", against: fixed_jaw)`, description: 'Seat finished feature against vise jaw, stop, or pin' }];
      }
      if (key === 'release') return liveSymbolItems('clamp', ctx, inQuotes);
    }

    if (opName === 'face_mill' && key === 'strategy') {
      return [
        {
          kind: 'choice',
          name: 'auto',
          badge: 'strategy',
          description: 'Auto facing strategy: picks deep-flute HEM side-facing for solid endmills on deep cuts, or conventional shallow facing for face mills',
        },
        {
          kind: 'choice',
          name: 'conventional',
          badge: 'strategy',
          description: 'Conventional shallow facing: wide 65–75% radial step-over × shallow axial depth passes',
        },
        {
          kind: 'choice',
          name: 'hem',
          badge: 'strategy',
          description: 'Deep-flute side-facing for solid endmills: light 12–15% radial step-over × deep axial depth + chip thinning to spread flute wear',
        },
      ];
    }

    if (opName === 'profile_outside' && key === 'strategy') {
      return [
        {
          kind: 'choice',
          name: 'auto',
          badge: 'strategy',
          description: 'Automatically choose deep-flute HEM outside peel on thick radial stock, or clean contour finish on light skims',
        },
        {
          kind: 'choice',
          name: 'hem',
          badge: 'strategy',
          description: 'Deep-flute HEM outside-in peeling: light 10–14% radial step-over × deep axial depth + radial chip thinning to spread flute wear',
        },
        {
          kind: 'choice',
          name: 'conventional',
          badge: 'strategy',
          description: 'Traditional contour profiling with wider radial step-over and shallower axial passes',
        },
      ];
    }

    if (opName === 'profile_inside' && key === 'strategy') {
      return [
        {
          kind: 'choice',
          name: 'auto',
          badge: 'strategy',
          description: 'Automatically choose deep-flute HEM peeling on heavy radial stock, or clean contour finish on light skims',
        },
        {
          kind: 'choice',
          name: 'hem',
          badge: 'strategy',
          description: 'Deep-flute HEM profiling: light 10–14% radial step-over × deep axial depth + radial chip thinning to spread flute wear',
        },
        {
          kind: 'choice',
          name: 'conventional',
          badge: 'strategy',
          description: 'Traditional contour profiling with wider radial step-over and shallower axial passes',
        },
      ];
    }

    if (key === 'tools' && (opName === 'pocket' || opName === 'level_rough' || opName === 'profile_outside')) {
      return getMillingToolListCompletions(ctx);
    }
    if (key === 'optimize' && (opName === 'pocket' || opName === 'level_rough' || opName === 'profile_outside')) {
      return [
        {
          kind: 'choice',
          name: 'balanced',
          badge: 'recommended',
          description: 'Recommended: fastest total cycle time while preferring indexable face mills on wide open slabs to save endmill wear',
        },
        {
          kind: 'choice',
          name: 'fastest',
          badge: 'policy',
          description: 'Minimize total cycle time including tool changes',
        },
        {
          kind: 'choice',
          name: 'tool_life',
          badge: 'policy',
          description: 'Maximize indexable face-mill usage to reduce solid-carbide endmill wear',
        },
      ];
    }
    if (key === 'finish' && (opName === 'pocket' || opName === 'level_rough' || opName === 'profile_outside')) {
      return [
        {
          kind: 'choice',
          name: 'true',
          badge: 'bool',
          description: 'Auto-emit a final wall/floor finish pass after multi-tool roughing using the smallest dispatched end mill',
        },
        {
          kind: 'choice',
          name: 'false',
          badge: 'bool',
          description: 'Leave roughing stock allowance without an automatic finish pass (default)',
        },
      ];
    }
    if (key === 'chip_thinning') {
      return [
        {
          kind: 'choice',
          name: 'true',
          badge: 'bool',
          description: 'Enable radial chip-thinning (RCT) feed compensation when ae < 50% D (default)',
        },
        {
          kind: 'choice',
          name: 'false',
          badge: 'bool',
          description: 'Disable radial chip-thinning (RCT) feed boost and use programmed feed directly',
        },
      ];
    }

    if (key === 'work_offset') {
      return ['G54', 'G55', 'G56', 'G57', 'G58', 'G59'].map((g) => ({
        kind: 'choice', name: wrapStr(g), rawValue: g, badge: 'offset', description: `Work coordinate register ${g}`,
      }));
    }
    if (key === 'coolant') {
      return ['flood', 'through_spindle', 'mist', 'air', 'off'].map((v) => ({ kind: 'choice', name: v, badge: 'coolant', description: `Coolant delivery: ${v}` }));
    }
    if (key === 'entry') {
      return [
        { kind: 'call', name: 'helix', badge: 'entry', insertText: 'helix(dia: 10mm, ramp: 3deg)', description: 'Helical ramp entry (recommended for pockets)' },
        { kind: 'call', name: 'ramp', badge: 'entry', insertText: 'ramp(angle: 3deg)', description: 'Linear zig-zag ramp entry' },
        { kind: 'choice', name: 'plunge', badge: 'entry', description: 'Direct vertical Z plunge (center-cutting tool required)' },
      ];
    }
    if (key === 'lead_in' || key === 'lead_out') {
      return [
        { kind: 'call', name: 'arc', badge: 'lead', insertText: 'arc(rad: 4mm)', description: 'Smooth tangential arc lead-in/out' },
        { kind: 'call', name: 'tangent', badge: 'lead', insertText: 'tangent(len: 5mm)', description: 'Straight tangential lead extension' },
        { kind: 'choice', name: 'none', badge: 'lead', description: 'No lead-in/out move' },
      ];
    }
    if (key === 'tool' || key === 'from_tool' || key === 'prev_tool') return liveSymbolItems('tool', ctx, inQuotes);
    if (key === 'probe_tool') return liveSymbolItems('probe_tool', ctx, inQuotes);
    if (key === 'contour' || key === 'boundary') return getContourValueCompletions(ctx, inQuotes, { preferList: false });
    if (key === 'contours' || key === 'boundaries') return getContourValueCompletions(ctx, inQuotes, { preferList: true });
    if (key === 'islands') return liveSymbolItems('contour', ctx, inQuotes);
    if (key === 'profile') return liveSymbolItems('profile', ctx, inQuotes);
    if (key === 'from_datum') return liveSymbolItems('datumTag', ctx, inQuotes);
    if (key === 'release' || key === 'release_clamps') return liveSymbolItems('clamp', ctx, inQuotes);

    const opSchema = findOperationSchema(schema, opName, flavor);
    const pr = opSchema?.params?.find((p) => p.name === key);
    if (pr) {
      if (Array.isArray(pr.choices) && pr.choices.length > 0) {
        return pr.choices.map((c) => ({ kind: 'choice', name: c, badge: key, description: pr.description || `Set ${key}: ${c}` }));
      }
      if (NUMERIC_UNIT_TYPES.has(pr.unit_type)) {
        return liveSymbolItems('param', ctx, inQuotes);
      }
    }
    if (key === 'side') {
      const vals = flavor === 'lathe' ? ['od', 'id', 'face'] : ['outside', 'inside'];
      return vals.map((v) => ({ kind: 'choice', name: v, badge: 'side', description: `Machining side: ${v}` }));
    }
  }

  return [];
}

function getCallValueItems(callName, key, ctx, inQuotes) {
  const schema = CALL_SCHEMAS[callName];
  const param = schema?.params?.find((p) => p.name === key);
  if (param) {
    if (param.sym) return liveSymbolItems(param.sym, ctx, inQuotes);
    if (Array.isArray(param.choices)) {
      return param.choices.map((c) => ({ kind: 'choice', name: c, badge: key, description: param.desc || `${key}: ${c}` }));
    }
  }
  // Fallback smart inference by argument name
  if (['datum', 'datum_a', 'datum_b', 'x_datum', 'y_datum', 'feature'].includes(key)) {
    return liveSymbolItems('datumTag', ctx, inQuotes);
  }
  if (key === 'contour') return liveSymbolItems('contour', ctx, inQuotes);
  if (key === 'against') {
    return ['fixed_jaw', 'vise_stop', 'dowel_pin', 'parallels', 'soft_jaw'].map((v) => ({
      kind: 'choice', name: v, badge: 'against', description: `Physical fixture contact: ${v}`,
    }));
  }
  if (key === 'origin') {
    return ['midpoint', 'hole_a', 'boss_a'].map((v) => ({
      kind: 'choice', name: v, badge: 'origin', description: `Two-feature XY origin: ${v}`,
    }));
  }
  if (key === 'corner') {
    return ['back_left', 'back_right', 'front_left', 'front_right'].map((v) => ({
      kind: 'choice', name: v, badge: 'corner', description: `Reference corner: ${v}`,
    }));
  }
  if (key === 'axis') {
    return ['x', 'y'].map((v) => ({ kind: 'choice', name: v, badge: 'axis', description: `Axis orientation: ${v}` }));
  }
  if (key === 'risers' || key === 'parallels' || key === 'supports') {
    return getUnderSupportListItems(key);
  }
  if (key === 'keep_out') {
    return [{ kind: 'call', name: 'clamp', badge: 'clamp', insertText: 'clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)', description: 'Add fixture clamp keep-out zone' }];
  }
  if (key === 'mirror') {
    return [
      { kind: 'choice', name: '[x]', badge: 'mirror', description: 'Mirror symmetrically across X (left & right pair)' },
      { kind: 'choice', name: '[y]', badge: 'mirror', description: 'Mirror symmetrically across Y (front & rear pair)' },
      { kind: 'choice', name: '[x, y]', badge: 'mirror', description: 'Mirror symmetrically across all 4 quadrants' },
    ];
  }
  return liveSymbolItems('param', ctx, inQuotes);
}

const UNIT_DESCS = {
  mm: 'Millimeters (linear / diameter / depth dimension)',
  rpm: 'Spindle rotational speed (rev/min)',
  'm/min': 'Constant surface cutting speed (CSS)',
  'mm/min': 'Linear feed rate (mill_3axis)',
  'mm/rev': 'Feed per spindle revolution (lathe)',
  'mm/tooth': 'Chip load feed per flute',
  deg: 'Angle in degrees',
  '%': 'Percentage of cutter diameter',
  rad: 'Radius value',
  dia: 'Diameter value',
};

function getUnitItemsForKey(key, opName, schema, flavor) {
  const k = (key || '').toLowerCase();
  const units = [];
  const addU = (u) => {
    const clean = u.trim();
    if (clean && !units.includes(clean)) units.push(clean);
  };

  if (opName && schema) {
    const opSchema = findOperationSchema(schema, opName, flavor);
    const pr = opSchema?.params?.find((p) => p.name === key);
    if (pr?.unit_type) {
      for (const part of String(pr.unit_type).split('|')) {
        const u = part.trim();
        if (UNIT_DESCS[u]) addU(u);
      }
    }
  }

  if (k === 'speed' || k === 'max_rpm' || k === 'max_spindle') {
    if (flavor === 'lathe') { addU('m/min'); addU('rpm'); }
    else { addU('rpm'); addU('m/min'); }
  } else if (k === 'feed' || k === 'plunge_feed' || k === 'max_feed') {
    if (flavor === 'lathe') { addU('mm/rev'); addU('mm/min'); }
    else { addU('mm/min'); addU('mm/tooth'); addU('mm/rev'); }
  } else if (k === 'step_over') {
    addU('%'); addU('mm');
  } else if (k.includes('angle') || k === 'ramp' || k.endsWith('_deg')) {
    addU('deg');
  } else {
    addU('mm');
  }

  return units.map((u) => ({
    kind: 'choice',
    name: u,
    badge: 'unit',
    description: UNIT_DESCS[u] || `Physical unit: ${u}`,
  }));
}

/* ===== MAIN PUBLIC API ===== */

/**
 * Return context-aware completions for ANY cursor position in ClearNC v1.
 */
export function getCompletionsAtCaret(source, caret, schema, programCtx, { forceAll = false, forceOpsOnly = false } = {}) {
  const ctx = programCtx || {
    flavor: 'mill_3axis',
    tools: [], profiles: [], contours: [], params: [], macros: [],
    datumTags: [], clamps: [], pins: [],
  };
  const flavor = ctx.flavor || 'mill_3axis';

  const scope = analyzeCursorScope(source, caret, schema, flavor);
  if (scope.inComment) {
    return { scope, title: 'Comment', items: [], replaceStart: caret, replaceEnd: caret };
  }

  // Optional direct "+ Insert Op" mode
  if (forceOpsOnly) {
    const ops = getOperationsForFlavor(schema, flavor).map((op) => ({
      kind: 'op',
      name: op.name,
      badge: op.category || op.flavor,
      description: op.summary,
      paramsPreview: (op.params || []).map((p) => p.name).join(', '),
      opSchema: op,
    }));
    const flvLabel = flavor === 'lathe' ? 'Lathe' : '3-Axis Mill';
    return {
      scope,
      title: `${flvLabel} Operations (${ops.length})`,
      items: filterAndRank(ops, scope.prefix),
      replaceStart: scope.replaceStart,
      replaceEnd: scope.replaceEnd,
    };
  }

  const { activeFrame, braceFrame, mode, activeKey, prefix, inString } = scope;
  let items = [];
  let title = `Context: ${scope.breadcrumb}`;

  // 0. Numeric + Unit position anywhere (e.g. speed: 4000 |, depth: 12|, feed: 800 |, step_over: 50|)
  if (mode === 'unit') {
    title = `Units for "${activeKey || 'value'}"`;
    items = getUnitItemsForKey(activeKey, braceFrame?.opName || null, schema, flavor);
  }

  // 0b. Unnamed parentheses / tuples: material hardness (95 HB), safe_index (dia ..., z ...), size/center/at, assert (...)
  else if (activeFrame.kind === 'tuple') {
    if (activeFrame.tupleKind === 'material_hardness') {
      title = 'Material Hardness (HB / HRC / HRB / HV / Shore D)';
      const unitItems = HARDNESS_UNITS.map((u) => ({
        kind: 'choice', name: u.name, badge: 'unit', description: u.desc,
      }));
      const presetItems = HARDNESS_PRESETS.map((p) => ({
        kind: 'choice', name: p.name, badge: 'hardness', description: p.desc,
      }));
      items = mode === 'hardness_unit' ? [...unitItems, ...presetItems] : [...presetItems, ...unitItems];

      // If Ctrl+Space invoked on an already-complete unit (e.g. `(95 HB|)`), show all units with current match first
      const exactHit = forceAll && prefix && unitItems.some((u) => u.name.toLowerCase() === prefix.toLowerCase());
      if (exactHit) {
        const sorted = items.slice().sort((a, b) => (
          (a.name.toLowerCase() === prefix.toLowerCase() ? 0 : 1) -
          (b.name.toLowerCase() === prefix.toLowerCase() ? 0 : 1)
        ));
        return { scope, title, items: sorted, replaceStart: scope.replaceStart, replaceEnd: scope.replaceEnd };
      }
    } else if (activeFrame.ownerKey === 'safe_index') {
      title = 'Lathe Safe Index (dia, z)';
      items = mode === 'tuple_unit'
        ? [{ kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' }]
        : [
          { kind: 'snippet', name: 'dia', badge: 'coord', insertText: 'dia 180mm', description: 'Safe X index diameter' },
          { kind: 'snippet', name: 'z', badge: 'coord', insertText: 'z 50mm', description: 'Safe Z index coordinate' },
          ...liveSymbolItems('param', ctx, false),
          { kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' },
        ];
    } else if (activeFrame.tupleKind === 'assert') {
      title = 'Assert Expression';
      items = mode === 'tuple_unit'
        ? [
          { kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' },
          { kind: 'choice', name: 'deg', badge: 'unit', description: 'Degrees' },
        ]
        : [
          ...liveSymbolItems('param', ctx, false),
          { kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' },
          { kind: 'choice', name: 'deg', badge: 'unit', description: 'Degrees' },
          { kind: 'choice', name: '>=', badge: 'op', description: 'Greater than or equal comparison' },
          { kind: 'choice', name: '<=', badge: 'op', description: 'Less than or equal comparison' },
          { kind: 'choice', name: '>', badge: 'op', description: 'Strictly greater than' },
          { kind: 'choice', name: '<', badge: 'op', description: 'Strictly less than' },
        ];
    } else if (['size', 'center', 'at', 'origin', 'from', 'to', 'start', 'points', 'subplate_size'].includes(activeFrame.ownerKey)) {
      title = `${activeFrame.ownerKey} Coordinate / Size`;
      items = mode === 'tuple_unit'
        ? [{ kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' }]
        : [
          ...liveSymbolItems('param', ctx, false),
          { kind: 'choice', name: '0mm', badge: 'value', description: 'Zero coordinate / dimension' },
          { kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' },
        ];
    } else {
      title = activeFrame.ownerKey ? `Expression (${activeFrame.ownerKey})` : 'Expression';
      items = mode === 'tuple_unit'
        ? getUnitItemsForKey(activeFrame.ownerKey, braceFrame?.opName || null, schema, flavor)
        : [
          ...liveSymbolItems('param', ctx, false),
          ...getUnitItemsForKey(activeFrame.ownerKey, braceFrame?.opName || null, schema, flavor),
        ];
    }
  }

  // 1. Setup header: setup "Op 1" (axis: +Z)
  else if (activeFrame.kind === 'setup_header') {
    if (mode === 'call_value' && activeKey === 'axis') {
      title = 'Setup Spindle Axis';
      items = ['+Z', '-Z', '+X', '-X', '+Y', '-Y'].map((ax) => ({
        kind: 'choice', name: ax, badge: 'axis', description: `Spindle approach axis ${ax}`,
      }));
    } else {
      title = 'Setup Header Parameters';
      items = makeFieldItems([{ name: 'axis', defaultVal: '+Z', required: true, desc: 'Spindle approach axis (+Z, -Z, +X, -X, +Y, -Y)', triggerValues: true }], activeFrame.existingKeys);
    }
  }

  // 2. Profile header: profile od_main (side: od)
  else if (activeFrame.kind === 'profile_header') {
    if (mode === 'call_value' && activeKey === 'side') {
      title = 'Lathe Profile Side';
      items = ['od', 'id', 'face'].map((s) => ({
        kind: 'choice', name: s, badge: 'side', description: `Turned profile side: ${s}`,
      }));
    } else {
      title = 'Profile Header Parameters';
      items = makeFieldItems([{ name: 'side', defaultVal: 'od', required: true, desc: 'Profile side (od, id, or face)', triggerValues: true }], activeFrame.existingKeys);
    }
  }

  // 3. Inside ANY constructor / function call: two_holes(...), clamp(...), seat(...), bolt_circle(...), etc.
  else if (activeFrame.kind === 'call') {
    const cName = activeFrame.callName;
    const cSchema = CALL_SCHEMAS[cName];
    if (mode === 'call_value') {
      title = `${cName}(${activeKey}: …)`;
      items = getCallValueItems(cName, activeKey, ctx, inString);
    } else if (mode === 'call_key') {
      title = cSchema ? `${cName}(…) Arguments` : `${cName}(…)`;
      if (cSchema) {
        items = makeFieldItems(
          cSchema.params.map((p) => ({
            name: p.name,
            defaultVal: p.defaultVal,
            required: p.required,
            desc: p.desc,
            triggerValues: Boolean(p.sym || p.choices),
          })),
          activeFrame.existingKeys
        );
      }
    }
  }

  // 4. Inside list brackets: seats: [...], keep_out: [...], pins: [...], islands: [...], release: [...]
  else if (activeFrame.kind === 'list') {
    const lk = activeFrame.listKey;
    title = `List Items for "${lk || 'list'}"`;
    if (lk === 'seats') {
      const tag = ctx.datumTags?.[0] || 'D_REAR_WALL';
      items = [{ kind: 'call', name: 'seat', badge: 'seat', insertText: `seat(feature: "${tag}", against: fixed_jaw)`, description: 'Seat a published Op 1 feature against a fixture surface' }];
    } else if (lk === 'keep_out' || lk === 'toe_clamps') {
      items = [{ kind: 'call', name: 'clamp', badge: 'clamp', insertText: 'clamp(name: "left_strap", at: (-50mm, 0mm), size: (24mm, 18mm), height: 14mm)', description: 'Add a physical clamp keep-out zone' }];
    } else if (lk === 'risers' || lk === 'parallels' || lk === 'supports') {
      items = getUnderSupportListItems(lk);
    } else if (lk === 'stages') {
      items = [UNDER_SUPPORT_ITEMS.stage];
    } else if (lk === 'mirror') {
      items = ['x', 'y'].map((a) => ({ kind: 'choice', name: a, badge: 'axis', description: `Mirror symmetrically across ${a.toUpperCase()} axis` }));
    } else if (lk === 'pins') {
      items = [{ kind: 'call', name: 'pin', badge: 'pin', insertText: 'pin(name: "pin_a", at: (-30mm, 0mm), dia: 8mm, height: 14mm)', description: 'Add a cylindrical dowel locating pin' }];
    } else if (lk === 'contour' || lk === 'contours' || lk === 'boundary' || lk === 'boundaries' || lk === 'islands') {
      const existing = collectExistingListIdentifiers(
        source,
        activeFrame.openOffset,
        scope.replaceStart,
        scope.replaceEnd
      );
      items = liveSymbolItems('contour', ctx, inString).filter((it) => !existing.has(it.name));
    } else if (lk === 'tools') {
      const millingTools = (ctx?.tools || []).filter((t) => MILLING_MULTI_TOOL_TYPES.has(t.type));
      const pool = millingTools.length > 0 ? millingTools : (ctx?.tools || []);
      items = pool.map((t) => ({
        kind: 'symbol',
        name: t.name,
        badge: t.type,
        description: `Declared milling tool (${t.type})`,
      }));
    } else if (lk === 'open_sides') {
      const wrapStr = (s) => (inString ? s : `"${s}"`);
      items = ['+x', '-x', '+y', '-y'].map((s) => ({
        kind: 'choice', name: wrapStr(s), rawValue: s, badge: 'open side', description: `Open stock side ${s}`,
      }));
    } else if (lk === 'pre_machined') {
      const existing = collectExistingListIdentifiers(
        source,
        activeFrame.openOffset,
        scope.replaceStart,
        scope.replaceEnd
      );
      const existingLower = new Set(Array.from(existing, (s) => s.toLowerCase()));
      items = PRE_MACHINED_FACE_ITEMS.filter(
        (f) => !f.aliases.some((al) => existingLower.has(al))
      ).map(({ name, badge, description }) => ({
        kind: 'choice',
        name,
        badge,
        description,
      }));
    } else if (lk === 'release' || lk === 'release_clamps') {
      items = liveSymbolItems('clamp', ctx, inString);
    } else if (lk === 'at' || lk === 'points') {
      items = [{ kind: 'snippet', name: '(0mm, 0mm)', badge: 'point', insertText: '(0mm, 0mm)', description: 'XY coordinate pair' }];
    }
  }

  // 5. Root scope (top-level program structure)
  else if (activeFrame.kind === 'root') {
    title = 'Top-Level Declarations';
    items = [
      { kind: 'snippet', name: 'clearnc v1', badge: 'header', insertText: 'clearnc v1', description: 'ClearNC language version header' },
      { kind: 'snippet', name: 'program', badge: 'block', insertText: 'program "Part_Name" {\n  flavor: ' + flavor + '\n  units: mm\n  material: "Aluminum 6061-T6"\n}', description: 'Program header, flavor, units, and material' },
      { kind: 'snippet', name: 'params', badge: 'block', insertText: 'params {\n  part_w = 100mm\n  part_h = 20mm\n}', description: 'Parametric variables shared across geometry & steps' },
      { kind: 'snippet', name: 'assert', badge: 'check', insertText: 'assert part_h > 0mm "Part height must be positive"', description: 'Compile-time parametric safety assertion' },
      { kind: 'snippet', name: 'stock', badge: 'block', insertText: flavor === 'lathe' ? 'stock {\n  form: bar\n  dia: dia 50mm\n  stick_out: 85mm\n}' : 'stock {\n  form: block\n  size: (120mm, 80mm, 25mm)\n  z_top: 1.5mm\n}', description: 'Raw billet / bar stock definition' },
      { kind: 'snippet', name: 'tools', badge: 'block', insertText: flavor === 'lathe' ? 'tools {\n  tool od_rough {\n    type: od_turn\n    nose_rad: 0.8mm\n  }\n}' : 'tools {\n  tool rough_12 {\n    type: flat_end_mill\n    dia: 12mm\n    flute_len: 28mm\n    reach: 40mm\n    center_cutting: true\n  }\n}', description: 'Tool crib declarations for this program' },
      ...(flavor === 'lathe'
        ? [{ kind: 'snippet', name: 'profile', badge: 'lathe', insertText: 'profile od_main (side: od) {\n  start dia 40mm, z 0mm\n  line dia 40mm, z -30mm\n}', description: '2D axisymmetric turning profile' }]
        : [{ kind: 'snippet', name: 'contour', badge: 'mill', insertText: 'contour outer_profile {\n  rect center: (0mm, 0mm), size: (100mm, 60mm), corner_rad: 6mm\n}', description: '2D closed milling contour (rect, circle, polygon, path)' }]
      ),
      { kind: 'snippet', name: 'macro', badge: 'block', insertText: 'macro hole_pattern (x, y) {\n  \n}', description: 'Reusable parameterized operation macro' },
      { kind: 'snippet', name: 'defaults', badge: 'block', insertText: 'defaults {\n  coolant: flood\n}', description: 'Program-wide default operation parameters inherited by setups and steps' },
      { kind: 'snippet', name: 'setup', badge: 'block', insertText: 'setup "Op 1 — Primary Side" (axis: +Z) {\n  workholding {\n    type: vise\n    jaw_top_z: -12mm\n  }\n  datum {\n    work_offset: "G54"\n  }\n  safety {\n    retract_z: 25mm\n  }\n  step "Machining" {\n    \n  }\n}', description: 'CNC machine setup with workholding, datum, safety, and steps' },
    ];
  }

  // 6. Program block
  else if (activeFrame.kind === 'program') {
    if (mode === 'value') {
      title = `program › ${activeKey}`;
      items = getValueItemsForScope('program', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = 'program Fields';
      items = makeFieldItems(PROGRAM_FIELDS, braceFrame.existingKeys);
    }
  }

  // 6b. Machine block (5-Axis)
  else if (activeFrame.kind === 'machine') {
    if (mode === 'value') {
      title = `machine › ${activeKey}`;
      items = getValueItemsForScope('machine', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = 'machine Fields (5-Axis)';
      items = makeFieldItems(MACHINE_FIELDS, braceFrame.existingKeys);
    }
  }

  // 7. Params block
  else if (activeFrame.kind === 'params') {
    if (mode === 'param_rhs') {
      title = 'Parameters & Units';
      items = [
        ...liveSymbolItems('param', ctx, false),
        ...['mm', 'dia', 'rad', 'deg', 'rpm', '%'].map((u) => ({
          kind: 'choice', name: u, badge: 'unit', description: `Physical unit: ${u}`,
        })),
      ];
    } else {
      title = 'Declare Parameter';
      items = [
        { kind: 'snippet', name: 'param_name = 10mm', badge: 'param', insertText: 'param_name = 10mm', description: 'Define a named dimensional parameter' },
      ];
    }
  }

  // 8. Stock block
  else if (activeFrame.kind === 'stock') {
    if (mode === 'value') {
      title = `stock › ${activeKey}`;
      items = getValueItemsForScope('stock', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = `stock Fields (${flavor === 'lathe' ? 'Lathe' : '3-Axis Mill'})`;
      items = makeFieldItems(flavor === 'lathe' ? STOCK_FIELDS_LATHE : STOCK_FIELDS_MILL, braceFrame.existingKeys);
    }
  }

  // 9. Tools block
  else if (activeFrame.kind === 'tools') {
    if (mode === 'value' && activeKey === 'referenced') {
      title = 'tools › referenced';
      items = [
        { kind: 'choice', name: 'false', badge: 'setup', description: 'Mark all tools in this block unreferenced — auto-generates a companion one-time Tool Setup G-code program' },
        { kind: 'choice', name: 'true', badge: 'default', description: 'All tools already have geometry offsets taught in the controller (default)' },
      ];
    } else {
      title = 'Declare Tool';
      items = [
        {
          kind: 'snippet',
          name: 'referenced',
          badge: 'setup',
          insertText: 'referenced: false',
          description: 'Mark all tools unreferenced so ClearNC auto-generates a one-time Tool Setup G-code program (override per tool with referenced: true)',
        },
        {
          kind: 'snippet',
          name: 'tool',
          badge: 'block',
          insertText: flavor === 'lathe'
            ? 'tool od_finish {\n  type: od_turn\n  nose_rad: 0.4mm\n  hand: right\n}'
            : 'tool endmill_10 {\n  type: flat_end_mill\n  dia: 10mm\n  flute_len: 25mm\n  reach: 38mm\n  center_cutting: true\n}',
          description: 'Declare a new cutting tool or touch probe',
        },
        {
          kind: 'snippet',
          name: 'tool u_drill',
          badge: 'u-drill',
          insertText: 'tool u_drill_20 {\n  type: u_drill\n  dia: 20mm\n  flutes: 2\n  flute_len: 60mm\n  reach: 72mm\n}',
          description: UDRILL_TYPE_DESC,
        },
        {
          kind: 'snippet',
          name: 'tool probe_3d',
          badge: 'probe',
          insertText: 'tool probe_3d {\n  type: touch_probe\n  stylus_dia: 6mm\n  stylus_len: 50mm\n  probe_protocol: "auto"\n}',
          description: 'Declare a 3D ruby-tip touch probe (auto-bound by locate_datum / datum_pickup)',
        },
      ];
    }
  }

  // 10. Single Tool block
  else if (activeFrame.kind === 'tool') {
    if (mode === 'value') {
      title = `tool › ${activeKey}`;
      items = getValueItemsForScope('tool', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = braceFrame.typeValue ? `tool (${braceFrame.typeValue}) Fields` : 'tool Fields';
      items = makeFieldItems(getToolFieldsForType(braceFrame.typeValue, flavor), braceFrame.existingKeys);
    }
  }

  // 11. Contour block
  else if (activeFrame.kind === 'contour') {
    if (mode === 'value') {
      title = `contour › ${activeKey}`;
      items = getValueItemsForScope('contour', activeKey, ctx, schema, inString);
    } else if (mode === 'inline_key') {
      title = `contour › ${activeKey} options`;
      const map = {
        rect: [
          { name: 'center', defaultVal: '(0mm, 0mm)', desc: 'Rectangle center XY (with size)' },
          { name: 'size', defaultVal: '(80mm, 50mm)', desc: 'Rectangle width & height (X, Y)' },
          { name: 'from', defaultVal: '(-40mm, -25mm)', desc: 'First corner XY (with to)' },
          { name: 'to', defaultVal: '(40mm, 25mm)', desc: 'Opposite corner XY (with from)' },
          { name: 'corner', defaultVal: '(-40mm, -25mm)', desc: 'Bottom-left corner XY (with size; alias: origin)' },
          { name: 'p1', defaultVal: '(0mm, 0mm)', desc: 'Corner 1 for 3-point or angled rectangle' },
          { name: 'p2', defaultVal: '(60mm, 20mm)', desc: 'Corner 2 along base edge for 3-point / angled rectangle' },
          { name: 'p3', defaultVal: '(48mm, 56mm)', desc: 'Third corner point for 3-point angled rectangle' },
          { name: 'width', defaultVal: '30mm', desc: 'Perpendicular width from edge p1->p2' },
          { name: 'angle', defaultVal: '15deg', desc: 'Rotation angle about center' },
          { name: 'corner_rad', defaultVal: '6mm', desc: 'Corner fillet radius' },
        ],
        circle: [
          { name: 'center', defaultVal: '(0mm, 0mm)', desc: 'Circle center XY' },
          { name: 'dia', defaultVal: '30mm', desc: 'Circle diameter (with center)' },
          { name: 'rad', defaultVal: '15mm', desc: 'Circle radius (with center)' },
          { name: 'through', defaultVal: '(15mm, 0mm)', desc: 'Point on circumference (with center)' },
          { name: 'p1', defaultVal: '(-15mm, 0mm)', desc: 'Point 1 for 2-pt diameter or 3-pt circumcircle' },
          { name: 'p2', defaultVal: '(15mm, 0mm)', desc: 'Point 2 for 2-pt diameter or 3-pt circumcircle' },
          { name: 'p3', defaultVal: '(0mm, 15mm)', desc: 'Point 3 for 3-pt circumcircle' },
        ],
        slot: [
          { name: 'from', defaultVal: '(-15mm, 0mm)', desc: 'Slot start centerline endpoint (with to, width)' },
          { name: 'to', defaultVal: '(15mm, 0mm)', desc: 'Slot end centerline endpoint (with from, width)' },
          { name: 'center', defaultVal: '(0mm, 0mm)', desc: 'Slot center XY (with length, width, optional angle)' },
          { name: 'length', defaultVal: '30mm', desc: 'Center-to-center obround slot length' },
          { name: 'width', defaultVal: '10mm', desc: 'Obround slot width' },
          { name: 'angle', defaultVal: '0deg', desc: 'Slot orientation angle' },
        ],
        polygon: [
          { name: 'points', defaultVal: '[(0mm, 0mm), (50mm, 0mm), (25mm, 40mm)]', desc: 'Explicit closed polygon vertex list' },
          { name: 'center', defaultVal: '(0mm, 0mm)', desc: 'Regular n-gon center XY' },
          { name: 'sides', defaultVal: '6', desc: 'Number of sides (>= 3, e.g. 6 = hex)' },
          { name: 'across_flats', defaultVal: '24mm', desc: 'Regular n-gon wrench flat-to-flat width' },
          { name: 'dia', defaultVal: '28mm', desc: 'Circumscribed circle diameter for regular n-gon' },
          { name: 'rad', defaultVal: '14mm', desc: 'Circumscribed circle radius for regular n-gon' },
          { name: 'angle', defaultVal: '0deg', desc: 'Rotation angle of regular n-gon' },
          { name: 'corner_rad', defaultVal: '4mm', desc: 'Uniform corner fillet radius on all straight vertices' },
          { name: 'corner_chamfer', defaultVal: '2mm', desc: 'Uniform corner chamfer size on all straight vertices' },
        ],
        start: [
          { name: 'fillet', defaultVal: '5mm', desc: 'Auto-blend the closing corner with a tangent fillet radius' },
          { name: 'chamfer', defaultVal: '2mm', desc: 'Auto-blend the closing corner with an equal-leg chamfer' },
        ],
        line: [
          { name: 'fillet', defaultVal: '5mm', desc: 'Auto-blend this corner with a tangent fillet radius' },
          { name: 'chamfer', defaultVal: '2mm', desc: 'Auto-blend this corner with an equal-leg chamfer' },
        ],
        arc: [
          { name: 'rad', defaultVal: '10mm', desc: 'Arc radius' },
        ],
      };
      items = makeFieldItems(map[activeKey] || [], new Set());
    } else {
      title = 'Contour Primitives (Multi-Way 2D Constructors)';
      items = [
        { kind: 'snippet', name: 'rect (center + size)', badge: 'rect', insertText: 'rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 6mm', description: 'Centered rectangle with optional corner fillets & angle' },
        { kind: 'snippet', name: 'rect (from → to)', badge: 'rect', insertText: 'rect from: (-40mm, -25mm), to: (40mm, 25mm), corner_rad: 4mm', description: 'Rectangle from 2 opposite corners' },
        { kind: 'snippet', name: 'rect (corner + size)', badge: 'rect', insertText: 'rect corner: (-40mm, -25mm), size: (80mm, 50mm), corner_rad: 4mm', description: 'Rectangle from bottom-left corner + width/height' },
        { kind: 'snippet', name: 'rect (3-point / angled)', badge: 'rect', insertText: 'rect p1: (-30mm, -15mm), p2: (30mm, 5mm), width: 24mm', description: 'Angled rectangle from p1, p2 + width (or p3)' },
        { kind: 'snippet', name: 'circle (center + dia)', badge: 'circle', insertText: 'circle center: (0mm, 0mm), dia: 30mm', description: 'Circle from center and diameter (or rad:)' },
        { kind: 'snippet', name: 'circle (center + through)', badge: 'circle', insertText: 'circle center: (0mm, 0mm), through: (15mm, 0mm)', description: 'Circle from center and a point on its circumference' },
        { kind: 'snippet', name: 'circle (2-pt diameter)', badge: 'circle', insertText: 'circle p1: (-15mm, 0mm), p2: (15mm, 0mm)', description: 'Circle from 2 diametrically opposite points' },
        { kind: 'snippet', name: 'circle (3-pt circumcircle)', badge: 'circle', insertText: 'circle p1: (-15mm, 0mm), p2: (15mm, 0mm), p3: (0mm, 15mm)', description: 'Exact circumcircle through 3 non-collinear points' },
        { kind: 'snippet', name: 'slot (from → to)', badge: 'slot', insertText: 'slot from: (-15mm, 0mm), to: (15mm, 0mm), width: 10mm', description: 'Obround slot from 2 endpoints + width' },
        { kind: 'snippet', name: 'slot (center + length)', badge: 'slot', insertText: 'slot center: (0mm, 0mm), length: 30mm, width: 10mm, angle: 0deg', description: 'Obround slot from center, length, width & angle' },
        { kind: 'snippet', name: 'polygon (regular hex)', badge: 'polygon', insertText: 'polygon center: (0mm, 0mm), sides: 6, across_flats: 24mm, corner_rad: 3mm', description: 'Regular n-gon by sides + across_flats with optional corner_rad' },
        { kind: 'snippet', name: 'polygon (points)', badge: 'polygon', insertText: 'polygon points: [(0mm, 0mm), (60mm, 0mm), (60mm, 40mm), (0mm, 40mm)], corner_rad: 4mm', description: 'Closed polygon from explicit XY vertices with optional corner_rad' },
        { kind: 'snippet', name: 'start', badge: 'path', insertText: 'start (0mm, 0mm)', description: 'Start point for custom line/arc contour (optional fillet/chamfer)' },
        { kind: 'snippet', name: 'line', badge: 'path', insertText: 'line to (50mm, 0mm), fillet 5mm', description: 'Straight line segment to XY with optional inline fillet or chamfer' },
        { kind: 'snippet', name: 'arc', badge: 'path', insertText: 'arc to (50mm, 50mm), rad 10mm ccw', description: 'Circular arc segment to XY' },
      ];
    }
  }

  // 12. Profile block (Lathe)
  else if (activeFrame.kind === 'profile') {
    if (mode === 'inline_key') {
      title = `profile › ${activeKey} modifiers`;
      items = [
        { kind: 'snippet', name: 'dia', badge: 'coord', insertText: 'dia 30mm', description: 'Target diameter' },
        { kind: 'snippet', name: 'z', badge: 'coord', insertText: 'z -25mm', description: 'Target axial Z coordinate' },
        { kind: 'snippet', name: 'chamfer', badge: 'blend', insertText: 'chamfer 1.0mm', description: '45-degree corner chamfer' },
        { kind: 'snippet', name: 'fillet rad', badge: 'blend', insertText: 'fillet rad 2.0mm', description: 'Corner blend fillet radius' },
        { kind: 'snippet', name: 'rad', badge: 'arc', insertText: 'rad 5mm', description: 'Arc radius for arc_cw / arc_ccw' },
        ...liveSymbolItems('param', ctx, false),
        { kind: 'choice', name: 'mm', badge: 'unit', description: 'Millimeters' },
      ];
    } else {
      title = 'Lathe Profile Segments';
      items = [
        { kind: 'snippet', name: 'start', badge: 'segment', insertText: 'start dia 30mm, z 0mm', description: 'Starting (dia, z) point of profile' },
        { kind: 'snippet', name: 'line', badge: 'segment', insertText: 'line dia 30mm, z -25mm', description: 'Straight cylindrical/tapered/facing segment' },
        { kind: 'snippet', name: 'line … chamfer', badge: 'segment', insertText: 'line dia 40mm, z -25mm chamfer 1mm', description: 'Straight segment with trailing chamfer' },
        { kind: 'snippet', name: 'line … fillet', badge: 'segment', insertText: 'line dia 40mm, z -40mm fillet rad 2mm', description: 'Straight segment with trailing fillet' },
        { kind: 'snippet', name: 'arc_cw', badge: 'segment', insertText: 'arc_cw dia 36mm, z -15mm, rad 5mm', description: 'Clockwise circular arc segment (G02)' },
        { kind: 'snippet', name: 'arc_ccw', badge: 'segment', insertText: 'arc_ccw dia 36mm, z -15mm, rad 5mm', description: 'Counter-clockwise circular arc segment (G03)' },
      ];
    }
  }

  // 13. Setup body
  else if (activeFrame.kind === 'setup') {
    title = 'Setup Sections';
    items = [
      { kind: 'snippet', name: 'workholding', badge: 'section', insertText: flavor === 'lathe' ? 'workholding {\n  chuck: three_jaw_hard\n  grip_len: 25mm\n}' : 'workholding {\n  type: vise\n  jaw_top_z: -12mm\n}', description: 'Fixture, vise, clamps, soft jaws, or chuck definition' },
      { kind: 'snippet', name: 'datum', badge: 'section', insertText: 'datum {\n  work_offset: "G54"\n  x_zero: part_center\n  y_zero: part_center\n  z_zero: finished_top\n}', description: 'Work coordinate offset (G54..G59) and zero references' },
      { kind: 'snippet', name: 'safety', badge: 'section', insertText: flavor === 'lathe' ? 'safety {\n  max_rpm: 3500 rpm\n  clearance_z: 5mm\n}' : 'safety {\n  retract_z: 25mm\n  cut_direction: climb\n}', description: 'Retract planes, RPM limits, and collision guardrails' },
      { kind: 'snippet', name: 'defaults', badge: 'section', insertText: 'defaults {\n  coolant: flood\n}', description: 'Setup-level default operation parameters inherited by all steps in this setup' },
      { kind: 'snippet', name: 'step', badge: 'section', insertText: 'step "Step Title" {\n  \n}', description: 'Named machining step group containing operations' },
    ];
  }

  // 14. Workholding block
  else if (activeFrame.kind === 'workholding') {
    if (mode === 'value') {
      title = `workholding › ${activeKey}`;
      items = getValueItemsForScope('workholding', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = `workholding Fields (${flavor === 'lathe' ? 'Lathe' : '3-Axis Mill'})`;
      items = makeFieldItems(flavor === 'lathe' ? WORKHOLDING_FIELDS_LATHE : WORKHOLDING_FIELDS_MILL, braceFrame.existingKeys);
    }
  }

  // 15. Datum block
  else if (activeFrame.kind === 'datum') {
    if (mode === 'value') {
      title = `datum › ${activeKey}`;
      items = getValueItemsForScope('datum', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = 'datum Fields';
      items = makeFieldItems(DATUM_FIELDS, braceFrame.existingKeys);
    }
  }

  // 16. Safety block
  else if (activeFrame.kind === 'safety') {
    if (mode === 'value') {
      title = `safety › ${activeKey}`;
      items = getValueItemsForScope('safety', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = `safety Fields (${flavor === 'lathe' ? 'Lathe' : '3-Axis Mill'})`;
      items = makeFieldItems(flavor === 'lathe' ? SAFETY_FIELDS_LATHE : SAFETY_FIELDS_MILL, braceFrame.existingKeys);
    }
  }

  // 16b. Defaults block
  else if (activeFrame.kind === 'defaults') {
    if (mode === 'value') {
      title = `defaults › ${activeKey}`;
      items = getValueItemsForScope('defaults', activeKey, ctx, schema, inString);
    } else if (mode === 'key') {
      title = `defaults Fields (${flavor === 'lathe' ? 'Lathe' : '3-Axis Mill'})`;
      items = makeFieldItems(flavor === 'lathe' ? DEFAULTS_FIELDS_LATHE : DEFAULTS_FIELDS_MILL, braceFrame.existingKeys);
    }
  }

  // 17. Step / Work Plane / Macro / Apply / For body -> Operations + Transforms + Macros + Loops
  else if (['step', 'work_plane', 'macro', 'apply', 'for'].includes(activeFrame.kind)) {
    const flvLabel = flavor === 'lathe' ? 'Lathe' : flavor === 'mill_5axis' ? '5-Axis Mill' : '3-Axis Mill';
    title = `${flvLabel} Operations & Patterns`;
    const ops = getOperationsForFlavor(schema, flavor).map((op) => ({
      kind: 'op',
      name: op.name,
      badge: op.category || op.flavor,
      description: op.summary,
      paramsPreview: (op.params || []).map((p) => p.name).join(', '),
      opSchema: op,
    }));
    const defaultsSnippet = {
      kind: 'snippet',
      name: 'defaults',
      badge: 'section',
      insertText: 'defaults {\n  coolant: flood\n}',
      description: 'Step-level default operation parameters inherited by following operations in this step',
    };
    const patterns = flavor === 'lathe'
      ? [
        defaultsSnippet,
        { kind: 'snippet', name: 'repeat', badge: 'loop', insertText: 'repeat 2 times {\n  \n}', description: 'Repeat child operations N times' },
      ]
      : [
        defaultsSnippet,
        ...(flavor === 'mill_5axis' ? [{ kind: 'snippet', name: 'work_plane', badge: '5-axis', insertText: 'work_plane "Front Port (-Y)" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) {\n  \n}', description: '3+2 tilted work plane (G68.2 / CYCLE800)' }] : []),
        { kind: 'snippet', name: 'apply bolt_circle', badge: 'pattern', insertText: 'apply bolt_circle(center: (0mm, 0mm), dia: 60mm, count: 6, start_deg: 0deg) {\n  \n}', description: 'Repeat operations around a circular bolt pattern' },
        { kind: 'snippet', name: 'apply grid', badge: 'pattern', insertText: 'apply grid(origin: (0mm, 0mm), cols: 3, rows: 2, dx: 25mm, dy: 25mm) {\n  \n}', description: 'Repeat operations on an X × Y rectangular grid' },
        { kind: 'snippet', name: 'apply linear', badge: 'pattern', insertText: 'apply linear(count: 4, dx: 20mm, dy: 0mm) {\n  \n}', description: 'Repeat operations along a linear step vector' },
        { kind: 'snippet', name: 'apply mirror_x', badge: 'pattern', insertText: 'apply mirror_x {\n  \n}', description: 'Mirror child operations across the Y axis' },
        { kind: 'snippet', name: 'apply mirror_y', badge: 'pattern', insertText: 'apply mirror_y {\n  \n}', description: 'Mirror child operations across the X axis' },
        { kind: 'snippet', name: 'for', badge: 'loop', insertText: 'for i in 1..4 {\n  \n}', description: 'Parametric loop over an integer range' },
      ];
    const macroItems = (ctx.macros || []).map((mName) => ({
      kind: 'call',
      name: mName,
      badge: 'macro',
      insertText: `${mName}()`,
      description: `Invoke declared macro "${mName}"`,
    }));
    items = [...ops, ...macroItems, ...patterns];
  }

  // 18. Inside ANY Operation block (pocket, locate_datum, reclamp, face_mill, drill, turn_rough, etc.)
  else if (activeFrame.kind === 'op') {
    const opName = activeFrame.opName;
    if (mode === 'value') {
      title = `${opName} › ${activeKey}`;
      items = getValueItemsForScope('op', activeKey, ctx, schema, inString, opName);
    } else if (mode === 'key') {
      const opSchema = findOperationSchema(schema, opName, flavor);
      title = `${opName} Parameters`;
      if (opSchema) {
        const paramDefs = (opSchema.params || []).map((pr) => ({
          name: pr.name,
          defaultVal: pr.default_value || pr.placeholder || '',
          required: pr.required,
          desc: pr.description || `Set ${pr.name} (${pr.unit_type || 'value'})`,
          triggerValues: Boolean(
            (Array.isArray(pr.choices) && pr.choices.length > 0) ||
            ['tool', 'tools', 'optimize', 'finish', 'strategy', 'chip_thinning', 'from_tool', 'prev_tool', 'probe_tool', 'contour', 'contours', 'boundary', 'boundaries', 'profile', 'coolant', 'side', 'entry', 'lead_in', 'lead_out', 'xy', 'rotation', 'z', 'seed', 'work_offset', 'action', 'from_datum'].includes(pr.name)
          ),
        }));
        if (FEATURE_OPS_WITH_DATUM_TAG.has(opName) && !paramDefs.some((p) => p.name === 'datum_tag')) {
          paramDefs.push({
            name: 'datum_tag',
            defaultVal: '"D_FEATURE"',
            required: false,
            desc: 'Publish this machined feature as a named datum for later setups',
            triggerValues: false,
          });
        }
        items = makeFieldItems(paramDefs, braceFrame.existingKeys);
      }
    }
  }

  // Fallback for incomplete key followed by `:` (e.g. `pocket { str:| }`):
  // If `activeKey` is not a valid field of the current block/op/call and has no values,
  // offer matching field keys replacing `[keyStart, caret]` (including the `:`) so accepting
  // never produces `strategy:: `.
  if (
    items.length === 0 &&
    (mode === 'value' || mode === 'call_value') &&
    prefix === '' &&
    !inString &&
    activeKey
  ) {
    let candidateFields = null;
    if (activeFrame.kind === 'op') {
      const opSchema = findOperationSchema(schema, activeFrame.opName, flavor);
      if (opSchema) {
        const paramDefs = (opSchema.params || []).map((pr) => ({
          name: pr.name,
          defaultVal: pr.default_value || pr.placeholder || '',
          required: pr.required,
          desc: pr.description || `Set ${pr.name} (${pr.unit_type || 'value'})`,
          triggerValues: Boolean(
            (Array.isArray(pr.choices) && pr.choices.length > 0) ||
            ['tool', 'tools', 'optimize', 'finish', 'strategy', 'chip_thinning', 'from_tool', 'prev_tool', 'probe_tool', 'contour', 'contours', 'boundary', 'boundaries', 'profile', 'coolant', 'side', 'entry', 'lead_in', 'lead_out', 'xy', 'rotation', 'z', 'seed', 'work_offset', 'action', 'from_datum'].includes(pr.name)
          ),
        }));
        if (FEATURE_OPS_WITH_DATUM_TAG.has(activeFrame.opName) && !paramDefs.some((p) => p.name === 'datum_tag')) {
          paramDefs.push({ name: 'datum_tag', defaultVal: '"D_FEATURE"', required: false, desc: 'Publish this machined feature as a named datum for later setups', triggerValues: false });
        }
        candidateFields = makeFieldItems(paramDefs, braceFrame.existingKeys);
      }
    } else if (activeFrame.kind === 'call' && CALL_SCHEMAS[activeFrame.callName]) {
      candidateFields = makeFieldItems(
        CALL_SCHEMAS[activeFrame.callName].params.map((p) => ({
          name: p.name, defaultVal: p.defaultVal, required: p.required, desc: p.desc,
          triggerValues: Boolean(p.sym || p.choices),
        })),
        activeFrame.existingKeys
      );
    } else {
      const fieldMap = {
        program: PROGRAM_FIELDS,
        machine: MACHINE_FIELDS,
        stock: flavor === 'lathe' ? STOCK_FIELDS_LATHE : STOCK_FIELDS_MILL,
        tool: getToolFieldsForType(braceFrame.typeValue, flavor),
        workholding: flavor === 'lathe' ? WORKHOLDING_FIELDS_LATHE : WORKHOLDING_FIELDS_MILL,
        datum: DATUM_FIELDS,
        safety: flavor === 'lathe' ? SAFETY_FIELDS_LATHE : SAFETY_FIELDS_MILL,
        defaults: flavor === 'lathe' ? DEFAULTS_FIELDS_LATHE : DEFAULTS_FIELDS_MILL,
      };
      if (fieldMap[activeFrame.kind]) {
        candidateFields = makeFieldItems(fieldMap[activeFrame.kind], braceFrame.existingKeys);
      }
    }
    if (candidateFields && !candidateFields.some((f) => f.name === activeKey)) {
      const matchedFields = filterAndRank(candidateFields, activeKey);
      if (matchedFields.length > 0) {
        const beforeSeg = source.slice(scope.segStart ?? 0, caret);
        const keyColonM = beforeSeg.match(/([A-Za-z_][A-Za-z0-9_]*)\s*:\s*$/);
        if (keyColonM) {
          const rStart = caret - keyColonM[0].length;
          return {
            scope: { ...scope, mode: mode === 'call_value' ? 'call_key' : 'key', prefix: activeKey, replaceStart: rStart, replaceEnd: caret },
            title: `${activeFrame.opName || activeFrame.callName || activeFrame.kind} Parameters`,
            items: matchedFields,
            replaceStart: rStart,
            replaceEnd: caret,
          };
        }
      }
    }
  }

  // Filter by typed prefix
  const ranked = filterAndRank(items, prefix);

  // If not forced via Ctrl+Space / trigger punctuation, require 2+ typed characters
  const immediateModes = new Set([
    'value', 'call_value', 'call_key', 'list_item',
    'unit', 'hardness_unit', 'hardness_any', 'tuple_unit', 'tuple_expr',
  ]);
  if (!forceAll && prefix.length < 2 && !immediateModes.has(mode)) {
    return { scope, title, items: [], replaceStart: scope.replaceStart, replaceEnd: scope.replaceEnd };
  }

  return {
    scope,
    title,
    items: ranked,
    replaceStart: scope.replaceStart,
    replaceEnd: scope.replaceEnd,
  };
}

/* ===== GO TO DEFINITION & RICH HOVER INTELLIGENCE ===== */

const KEYWORD_DOCS = {
  clearnc: 'Language header declaring ClearNC specification version (e.g. clearnc v1).',
  program: 'Top-level program metadata block (flavor, units, material, author, part_number).',
  params: 'Parametric variables block — shared dimensions and formulas across geometry and steps.',
  assert: 'Compile-time geometric/manufacturing safety assertion verified before G-code emission.',
  stock: 'Raw workpiece billet, plate, or bar stock definition.',
  tools: 'Tool crib block declaring all cutting tools and 3D touch probes used in the program.',
  tool: 'Single cutting tool or touch probe declaration (type, diameter, flutes, reach, nose_rad).',
  contour: '2D closed milling geometry (rect, circle, polygon, or start/line/arc path).',
  profile: '2D axisymmetric lathe turning/boring profile (side: od | id | face).',
  macro: 'Reusable parameterized operation group callable inside any step.',
  setup: 'CNC machine setup defining spindle axis, workholding, datum offset, safety, and steps.',
  workholding: 'Fixture & clamping model (vise, strap_clamps, toe_clamps, dowel_subplate, soft_jaws, chuck).',
  datum: 'Work coordinate offset (G54–G59) and physical X/Y/Z zero references.',
  safety: 'Safe retract planes, RPM ceilings, cut direction, and fixture collision guardrails.',
  defaults: 'Scoped default operation parameters (coolant, tool, speed, feed, strategy, step_down, ...) inherited by child operations.',
  step: 'Named machining step grouping one or more ordered CNC operations.',
  apply: 'Spatial pattern or symmetry transform (bolt_circle, grid, linear, mirror_x, mirror_y, rotate).',
  for: 'Parametric loop repeating nested operations across a range.',
  repeat: 'Repeats nested operations a fixed number of times.',
  mirror_x: 'Mirror child operations symmetrically across the Y axis (negates X).',
  mirror_y: 'Mirror child operations symmetrically across the X axis (negates Y).',
};

const VALUE_DOCS = {
  known_rough: 'Bootstrap mode: part is seated against a known mechanical stop/vise/pins; probe starts immediately.',
  none_axisymmetric: 'Rotation mode: axisymmetric part requiring no Z-axis angular alignment lock.',
  climb: 'Climb (down) milling — cutter rotates with feed direction for superior finish & tool life.',
  conventional: 'Conventional (up) milling — cutter rotates against feed direction; or conventional shallow 65–75% step-over facing.',
  hem: 'Deep-flute High-Efficiency Milling (HEM): light 12–15% radial step-over × deep axial depth + radial chip thinning to spread flute wear.',
  plunge: 'Direct vertical Z plunge entry (requires a center_cutting end mill).',
  flood: 'High-volume flood coolant (M08).',
  mist: 'Air-oil mist coolant (M07).',
  air: 'Compressed air blast chip clearing.',
  off: 'Dry machining / coolant off (M09).',
  vise: 'Hard precision machine vise gripping stock/finished sidewalls on steel parallels.',
  strap_clamps: 'Table strap clamps with explicit physical keep-out zones.',
  toe_clamps: 'Low-profile end toe clamps gripping X-ends so Y sidewalls machine full height.',
  dowel_subplate: 'Machined grid fixture subplate with ground steel cylindrical dowel pins.',
  soft_jaws: 'Custom stepped soft jaws milled to cradle Op 1 finished outer walls.',
  three_jaw_hard: 'Standard 3-jaw self-centering hard chuck.',
  three_jaw_soft: 'Bored 3-jaw soft chuck jaws for concentric secondary turning.',
  midpoint: 'Place XY work offset origin at the exact midpoint between Feature A and Feature B.',
  hole_a: 'Place XY work offset origin directly on Feature A center.',
  fixed_jaw: 'Hardened fixed rear vise jaw providing repeatable Y and angular alignment.',
  vise_stop: 'Reusable mechanical vise work stop providing repeatable X alignment.',
  dowel_pin: 'Ground cylindrical steel locating pin in fixture subplate.',
  risers: 'Under-part risers, center bases, or inset subplates declared in workholding or stage(...) — rendered in 3D and checked for clamp-over-air (CNC-M23) and cantilever overhang chatter (CNC-M24).',
  parallels: 'Ground steel parallels or under-part support bars supporting the workpiece from below — rendered in 3D and checked for through-cut clearance and plate support.',
  supports: 'Per-stage temporary support blocks or machinist screw jacks placed beneath overhanging plate wings during heavy facing stages and removed for side-milling.',
  touch_probe: '3D ruby-tip spindle/turret touch probe — when declared in tools {}, locate_datum / datum_pickup automatically bind and emit probe cycles in auto mode.',
  guided_macro: 'Guided operator datum pickup macro (#3006 prompt + #5021-#5023 capture -> G10 L2 work offset update). Default fallback when no touch_probe is declared.',
  batched: 'Dependency-safe tool batching that groups compatible cuts per tool to minimize ATC tool changes (ClearNC default).',
  strict: 'Preserve exact written feature-by-feature step order without tool-change batching.',
  auto: 'Automatic ClearNC selection — chooses the fastest safe multi-tool combination, strategy, or parameters based on geometry and tool crib.',
  balanced: 'Multi-tool policy (recommended): fastest total cycle time while preferring indexable face mills on wide open slabs to save endmill wear.',
  fastest: 'Multi-tool policy: minimize total cycle time including tool changes.',
  tool_life: 'Multi-tool policy: maximize indexable face-mill usage to reduce solid-carbide endmill wear.',
  renishaw: 'Renishaw Inspection Plus probing macro family (G65 P9810 / P9811 / P9812 / P9814).',
  mitsubishi: 'Mitsubishi M80 / M700 controller probing macro family.',
  fanuc: 'Fanuc Macro B probing dialect.',
  haas: 'Haas WIPS / Renishaw probing dialect.',
  heidenhain: 'Heidenhain TCH PROBE native probing dialect.',
  siemens: 'Siemens Sinumerik CYCLE977 / CYCLE978 probing dialect.',
};

/**
 * Replace // line comments and /* block comments *\/ with spaces of identical length
 * (preserving newlines) so every regex offset & line/column matches `source` 1:1.
 */
function maskCommentsPreserveOffsets(source) {
  let out = '';
  const n = source.length;
  let i = 0;
  let inStr = false;
  while (i < n) {
    const ch = source[i];
    const next = source[i + 1];
    if (inStr) {
      if (ch === '\\' && i + 1 < n) {
        out += ch + next;
        i += 2;
        continue;
      }
      if (ch === '"') inStr = false;
      out += ch;
      i++;
      continue;
    }
    if (ch === '"') {
      inStr = true;
      out += ch;
      i++;
      continue;
    }
    if (ch === '/' && next === '/') {
      while (i < n && source[i] !== '\n') { out += ' '; i++; }
      continue;
    }
    if (ch === '/' && next === '*') {
      out += '  ';
      i += 2;
      while (i < n) {
        if (source[i] === '*' && source[i + 1] === '/') {
          out += '  ';
          i += 2;
          break;
        }
        out += source[i] === '\n' ? '\n' : ' ';
        i++;
      }
      continue;
    }
    out += ch;
    i++;
  }
  return out;
}

/**
 * Extract an indexed definition map of every declared symbol in a ClearNC program.
 * Covers: param, tool, contour, profile, macro, datum_tag, clamp, pin, setup.
 */
export function extractDefinitions(source) {
  const masked = maskCommentsPreserveOffsets(source || '');
  const lineStarts = [0];
  for (let i = 0; i < masked.length; i++) {
    if (masked[i] === '\n') lineStarts.push(i + 1);
  }

  const offsetToLC = (off) => {
    let lo = 0;
    let hi = lineStarts.length - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (lineStarts[mid] <= off) lo = mid;
      else hi = mid - 1;
    }
    return { line: lo + 1, col: off - lineStarts[lo] + 1 };
  };

  const byIdent = new Map();
  const byString = new Map();
  const bySetupIndex = new Map();
  const all = [];

  const register = (map, key, def, overwrite = false) => {
    if (overwrite || !map.has(key)) {
      map.set(key, def);
    }
    all.push(def);
  };

  let m;

  // 1. Params inside params { ... }
  const paramsBlockRe = /\bparams\s*\{([^}]*)\}/g;
  while ((m = paramsBlockRe.exec(masked)) !== null) {
    const bodyStart = m.index + m[0].indexOf('{') + 1;
    const body = m[1];
    const pRe = /^([ \t]*)([A-Za-z_][A-Za-z0-9_]*)[ \t]*=[ \t]*([^\n]+)/gm;
    let pm;
    while ((pm = pRe.exec(body)) !== null) {
      const name = pm[2];
      const start = bodyStart + pm.index + pm[1].length;
      const end = start + name.length;
      const { line, col } = offsetToLC(start);
      const rhs = pm[3].trim();
      register(byIdent, name, {
        kind: 'param',
        name,
        line,
        col,
        start,
        end,
        preview: `${name} = ${rhs}`,
      });
    }
  }

  // 2. Tools inside tools { ... }
  const toolRe = /\btool\s+([A-Za-z_][A-Za-z0-9_]*)\s*\{([^}]*)\}/g;
  while ((m = toolRe.exec(masked)) !== null) {
    const name = m[1];
    const nameRel = m[0].indexOf(name, 4);
    const start = m.index + nameRel;
    const end = start + name.length;
    const { line, col } = offsetToLC(start);
    const body = m[2];
    const grab = (k) => {
      const km = body.match(new RegExp(`\\b${k}\\s*:\\s*([^\\n,}]+)`));
      return km ? km[1].trim() : null;
    };
    const parts = [];
    const tType = grab('type');
    if (tType) parts.push(tType);
    const dia = grab('dia');
    if (dia) parts.push(`dia: ${dia}`);
    const nose = grab('nose_rad');
    if (nose) parts.push(`nose_rad: ${nose}`);
    const wid = grab('width');
    if (wid) parts.push(`width: ${wid}`);
    const fl = grab('flutes');
    if (fl) parts.push(`${fl} flutes`);
    const loc = grab('flute_len');
    if (loc) parts.push(`LOC ${loc}`);
    const reach = grab('reach');
    if (reach) parts.push(`reach ${reach}`);
    const pitch = grab('pitch');
    if (pitch) parts.push(`pitch ${pitch}`);
    register(byIdent, name, {
      kind: 'tool',
      name,
      line,
      col,
      start,
      end,
      preview: parts.length > 0 ? parts.join(' · ') : `tool ${name}`,
    });
  }

  // 3. Contours
  const contRe = /\bcontour\s+([A-Za-z_][A-Za-z0-9_]*)\s*\{([^}]*)\}/g;
  while ((m = contRe.exec(masked)) !== null) {
    const name = m[1];
    const start = m.index + m[0].indexOf(name, 7);
    const end = start + name.length;
    const { line, col } = offsetToLC(start);
    const firstLine = (m[2].split('\n').map((s) => s.trim()).find(Boolean) || '2D contour').slice(0, 72);
    register(byIdent, name, {
      kind: 'contour',
      name,
      line,
      col,
      start,
      end,
      preview: firstLine,
    });
  }

  // 4. Profiles (Lathe)
  const profRe = /\bprofile\s+([A-Za-z_][A-Za-z0-9_]*)\s*(\([^)]*\))?\s*\{/g;
  while ((m = profRe.exec(masked)) !== null) {
    const name = m[1];
    const start = m.index + m[0].indexOf(name, 7);
    const end = start + name.length;
    const { line, col } = offsetToLC(start);
    const hdr = m[2] ? m[2].trim() : '';
    register(byIdent, name, {
      kind: 'profile',
      name,
      line,
      col,
      start,
      end,
      preview: hdr ? `lathe profile ${hdr}` : 'lathe profile',
    });
  }

  // 5. Macros
  const macRe = /\bmacro\s+([A-Za-z_][A-Za-z0-9_]*)\s*(\([^)]*\))/g;
  while ((m = macRe.exec(masked)) !== null) {
    const name = m[1];
    const start = m.index + m[0].indexOf(name, 5);
    const end = start + name.length;
    const { line, col } = offsetToLC(start);
    const sig = m[2].replace(/\s+/g, ' ').trim();
    register(byIdent, name, {
      kind: 'macro',
      name,
      line,
      col,
      start,
      end,
      preview: `macro ${name}${sig}`,
    });
  }

  // 6. Datum tags
  const dtRe = /\bdatum_tag\s*:\s*"([^"]+)"/g;
  while ((m = dtRe.exec(masked)) !== null) {
    const tag = m[1];
    const qPos = m[0].indexOf('"');
    const start = m.index + qPos + 1;
    const end = start + tag.length;
    const { line, col } = offsetToLC(start);
    register(byString, tag, {
      kind: 'datum_tag',
      name: tag,
      line,
      col,
      start,
      end,
      preview: `Datum tag "${tag}"`,
    });
  }

  // 7. Clamps
  const clampRe = /\bclamp\s*\([^)]*\bname\s*:\s*"([^"]+)"([^)]*)\)/g;
  while ((m = clampRe.exec(masked)) !== null) {
    const cname = m[1];
    const qPos = m[0].indexOf(`"${cname}"`);
    const start = m.index + qPos + 1;
    const end = start + cname.length;
    const { line, col } = offsetToLC(start);
    const atM = m[0].match(/\bat\s*:\s*\([^)]*\)/);
    register(byString, cname, {
      kind: 'clamp',
      name: cname,
      line,
      col,
      start,
      end,
      preview: atM ? `Clamp "${cname}" (${atM[0]})` : `Clamp "${cname}"`,
    });
  }

  // 8. Dowel pins
  const pinRe = /\bpin\s*\([^)]*\bname\s*:\s*"([^"]+)"([^)]*)\)/g;
  while ((m = pinRe.exec(masked)) !== null) {
    const pname = m[1];
    const qPos = m[0].indexOf(`"${pname}"`);
    const start = m.index + qPos + 1;
    const end = start + pname.length;
    const { line, col } = offsetToLC(start);
    const diaM = m[0].match(/\bdia\s*:\s*[^,)]+/);
    register(byString, pname, {
      kind: 'pin',
      name: pname,
      line,
      col,
      start,
      end,
      preview: diaM ? `Dowel pin "${pname}" (${diaM[0].trim()})` : `Dowel pin "${pname}"`,
    });
  }

  // 9. Setups (1-based index for `from_setup: N`)
  const setupRe = /\bsetup\s+"([^"]+)"/g;
  let setupIdx = 0;
  while ((m = setupRe.exec(masked)) !== null) {
    setupIdx++;
    const title = m[1];
    const qPos = m[0].indexOf('"');
    const start = m.index + qPos + 1;
    const end = start + title.length;
    const { line, col } = offsetToLC(start);
    register(bySetupIndex, setupIdx, {
      kind: 'setup',
      name: `Setup ${setupIdx}`,
      line,
      col,
      start,
      end,
      preview: `Setup ${setupIdx}: "${title}"`,
    }, true);
  }

  return { byIdent, byString, bySetupIndex, all, masked };
}

/**
 * Resolve the user-declared symbol definition referenced at character `offset`.
 * Supports identifiers, quoted strings (datum_tag / clamp / pin), and `from_setup: N`.
 */
export function resolveDefinitionAtOffset(source, offset, defs = null) {
  if (!source || offset < 0 || offset > source.length) return null;
  const index = defs || extractDefinitions(source);
  const masked = index.masked;

  // Ignore comments
  const probeIdx = Math.min(offset, Math.max(0, source.length - 1));
  if (masked[probeIdx] === ' ' && source[probeIdx] !== ' ' && source[probeIdx] !== '\t' && source[probeIdx] !== '\n') {
    return null;
  }

  const lineStart = source.lastIndexOf('\n', Math.max(0, offset - 1)) + 1;
  const lineEndRaw = source.indexOf('\n', offset);
  const lineEnd = lineEndRaw === -1 ? source.length : lineEndRaw;
  const lineText = masked.slice(lineStart, lineEnd);
  const rel = offset - lineStart;

  // 1. Check if inside a quoted string on this line ("D_HOLE_A", "left_strap", etc.)
  let inQ = false;
  let qStart = -1;
  for (let i = 0; i < lineText.length; i++) {
    const ch = lineText[i];
    if (inQ) {
      if (ch === '\\') { i++; continue; }
      if (ch === '"') {
        const qEnd = i;
        if (rel >= qStart && rel <= qEnd) {
          const content = lineText.slice(qStart + 1, qEnd);
          const def = index.byString.get(content);
          if (def) {
            const tokenStart = lineStart + qStart + 1;
            const tokenEnd = lineStart + qEnd;
            return {
              tokenStart,
              tokenEnd,
              def,
              isSelf: tokenStart === def.start && tokenEnd === def.end,
            };
          }
          return null;
        }
        inQ = false;
        qStart = -1;
      }
    } else if (ch === '"') {
      inQ = true;
      qStart = i;
    }
  }

  // 2. Check `from_setup: N`
  const fromSetupM = lineText.match(/\bfrom_setup\s*:\s*(\d+)/);
  if (fromSetupM) {
    const numStart = fromSetupM.index + fromSetupM[0].lastIndexOf(fromSetupM[1]);
    const numEnd = numStart + fromSetupM[1].length;
    if (rel >= numStart && rel <= numEnd) {
      const def = index.bySetupIndex.get(Number(fromSetupM[1]));
      if (def) {
        return {
          tokenStart: lineStart + numStart,
          tokenEnd: lineStart + numEnd,
          def,
          isSelf: false,
        };
      }
    }
  }

  // 3. Check identifier at offset (or immediately before offset for caret at end of word)
  const isIdentChar = (c) => Boolean(c && /[A-Za-z0-9_]/.test(c));
  let pos = offset;
  if (!isIdentChar(masked[pos]) && pos > 0 && isIdentChar(masked[pos - 1])) {
    pos -= 1;
  }
  if (!isIdentChar(masked[pos])) return null;

  let s = pos;
  while (s > 0 && isIdentChar(masked[s - 1])) s--;
  let e = pos + 1;
  while (e < masked.length && isIdentChar(masked[e])) e++;
  const ident = masked.slice(s, e);
  if (!/^[A-Za-z_]/.test(ident)) return null;

  // Don't resolve a key name (like `depth:`) or an op header (`pocket {`) as a variable ref
  const afterIdent = masked.slice(e, Math.min(masked.length, e + 6));
  const def = index.byIdent.get(ident);
  if (!def) return null;
  const isSelf = s === def.start && e === def.end;
  if (!isSelf && (/^\s*:/.test(afterIdent) || /^\s*\{/.test(afterIdent))) return null;

  return { tokenStart: s, tokenEnd: e, def, isSelf };
}

/**
 * Resolve rich IDE hover card info for BOTH user-declared symbols AND built-in ClearNC
 * operations, parameter keys, nested constructors/transforms, and structural keywords.
 */
export function resolveHoverInfo(source, offset, schema = null, defs = null, flavor = null) {
  if (!source || offset < 0 || offset > source.length) return null;
  const index = defs || extractDefinitions(source);

  // 1. User-declared symbol definition (navigable via Ctrl+Click / F12)
  const defHit = resolveDefinitionAtOffset(source, offset, index);
  if (defHit && defHit.def) {
    const { def, isSelf, tokenStart, tokenEnd } = defHit;
    return {
      kind: def.kind,
      title: def.name,
      detail: def.preview,
      meta: isSelf
        ? `Line ${def.line} · Definition`
        : `Line ${def.line} · Ctrl+Click or F12 to go to definition`,
      navigable: !isSelf,
      tokenStart,
      tokenEnd,
      def,
    };
  }

  // 2. Built-in ClearNC language elements (identifier at offset)
  const masked = index.masked;
  const isIdentChar = (c) => Boolean(c && /[A-Za-z0-9_]/.test(c));
  let pos = offset;
  if (!isIdentChar(masked[pos]) && pos > 0 && isIdentChar(masked[pos - 1])) {
    pos -= 1;
  }
  if (!isIdentChar(masked[pos])) return null;

  let s = pos;
  while (s > 0 && isIdentChar(masked[s - 1])) s--;
  let e = pos + 1;
  while (e < masked.length && isIdentChar(masked[e])) e++;
  const ident = masked.slice(s, e);
  if (!/^[A-Za-z_]/.test(ident)) return null;

  const effFlavor = flavor || (masked.match(/\bflavor\s*:\s*(lathe|mill_3axis)/)?.[1]) || 'mill_3axis';
  const isKeyHere = /^\s*:/.test(masked.slice(e, Math.min(masked.length, e + 6)));

  // 2a. Parameter / field key (followed by ':')
  if (isKeyHere) {
    const scope = analyzeCursorScope(source, s, schema, effFlavor);
    const af = scope.activeFrame;
    if (af.kind === 'op' && af.opName) {
      if (ident === 'datum_tag') {
        return {
          kind: 'param key',
          title: `${af.opName}.datum_tag`,
          detail: 'Publish this machined feature as a named datum tag for cross-setup referencing (Op 2 locate_datum).',
          meta: 'Expected: string · Optional',
          navigable: false,
          tokenStart: s,
          tokenEnd: e,
        };
      }
      const opSchema = findOperationSchema(schema, af.opName, effFlavor);
      const pr = opSchema?.params?.find((p) => p.name === ident);
      if (pr) {
        return {
          kind: 'param key',
          title: `${af.opName}.${pr.name}`,
          detail: pr.description || `Set ${pr.name} parameter.`,
          meta: `Expected: ${pr.unit_type || 'value'} · ${pr.required ? 'Required' : 'Optional'}`,
          navigable: false,
          tokenStart: s,
          tokenEnd: e,
        };
      }
    }
    if (af.kind === 'call' && af.callName && CALL_SCHEMAS[af.callName]) {
      const pr = CALL_SCHEMAS[af.callName].params.find((p) => p.name === ident);
      if (pr) {
        return {
          kind: 'arg',
          title: `${af.callName}(${pr.name}: …)`,
          detail: pr.desc,
          meta: pr.required ? 'Required argument' : 'Optional argument',
          navigable: false,
          tokenStart: s,
          tokenEnd: e,
        };
      }
    }
    const fieldLists = {
      program: PROGRAM_FIELDS,
      stock: effFlavor === 'lathe' ? STOCK_FIELDS_LATHE : STOCK_FIELDS_MILL,
      tool: getToolFieldsForType(scope.braceFrame?.typeValue, effFlavor),
      workholding: effFlavor === 'lathe' ? WORKHOLDING_FIELDS_LATHE : WORKHOLDING_FIELDS_MILL,
      datum: DATUM_FIELDS,
      safety: effFlavor === 'lathe' ? SAFETY_FIELDS_LATHE : SAFETY_FIELDS_MILL,
      defaults: effFlavor === 'lathe' ? DEFAULTS_FIELDS_LATHE : DEFAULTS_FIELDS_MILL,
    };
    const fl = fieldLists[af.kind];
    const fld = fl?.find((f) => f.name === ident);
    if (fld) {
      return {
        kind: `${af.kind} field`,
        title: `${af.kind}.${fld.name}`,
        detail: fld.desc,
        meta: fld.required ? 'Required field' : 'Optional field',
        navigable: false,
        tokenStart: s,
        tokenEnd: e,
      };
    }
  }

  // 2b. ClearNC operation
  const opSchema = schema ? findOperationSchema(schema, ident, effFlavor) : null;
  if (opSchema) {
    const pNames = (opSchema.params || []).map((p) => p.name).join(', ');
    return {
      kind: 'operation',
      title: opSchema.name,
      detail: opSchema.summary,
      meta: `${opSchema.category || opSchema.flavor} · Params: ${pNames}`,
      navigable: false,
      tokenStart: s,
      tokenEnd: e,
    };
  }

  // 2c. Nested constructor / pattern transform call
  if (CALL_SCHEMAS[ident]) {
    const cs = CALL_SCHEMAS[ident];
    return {
      kind: 'constructor',
      title: `${ident}(${cs.params.map((p) => p.name).join(', ')})`,
      detail: cs.desc,
      meta: 'ClearNC constructor / locator',
      navigable: false,
      tokenStart: s,
      tokenEnd: e,
    };
  }

  // 2d. Structural keyword
  if (KEYWORD_DOCS[ident]) {
    return {
      kind: 'keyword',
      title: ident,
      detail: KEYWORD_DOCS[ident],
      meta: 'ClearNC v1 syntax',
      navigable: false,
      tokenStart: s,
      tokenEnd: e,
    };
  }

  // 2e. Known enum/locator value
  if (VALUE_DOCS[ident]) {
    return {
      kind: 'value',
      title: ident,
      detail: VALUE_DOCS[ident],
      meta: 'ClearNC built-in option',
      navigable: false,
      tokenStart: s,
      tokenEnd: e,
    };
  }

  return null;
}
