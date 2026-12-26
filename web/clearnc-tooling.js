/**
 * ClearNC Studio Tooling, Material, Stock & Workholding Data Layer
 *
 * Canonical schemas, validators, curated metric starter toolkits, workholding presets,
 * machine-profile adapters, and ClearNC `tool_offsets` map generation.
 *
 * Zero external dependencies. Self-contained ES module.
 */

export const TOOL_CRIB_SCHEMA = 'clearnc-tool-crib-v1';

export const MILL_TOOL_CATEGORIES = [
  { id: 'face_mill', label: 'Face Mill' },
  { id: 'end_mill', label: 'Flat End Mill' },
  { id: 'ball_end_mill', label: 'Ball End Mill' },
  { id: 'chamfer_mill', label: 'Chamfer Mill' },
  { id: 'spot_drill', label: 'Spot Drill' },
  { id: 'drill_bit', label: 'Twist Drill' },
  { id: 'u_drill', label: 'Indexable U-Drill' },
  { id: 'tap', label: 'Rigid Tap' },
  { id: 'touch_probe', label: '3D Touch Probe' },
];

export const LATHE_TOOL_TYPES = [
  { id: 'od_turn', label: 'OD Turning' },
  { id: 'id_bore', label: 'ID Boring Bar' },
  { id: 'od_groove', label: 'OD Grooving' },
  { id: 'id_groove', label: 'ID Grooving' },
  { id: 'part_off', label: 'Part-Off Blade' },
  { id: 'od_thread', label: 'OD Threading' },
  { id: 'id_thread', label: 'ID Threading' },
  { id: 'center_drill', label: 'Center Drill' },
  { id: 'twist_drill', label: 'Twist Drill' },
  { id: 'u_drill', label: 'Indexable U-Drill' },
  { id: 'tap', label: 'Tap' },
  { id: 'touch_probe', label: 'Touch Probe' },
];

export const PROBE_PROTOCOLS = [
  { id: 'auto', label: 'Auto (Match Controller)' },
  { id: 'renishaw', label: 'Renishaw Inspection Plus' },
  { id: 'mitsubishi', label: 'Mitsubishi M80 / M700' },
  { id: 'fanuc', label: 'Fanuc Macro B' },
  { id: 'haas', label: 'Haas WIPS' },
  { id: 'heidenhain', label: 'Heidenhain TCH PROBE' },
  { id: 'siemens', label: 'Siemens CYCLE977/978' },
];

const PROBE_PROTOCOL_SET = new Set(PROBE_PROTOCOLS.map((p) => p.id));

export const TOOL_MATERIALS = [
  { id: 'carbide', label: 'Solid Carbide' },
  { id: 'coated_carbide', label: 'Coated Solid Carbide (TiAlN / AlTiN)' },
  { id: 'indexable', label: 'Indexable Carbide' },
  { id: 'hss_co', label: 'Cobalt HSS (M35 / M42)' },
  { id: 'hss', label: 'Plain HSS (M2 Uncoated)' },
];

export function normalizeToolMaterial(raw, defaultMaterial = 'carbide') {
  const key = String(raw || '')
    .trim()
    .toLowerCase()
    .replace(/[\s-]+/g, '_');
  if (key === 'hss' || key === 'm2' || key === 'hss_m2' || key === 'hss_oxide') return 'hss';
  if (key === 'hss_co' || key === 'hssco' || key === 'cobalt' || key === 'm35' || key === 'm42') {
    return 'hss_co';
  }
  if (key === 'coated_carbide' || key === 'tialn' || key === 'altin') return 'coated_carbide';
  if (key === 'indexable' || key === 'indexable_carbide') return 'indexable';
  if (key === 'carbide' || key === 'solid_carbide') return 'carbide';
  return defaultMaterial;
}

export const UDRILL_METRIC_PRESETS = [
  {
    id: 'udrill_16_3d',
    label: 'Ø16 3×D',
    assembly_id: 'UD-16-3D',
    name: 'Ø16mm 3×D Indexable U-Drill (Flat Nose, 2 Inserts, TSC)',
    diameter_mm: 16,
    ld_ratio: 3,
    flutes: 2,
    insert_count: 2,
    flute_length_mm: 48,
    reach_mm: 60,
    max_depth_mm: 48,
    max_reach_mm: 60,
    shank_diameter_mm: 20,
    holder_diameter_mm: 42,
    angle_deg: 180,
    nose_geometry: 'flat',
    nose_rad_mm: 0.4,
    tool_material: 'indexable',
    coolant_type: 'through_spindle',
    through_coolant: true,
    eccentric_boring: true,
  },
  {
    id: 'udrill_20_3d',
    label: 'Ø20 3×D',
    assembly_id: 'UD-20-3D',
    name: 'Ø20mm 3×D Indexable U-Drill (Flat Nose, 2 Inserts, TSC)',
    diameter_mm: 20,
    ld_ratio: 3,
    flutes: 2,
    insert_count: 2,
    flute_length_mm: 60,
    reach_mm: 72,
    max_depth_mm: 60,
    max_reach_mm: 72,
    shank_diameter_mm: 25,
    holder_diameter_mm: 48,
    angle_deg: 180,
    nose_geometry: 'flat',
    nose_rad_mm: 0.4,
    tool_material: 'indexable',
    coolant_type: 'through_spindle',
    through_coolant: true,
    eccentric_boring: true,
  },
  {
    id: 'udrill_25_4d',
    label: 'Ø25 4×D',
    assembly_id: 'UD-25-4D',
    name: 'Ø25mm 4×D Indexable U-Drill (Flat Nose, 2 Inserts, TSC)',
    diameter_mm: 25,
    ld_ratio: 4,
    flutes: 2,
    insert_count: 2,
    flute_length_mm: 100,
    reach_mm: 114,
    max_depth_mm: 100,
    max_reach_mm: 114,
    shank_diameter_mm: 25,
    holder_diameter_mm: 52,
    angle_deg: 180,
    nose_geometry: 'flat',
    nose_rad_mm: 0.4,
    tool_material: 'indexable',
    coolant_type: 'through_spindle',
    through_coolant: true,
    eccentric_boring: true,
  },
  {
    id: 'udrill_32_3d',
    label: 'Ø32 3×D',
    assembly_id: 'UD-32-3D',
    name: 'Ø32mm 3×D Indexable U-Drill (Flat Nose, 2 Inserts, TSC)',
    diameter_mm: 32,
    ld_ratio: 3,
    flutes: 2,
    insert_count: 2,
    flute_length_mm: 96,
    reach_mm: 112,
    max_depth_mm: 96,
    max_reach_mm: 112,
    shank_diameter_mm: 32,
    holder_diameter_mm: 60,
    angle_deg: 180,
    nose_geometry: 'flat',
    nose_rad_mm: 0.8,
    tool_material: 'indexable',
    coolant_type: 'through_spindle',
    through_coolant: true,
    eccentric_boring: true,
  },
];

export const MATERIAL_PRESETS = [
  {
    family: 'aluminum',
    label: 'Aluminum',
    grades: [
      { id: 'AL6061-T6', label: '6061-T6 (General Purpose)' },
      { id: 'AL7075-T6', label: '7075-T6 (Aerospace High-Strength)' },
      { id: 'AL5083', label: '5083 (Plate / Marine)' },
    ],
  },
  {
    family: 'steel',
    label: 'Carbon / Alloy Steel',
    grades: [
      { id: 'EN8', label: 'EN8 / 080M40 (Medium Carbon)' },
      { id: '1018', label: 'AISI 1018 (Mild Steel)' },
      { id: '4140', label: 'AISI 4140 (Pre-Hard Chromoly)' },
    ],
  },
  {
    family: 'stainless',
    label: 'Stainless Steel',
    grades: [
      { id: 'SS304', label: '304 Austenitic Stainless' },
      { id: 'SS316L', label: '316L Marine / Medical Stainless' },
      { id: '17-4PH', label: '17-4 PH Precipitation Hardened' },
    ],
  },
  {
    family: 'brass',
    label: 'Brass / Copper',
    grades: [
      { id: 'C36000', label: 'C36000 Free-Machining Brass' },
      { id: 'C11000', label: 'C11000 Electrolytic Copper' },
    ],
  },
  {
    family: 'titanium',
    label: 'Titanium',
    grades: [
      { id: 'Ti-6Al-4V', label: 'Ti-6Al-4V (Grade 5)' },
    ],
  },
  {
    family: 'plastic',
    label: 'Engineering Plastic',
    grades: [
      { id: 'POM-C', label: 'Delrin / Acetal (POM-C)' },
      { id: 'PEEK', label: 'PEEK (High-Temp Polymer)' },
    ],
  },
];

export const MILL_WORKHOLDING_TYPES = [
  { id: 'hard_vise', label: 'Hard Vise + Parallels' },
  { id: 'soft_jaws', label: 'Machined Soft Jaws' },
  { id: 'toe_clamps', label: 'Toe / Strap Clamps' },
];

export const LATHE_CHUCK_TYPES = [
  { id: 'hard_jaws', label: '3-Jaw Chuck (Hard Jaws)' },
  { id: 'soft_jaws', label: '3-Jaw Chuck (Bored Soft Jaws)' },
  { id: 'collet_chuck', label: 'Collet Chuck (5C / ER / 16C)' },
];

const MILL_CATEGORY_SET = new Set(MILL_TOOL_CATEGORIES.map((c) => c.id));
const LATHE_TYPE_SET = new Set(LATHE_TOOL_TYPES.map((t) => t.id));
const VALID_FLAVORS = new Set(['mill_3axis', 'mill_5axis', 'lathe', 'mill_turn']);

function toPosNum(val, fallback) {
  const n = Number(val);
  return Number.isFinite(n) && n > 0 ? Math.round(n * 10000) / 10000 : fallback;
}

function toNonNegNum(val, fallback) {
  const n = Number(val);
  return Number.isFinite(n) && n >= 0 ? Math.round(n * 10000) / 10000 : fallback;
}

function toOptPosNum(val) {
  if (val === null || val === undefined || val === '') return null;
  const n = Number(val);
  return Number.isFinite(n) && n > 0 ? Math.round(n * 10000) / 10000 : null;
}

function toIntInRange(val, min, max, fallback) {
  const n = Math.round(Number(val));
  if (!Number.isFinite(n)) return fallback;
  return Math.min(max, Math.max(min, n));
}

export function isLatheFlavor(flavor) {
  return flavor === 'lathe';
}

export function sanitizeAssemblyId(raw, fallback = 'T1') {
  const cleaned = String(raw || '')
    .trim()
    .replace(/[^A-Za-z0-9_\-.]/g, '_')
    .slice(0, 48);
  return cleaned || fallback;
}

/**
 * Sanitize a 3-axis / 5-axis milling magazine tool entry into the canonical schema.
 */
export function sanitizeMillTool(raw = {}, fallbackIndex = 1) {
  const rawCat = raw.category === 'indexable_drill' ? 'u_drill' : raw.category;
  const category = MILL_CATEGORY_SET.has(rawCat) ? rawCat : 'end_mill';
  const isUDrill = category === 'u_drill';
  const isTouchProbe = category === 'touch_probe';
  const toolNum = toIntInRange(raw.tool_number ?? raw.pocket, 1, 999, fallbackIndex);
  const pocket = toIntInRange(raw.pocket ?? toolNum, 1, 999, toolNum);
  const lengthOffset = toIntInRange(raw.length_offset_number, 1, 999, toolNum);
  const diaOffset = toIntInRange(raw.diameter_offset_number, 1, 999, toolNum);
  const diameter = isTouchProbe
    ? toPosNum(raw.stylus_dia ?? raw.stylus_dia_mm ?? raw.dia ?? raw.diameter_mm, 6)
    : toPosNum(raw.diameter_mm, category === 'face_mill' ? 50 : isUDrill ? 20 : 10);
  const flutes = toIntInRange(raw.flutes, 1, 24, isTouchProbe ? 1 : category === 'drill_bit' || category === 'spot_drill' || isUDrill ? 2 : 3);
  const stylusLen = isTouchProbe
    ? toPosNum(raw.stylus_len ?? raw.stylus_len_mm ?? raw.reach ?? raw.reach_mm, 50)
    : null;
  const fluteLen = isTouchProbe
    ? Math.min(stylusLen, toPosNum(raw.flute_length_mm, stylusLen))
    : toPosNum(raw.flute_length_mm, isUDrill ? Math.round(diameter * 3) : Math.max(diameter * 2.5, 16));
  const reach = isTouchProbe
    ? stylusLen
    : toPosNum(raw.reach_mm, isUDrill ? Math.max(fluteLen + 12, Math.round(diameter * 3.6)) : Math.max(fluteLen + 12, 40));
  const defaultShank = isTouchProbe ? 16 : isUDrill ? (diameter <= 16 ? 20 : diameter <= 25 ? 25 : Math.max(32, diameter)) : diameter;
  const shank = toPosNum(raw.shank_diameter_mm, defaultShank);
  const holder = toPosNum(raw.holder_diameter_mm, isTouchProbe ? 52 : Math.max(shank + 22, 32));
  const toolMaterial = normalizeToolMaterial(
    raw.tool_material ?? raw.material,
    isUDrill || category === 'face_mill' ? 'indexable' : 'carbide'
  );
  const rawCompMode = String(raw.comp_mode || '').trim().toLowerCase().replace(/-/g, '_');
  const compMode =
    rawCompMode === 'wear'
      ? 'wear'
      : rawCompMode === 'controller' || rawCompMode === 'control' || rawCompMode === 'in_control' || rawCompMode === 'crc'
        ? 'controller'
        : rawCompMode === 'cam' || rawCompMode === 'computer' || rawCompMode === 'g40'
          ? 'cam'
          : null;
  const depthRef = ['full_dia', 'tip'].includes(String(raw.depth_ref || '').trim().toLowerCase())
    ? String(raw.depth_ref).trim().toLowerCase()
    : null;
  const maxStepOverPct = toOptPosNum(raw.max_step_over_pct ?? raw.max_step_over);
  const tipRad =
    raw.tip_rad_mm !== undefined && raw.tip_rad_mm !== null && raw.tip_rad_mm !== ''
      ? toNonNegNum(raw.tip_rad_mm, 0)
      : null;
  const centerCutting =
    raw.center_cutting === undefined
      ? category !== 'face_mill'
      : Boolean(raw.center_cutting);
  const pitch = category === 'tap' ? toPosNum(raw.pitch_mm, 1.25) : toOptPosNum(raw.pitch_mm);
  const defaultMillAngle =
    category === 'spot_drill' || category === 'chamfer_mill'
      ? 90
      : category === 'drill_bit'
        ? 118
        : isUDrill
          ? 180
          : null;
  const angleDeg =
    toOptPosNum(raw.angle_deg) !== null ? toOptPosNum(raw.angle_deg) : defaultMillAngle;
  const assemblyId = sanitizeAssemblyId(raw.assembly_id || raw.id, isTouchProbe ? `PROBE-${toolNum}` : `T${toolNum}`);
  const name = String(
    raw.name ||
      (isTouchProbe
        ? `3D Touch Probe (Ø${diameter} Ruby)`
        : isUDrill
          ? `Ø${diameter}mm Indexable U-Drill`
          : `${diameter}mm ${category.replace(/_/g, ' ')}`)
  ).trim() || assemblyId;

  const out = {
    assembly_id: assemblyId,
    name,
    category,
    diameter_mm: diameter,
    flutes,
    flute_length_mm: fluteLen,
    reach_mm: reach,
    shank_diameter_mm: shank,
    holder_diameter_mm: holder,
    tool_material: toolMaterial,
    pocket,
    tool_number: toolNum,
    length_offset_number: lengthOffset,
    diameter_offset_number: diaOffset,
    referenced: Boolean(raw.referenced),
  };
  if (pitch !== null) out.pitch_mm = pitch;
  if (angleDeg !== null) out.angle_deg = angleDeg;
  if (compMode !== null) out.comp_mode = compMode;
  if (depthRef !== null) out.depth_ref = depthRef;
  if (maxStepOverPct !== null) out.max_step_over_pct = Math.min(100, Math.max(5, maxStepOverPct));
  if (tipRad !== null) out.tip_rad_mm = tipRad;
  const neckDia = toOptPosNum(raw.neck_diameter_mm ?? raw.neck_dia_mm);
  const neckLen = toOptPosNum(raw.neck_length_mm ?? raw.neck_len_mm);
  if (neckDia !== null) out.neck_diameter_mm = neckDia;
  if (neckLen !== null) out.neck_length_mm = neckLen;
  if (raw.center_cutting !== undefined || category === 'face_mill') {
    out.center_cutting = centerCutting;
  }
  if (isUDrill) {
    out.nose_geometry = 'flat';
    out.insert_count = toIntInRange(raw.insert_count ?? flutes, 1, 8, 2);
    out.through_coolant = raw.through_coolant !== false;
    out.coolant_type = raw.coolant_type || 'through_spindle';
    out.ld_ratio = toPosNum(raw.ld_ratio, Math.round((fluteLen / diameter) * 10) / 10);
  }
  if (isTouchProbe) {
    const rawProto = String(raw.probe_protocol || 'auto').trim().toLowerCase();
    out.stylus_dia = diameter;
    out.stylus_len = stylusLen;
    out.probe_protocol = PROBE_PROTOCOL_SET.has(rawProto) ? rawProto : 'auto';
    out.approach_feed = toPosNum(raw.approach_feed ?? raw.approach_feed_mm_min, 1500);
    out.measure_feed = toPosNum(raw.measure_feed ?? raw.measure_feed_mm_min, 150);
    out.overtravel = toPosNum(raw.overtravel ?? raw.overtravel_mm, 3);
  }
  return out;
}

/**
 * Sanitize a CNC lathe turret tool entry into the canonical schema.
 */
export function sanitizeLatheTool(raw = {}, fallbackIndex = 1) {
  const rawType = (raw.type || raw.category) === 'indexable_drill' ? 'u_drill' : (raw.type || raw.category);
  const type = LATHE_TYPE_SET.has(rawType) ? rawType : 'od_turn';
  const isUDrill = type === 'u_drill';
  const isTouchProbe = type === 'touch_probe';
  const toolNum = toIntInRange(raw.tool_number ?? raw.station ?? raw.pocket, 1, 99, fallbackIndex);
  const lengthOffset = toIntInRange(raw.length_offset_number, 1, 99, toolNum);
  const hand = raw.hand === 'right' ? 'right' : raw.hand === 'neutral' ? 'neutral' : isUDrill || isTouchProbe ? 'neutral' : 'left';
  const mounting = raw.mounting === 'inverted' ? 'inverted' : 'upright';
  const isCenterline = type === 'center_drill' || type === 'twist_drill' || isUDrill || type === 'tap';
  const isInternal = type === 'id_bore' || type === 'id_groove' || type === 'id_thread';
  const isGrooveOrPart = type === 'od_groove' || type === 'id_groove' || type === 'part_off';

  const defaultTip = isCenterline || isTouchProbe ? 7 : isInternal ? 2 : 3;
  const tipDirection = toIntInRange(raw.tip_direction, 1, 8, defaultTip);
  const noseComp = raw.nose_comp === undefined ? !(isCenterline || isTouchProbe) : Boolean(raw.nose_comp);
  const assemblyId = sanitizeAssemblyId(raw.assembly_id || raw.id, isTouchProbe ? `PROBE-${toolNum}` : `L${toolNum}`);
  const name = String(
    raw.name ||
      (isTouchProbe
        ? `T${String(toolNum).padStart(2, '0')} Turret Touch Probe`
        : isUDrill
          ? `T${String(toolNum).padStart(2, '0')} Indexable U-Drill`
          : `T${String(toolNum).padStart(2, '0')} ${type.replace(/_/g, ' ')}`)
  ).trim() || assemblyId;

  const out = {
    assembly_id: assemblyId,
    name,
    type,
    tool_number: toolNum,
    length_offset_number: lengthOffset,
    nose_rad_mm: isUDrill ? toNonNegNum(raw.nose_rad_mm, 0.4) : isCenterline || isTouchProbe ? toNonNegNum(raw.nose_rad_mm, 0) : toPosNum(raw.nose_rad_mm, 0.4),
    hand,
    mounting,
    tip_direction: tipDirection,
    nose_comp: noseComp,
    referenced: Boolean(raw.referenced),
  };

  if (isTouchProbe) {
    const stylusDia = toPosNum(raw.stylus_dia ?? raw.stylus_dia_mm ?? raw.dia ?? raw.diameter_mm, 6);
    const stylusLen = toPosNum(raw.stylus_len ?? raw.stylus_len_mm ?? raw.reach ?? raw.reach_mm ?? raw.max_reach_mm, 50);
    const rawProto = String(raw.probe_protocol || 'auto').trim().toLowerCase();
    out.diameter_mm = stylusDia;
    out.stylus_dia = stylusDia;
    out.stylus_len = stylusLen;
    out.max_reach_mm = stylusLen;
    out.probe_protocol = PROBE_PROTOCOL_SET.has(rawProto) ? rawProto : 'auto';
    out.approach_feed = toPosNum(raw.approach_feed ?? raw.approach_feed_mm_min, 1500);
    out.measure_feed = toPosNum(raw.measure_feed ?? raw.measure_feed_mm_min, 150);
    out.overtravel = toPosNum(raw.overtravel ?? raw.overtravel_mm, 3);
    return out;
  }

  if (isInternal) {
    out.min_bore_mm = toPosNum(raw.min_bore_mm, 16);
    out.max_reach_mm = toPosNum(raw.max_reach_mm, 65);
  } else if (toOptPosNum(raw.min_bore_mm) !== null) {
    out.min_bore_mm = toOptPosNum(raw.min_bore_mm);
  }
  if (toOptPosNum(raw.max_reach_mm) !== null && !out.max_reach_mm) {
    out.max_reach_mm = toOptPosNum(raw.max_reach_mm);
  }
  if (isGrooveOrPart) {
    out.width_mm = toPosNum(raw.width_mm, 3.0);
    out.max_depth_mm = toPosNum(raw.max_depth_mm, type === 'part_off' ? 35 : 14);
  } else {
    if (toOptPosNum(raw.width_mm) !== null) out.width_mm = toOptPosNum(raw.width_mm);
    if (toOptPosNum(raw.max_depth_mm) !== null) out.max_depth_mm = toOptPosNum(raw.max_depth_mm);
  }
  if (isCenterline) {
    out.diameter_mm = toPosNum(raw.diameter_mm, type === 'center_drill' ? 3.15 : isUDrill ? 20 : 10);
    out.max_depth_mm = toPosNum(raw.max_depth_mm, type === 'center_drill' ? 8 : isUDrill ? Math.round(out.diameter_mm * 3) : 60);
    if (type === 'center_drill') {
      out.angle_deg = toPosNum(raw.angle_deg, 60);
      out.body_dia_mm = toPosNum(raw.body_dia_mm, Math.round(Math.max(out.diameter_mm * 2.5, out.diameter_mm + 3) * 100) / 100);
      out.pilot_len_mm = toPosNum(raw.pilot_len_mm, out.diameter_mm);
    } else if (type === 'twist_drill') {
      out.angle_deg = toPosNum(raw.angle_deg, 118);
    } else if (isUDrill) {
      out.angle_deg = toPosNum(raw.angle_deg, 180);
      out.flutes = toIntInRange(raw.flutes, 1, 8, 2);
      out.insert_count = toIntInRange(raw.insert_count ?? out.flutes, 1, 8, 2);
      out.max_reach_mm = toPosNum(raw.max_reach_mm, Math.max(out.max_depth_mm + 12, Math.round(out.diameter_mm * 3.6)));
      out.nose_geometry = 'flat';
      out.through_coolant = raw.through_coolant !== false;
      out.coolant_type = raw.coolant_type || 'through_spindle';
      out.eccentric_boring = raw.eccentric_boring !== false;
      out.ld_ratio = toPosNum(raw.ld_ratio, Math.round((out.max_depth_mm / out.diameter_mm) * 10) / 10);
    }
    if (type === 'tap') {
      out.pitch_mm = toPosNum(raw.pitch_mm, 1.5);
    }
  } else if (toOptPosNum(raw.diameter_mm) !== null) {
    out.diameter_mm = toOptPosNum(raw.diameter_mm);
  }
  if (!isCenterline && toOptPosNum(raw.angle_deg) !== null) {
    out.angle_deg = toOptPosNum(raw.angle_deg);
  }
  if (type === 'od_thread' || type === 'id_thread') {
    if (toOptPosNum(raw.pitch_mm) !== null) out.pitch_mm = toOptPosNum(raw.pitch_mm);
  }

  return out;
}

/**
 * Instantiate a sanitized metric indexable U-drill from `UDRILL_METRIC_PRESETS`
 * for either milling or lathe Tool Cribs.
 */
export function createUDrillFromPreset(presetId, flavor = 'mill_3axis', slotNumber = 1) {
  const preset = UDRILL_METRIC_PRESETS.find((p) => p.id === presetId || p.assembly_id === presetId) || UDRILL_METRIC_PRESETS[1];
  const slot = toIntInRange(slotNumber, 1, isLatheFlavor(flavor) ? 99 : 999, 1);
  if (isLatheFlavor(flavor)) {
    return sanitizeLatheTool(
      {
        ...preset,
        type: 'u_drill',
        tool_number: slot,
        length_offset_number: slot,
        hand: 'neutral',
        mounting: 'upright',
        tip_direction: 7,
        nose_comp: false,
      },
      slot
    );
  }
  return sanitizeMillTool(
    {
      ...preset,
      category: 'u_drill',
      pocket: slot,
      tool_number: slot,
      length_offset_number: slot,
      diameter_offset_number: slot,
    },
    slot
  );
}

export function sanitizeTool(raw, flavor = 'mill_3axis', fallbackIndex = 1) {
  return isLatheFlavor(flavor)
    ? sanitizeLatheTool(raw, fallbackIndex)
    : sanitizeMillTool(raw, fallbackIndex);
}

/**
 * Validate a tool entry before saving in the Tool Crib UI.
 * @returns {{ valid: boolean, errors: string[] }}
 */
export function validateTool(tool, flavor = 'mill_3axis') {
  const errors = [];
  if (!tool || typeof tool !== 'object') {
    return { valid: false, errors: ['Tool entry must be an object.'] };
  }
  if (!String(tool.assembly_id || '').trim()) {
    errors.push('Assembly ID / logical name is required.');
  }
  if (!String(tool.name || '').trim()) {
    errors.push('Display name is required.');
  }
  const tNum = Number(tool.tool_number);
  if (!Number.isInteger(tNum) || tNum < 1 || tNum > 999) {
    errors.push('Tool number must be an integer between 1 and 999.');
  }
  const hNum = Number(tool.length_offset_number);
  if (!Number.isInteger(hNum) || hNum < 1 || hNum > 999) {
    errors.push('Length offset (H / YY) must be an integer between 1 and 999.');
  }

  if (isLatheFlavor(flavor)) {
    if (!LATHE_TYPE_SET.has(tool.type)) {
      errors.push(`Unsupported lathe tool type "${tool.type}".`);
    }
    if (tool.type === 'touch_probe') {
      const sDia = Number(tool.stylus_dia ?? tool.dia ?? tool.diameter_mm);
      if (!(sDia > 0)) errors.push('Ruby stylus diameter (mm) must be > 0.');
      const sLen = Number(tool.stylus_len ?? tool.reach ?? tool.reach_mm ?? tool.max_reach_mm);
      if (!(sLen > 0)) errors.push('Stylus length / reach (mm) must be > 0.');
      if (tool.probe_protocol !== undefined && tool.probe_protocol !== '' && !PROBE_PROTOCOL_SET.has(String(tool.probe_protocol).toLowerCase())) {
        errors.push(`Unsupported probe protocol "${tool.probe_protocol}".`);
      }
      if (tool.approach_feed !== undefined && tool.approach_feed !== '' && !(Number(tool.approach_feed) > 0)) {
        errors.push('Approach feed (mm/min) must be > 0.');
      }
      if (tool.measure_feed !== undefined && tool.measure_feed !== '' && !(Number(tool.measure_feed) > 0)) {
        errors.push('Measure feed (mm/min) must be > 0.');
      }
      if (tool.overtravel !== undefined && tool.overtravel !== '' && !(Number(tool.overtravel) > 0)) {
        errors.push('Overtravel (mm) must be > 0.');
      }
      return { valid: errors.length === 0, errors };
    }
    const tip = Number(tool.tip_direction);
    if (!Number.isInteger(tip) || tip < 1 || tip > 8) {
      errors.push('ISO tip direction must be an integer from 1 to 8.');
    }
    if (tool.hand !== 'right' && tool.hand !== 'left' && tool.hand !== 'neutral') {
      errors.push('Tool hand must be "right", "left", or "neutral".');
    }
    if (tool.mounting !== undefined && tool.mounting !== 'inverted' && tool.mounting !== 'upright') {
      errors.push('Tool mounting must be "inverted" or "upright".');
    }
    if (['od_groove', 'id_groove', 'part_off'].includes(tool.type)) {
      if (!(Number(tool.width_mm) > 0)) errors.push('Blade / insert width (mm) must be > 0.');
      if (!(Number(tool.max_depth_mm) > 0)) errors.push('Max radial depth (mm) must be > 0.');
    }
    if (['id_bore', 'id_groove', 'id_thread'].includes(tool.type)) {
      if (!(Number(tool.min_bore_mm) > 0)) errors.push('Minimum bore diameter (mm) must be > 0.');
    }
    if (['center_drill', 'twist_drill', 'u_drill', 'tap'].includes(tool.type)) {
      if (!(Number(tool.diameter_mm) > 0)) errors.push('Drill / tap diameter (mm) must be > 0.');
    }
    if (tool.angle_deg !== undefined && tool.angle_deg !== '' && tool.angle_deg !== null) {
      const ang = Number(tool.angle_deg);
      if (!Number.isFinite(ang) || ang < 10 || ang > 180) {
        errors.push('Included angle (°) must be between 10 and 180.');
      }
    }
    if (tool.type === 'center_drill' && tool.body_dia_mm !== undefined && tool.body_dia_mm !== '' && tool.body_dia_mm !== null) {
      if (!(Number(tool.body_dia_mm) > Number(tool.diameter_mm || 0))) {
        errors.push('Center drill body diameter (mm) must be larger than pilot diameter.');
      }
    }
    if (tool.type === 'tap' && !(Number(tool.pitch_mm) > 0)) {
      errors.push('Tap pitch (mm) must be > 0.');
    }
  } else {
    if (!MILL_CATEGORY_SET.has(tool.category)) {
      errors.push(`Unsupported milling tool category "${tool.category}".`);
    }
    const dNum = Number(tool.diameter_offset_number);
    if (!Number.isInteger(dNum) || dNum < 1 || dNum > 999) {
      errors.push('Diameter offset (D) must be an integer between 1 and 999.');
    }
    if (tool.category === 'touch_probe') {
      const sDia = Number(tool.stylus_dia ?? tool.dia ?? tool.diameter_mm);
      if (!(sDia > 0)) errors.push('Ruby stylus diameter (mm) must be > 0.');
      const sLen = Number(tool.stylus_len ?? tool.reach ?? tool.reach_mm);
      if (!(sLen > 0)) errors.push('Stylus length / reach (mm) must be > 0.');
      if (tool.probe_protocol !== undefined && tool.probe_protocol !== '' && !PROBE_PROTOCOL_SET.has(String(tool.probe_protocol).toLowerCase())) {
        errors.push(`Unsupported probe protocol "${tool.probe_protocol}".`);
      }
      if (tool.approach_feed !== undefined && tool.approach_feed !== '' && !(Number(tool.approach_feed) > 0)) {
        errors.push('Approach feed (mm/min) must be > 0.');
      }
      if (tool.measure_feed !== undefined && tool.measure_feed !== '' && !(Number(tool.measure_feed) > 0)) {
        errors.push('Measure feed (mm/min) must be > 0.');
      }
      if (tool.overtravel !== undefined && tool.overtravel !== '' && !(Number(tool.overtravel) > 0)) {
        errors.push('Overtravel (mm) must be > 0.');
      }
      return { valid: errors.length === 0, errors };
    }
    if (!(Number(tool.diameter_mm) > 0)) {
      errors.push('Cutter diameter (mm) must be > 0.');
    }
    if (!(Number(tool.flute_length_mm) > 0)) {
      errors.push('Flute length (mm) must be > 0.');
    }
    if (!(Number(tool.reach_mm) > 0)) {
      errors.push('Usable reach (mm) must be > 0.');
    } else if (Number(tool.reach_mm) < Number(tool.flute_length_mm)) {
      errors.push('Usable reach (mm) must be >= flute length (mm).');
    }
    if (tool.category === 'tap' && !(Number(tool.pitch_mm) > 0)) {
      errors.push('Tap pitch (mm) must be > 0.');
    }
    if (tool.angle_deg !== undefined && tool.angle_deg !== '' && tool.angle_deg !== null) {
      const ang = Number(tool.angle_deg);
      if (!Number.isFinite(ang) || ang < 10 || ang > 180) {
        errors.push('Included angle (°) must be between 10 and 180.');
      }
    }
  }

  return { valid: errors.length === 0, errors };
}

/**
 * Curated physical tool crib matching the shop Mitsubishi M80 VMC real cutters
 * proven on production stainless (SUS304) and aluminum parts (MOCHA / plate fixtures).
 * Contains strictly real physical tools — plain M2 HSS Miranda drills explicitly tagged `hss`
 * so ClearNC enforces safe SUS304 cutting speeds (6–9 m/min) and prevents drill burnout.
 */
export function createInternalShopM80MillCrib(now = Date.now()) {
  const shopTools = [
    {
      assembly_id: 'face_63',
      name: 'Ø63mm 5F Face Mill (TABIKUT APMT1604 R0.8)',
      category: 'face_mill',
      diameter_mm: 63,
      flutes: 5,
      flute_length_mm: 10,
      reach_mm: 45,
      shank_diameter_mm: 22,
      holder_diameter_mm: 63,
      tool_material: 'indexable',
      max_step_over_pct: 60,
      center_cutting: false,
      pocket: 1,
      tool_number: 1,
      length_offset_number: 1,
      diameter_offset_number: 1,
    },
    {
      assembly_id: 'rough_12',
      name: 'Ø12mm 4F Coated Carbide Rougher (FL45)',
      category: 'end_mill',
      diameter_mm: 12,
      flutes: 4,
      flute_length_mm: 45,
      reach_mm: 45,
      shank_diameter_mm: 12,
      holder_diameter_mm: 40,
      tool_material: 'coated_carbide',
      comp_mode: 'wear',
      center_cutting: true,
      pocket: 2,
      tool_number: 2,
      length_offset_number: 2,
      diameter_offset_number: 2,
    },
    {
      assembly_id: 'drill_65',
      name: 'Ø6.5mm Miranda M2 Plain HSS Twist Drill (118°)',
      category: 'drill_bit',
      diameter_mm: 6.5,
      flutes: 2,
      flute_length_mm: 35,
      reach_mm: 42,
      shank_diameter_mm: 6.5,
      holder_diameter_mm: 36,
      angle_deg: 118,
      depth_ref: 'full_dia',
      tool_material: 'hss',
      pocket: 3,
      tool_number: 3,
      length_offset_number: 3,
      diameter_offset_number: 3,
    },
    {
      assembly_id: 'slot_8',
      name: 'Ø8mm 3F Coated Carbide End Mill (FL23)',
      category: 'end_mill',
      diameter_mm: 8,
      flutes: 3,
      flute_length_mm: 23,
      reach_mm: 26,
      shank_diameter_mm: 8,
      holder_diameter_mm: 36,
      tool_material: 'coated_carbide',
      comp_mode: 'wear',
      center_cutting: true,
      pocket: 4,
      tool_number: 4,
      length_offset_number: 4,
      diameter_offset_number: 4,
    },
    {
      assembly_id: 'em_6',
      name: 'Ø6mm 3F Coated Carbide End Mill (FL22)',
      category: 'end_mill',
      diameter_mm: 6,
      flutes: 3,
      flute_length_mm: 22,
      reach_mm: 26,
      shank_diameter_mm: 6,
      holder_diameter_mm: 32,
      tool_material: 'coated_carbide',
      comp_mode: 'wear',
      center_cutting: true,
      pocket: 5,
      tool_number: 5,
      length_offset_number: 5,
      diameter_offset_number: 5,
    },
    {
      assembly_id: 'spot_10',
      name: 'Ø10mm 120° Coated Carbide Spot Drill',
      category: 'spot_drill',
      diameter_mm: 10,
      flutes: 2,
      flute_length_mm: 18,
      reach_mm: 30,
      shank_diameter_mm: 10,
      holder_diameter_mm: 36,
      angle_deg: 120,
      tool_material: 'coated_carbide',
      pocket: 6,
      tool_number: 6,
      length_offset_number: 6,
      diameter_offset_number: 6,
    },
    {
      assembly_id: 'csk_10',
      name: 'Ø10mm 90° Coated Carbide Chamfer Mill',
      category: 'chamfer_mill',
      diameter_mm: 10,
      flutes: 4,
      flute_length_mm: 10,
      reach_mm: 32,
      shank_diameter_mm: 10,
      holder_diameter_mm: 36,
      angle_deg: 90,
      tip_rad_mm: 0,
      tool_material: 'coated_carbide',
      pocket: 7,
      tool_number: 7,
      length_offset_number: 7,
      diameter_offset_number: 7,
    },
    {
      assembly_id: 'drill_90',
      name: 'Ø9.0mm Miranda M2 Plain HSS Twist Drill (118°)',
      category: 'drill_bit',
      diameter_mm: 9.0,
      flutes: 2,
      flute_length_mm: 35,
      reach_mm: 45,
      shank_diameter_mm: 9.0,
      holder_diameter_mm: 36,
      angle_deg: 118,
      depth_ref: 'full_dia',
      tool_material: 'hss',
      pocket: 8,
      tool_number: 8,
      length_offset_number: 8,
      diameter_offset_number: 8,
    },
    {
      assembly_id: 'rough_12_long',
      name: 'Ø12mm 4F Long-Reach Coated Carbide End Mill (Reach 65)',
      category: 'end_mill',
      diameter_mm: 12,
      flutes: 4,
      flute_length_mm: 44,
      reach_mm: 65,
      neck_diameter_mm: 11.4,
      neck_length_mm: 65,
      shank_diameter_mm: 12,
      holder_diameter_mm: 40,
      tool_material: 'coated_carbide',
      comp_mode: 'wear',
      center_cutting: true,
      pocket: 9,
      tool_number: 9,
      length_offset_number: 9,
      diameter_offset_number: 9,
    },
    {
      assembly_id: 'drill_80',
      name: 'Ø8.0mm Miranda M2 Plain HSS Twist Drill (118°)',
      category: 'drill_bit',
      diameter_mm: 8.0,
      flutes: 2,
      flute_length_mm: 40,
      reach_mm: 45,
      shank_diameter_mm: 8.0,
      holder_diameter_mm: 36,
      angle_deg: 118,
      depth_ref: 'full_dia',
      tool_material: 'hss',
      pocket: 10,
      tool_number: 10,
      length_offset_number: 10,
      diameter_offset_number: 10,
    },
    {
      assembly_id: 'finish_6_long',
      name: 'Ø6mm 4F Long-Flute Coated Carbide End Mill (FL44)',
      category: 'end_mill',
      diameter_mm: 6,
      flutes: 4,
      flute_length_mm: 44,
      reach_mm: 44,
      shank_diameter_mm: 6,
      holder_diameter_mm: 32,
      tool_material: 'coated_carbide',
      comp_mode: 'wear',
      center_cutting: true,
      pocket: 11,
      tool_number: 11,
      length_offset_number: 11,
      diameter_offset_number: 11,
    },
  ].map((t, i) => sanitizeMillTool(t, i + 1));

  return {
    id: 'crib_shop_m80_mill_3axis',
    name: 'Internal Shop — M80 VMC (MOCHA Crib)',
    flavor: 'mill_3axis',
    machineId: 'mitsubishi_m80',
    builtinStarter: true,
    applyOffsetsToCompile: true,
    tools: shopTools,
    updatedAt: now,
  };
}

/**
 * Create curated metric starter toolkits aligned with ClearNC's built-in machine profiles.
 */
export function createDefaultToolCribs(now = Date.now()) {
  const mill3Tools = [
    { assembly_id: 'FM-50', name: '50mm Indexable Face Mill', category: 'face_mill', diameter_mm: 50, flutes: 5, flute_length_mm: 12, reach_mm: 45, shank_diameter_mm: 22, holder_diameter_mm: 60, tool_material: 'carbide', pocket: 1, tool_number: 1, length_offset_number: 1, diameter_offset_number: 1 },
    { assembly_id: 'EM-16', name: '16mm 4F Roughing End Mill', category: 'end_mill', diameter_mm: 16, flutes: 4, flute_length_mm: 36, reach_mm: 60, shank_diameter_mm: 16, holder_diameter_mm: 42, tool_material: 'carbide', pocket: 2, tool_number: 2, length_offset_number: 2, diameter_offset_number: 2 },
    { assembly_id: 'EM-10', name: '10mm 3F Flat End Mill', category: 'end_mill', diameter_mm: 10, flutes: 3, flute_length_mm: 28, reach_mm: 50, shank_diameter_mm: 10, holder_diameter_mm: 36, tool_material: 'carbide', pocket: 3, tool_number: 3, length_offset_number: 3, diameter_offset_number: 3 },
    { assembly_id: 'EM-6', name: '6mm 3F Flat End Mill', category: 'end_mill', diameter_mm: 6, flutes: 3, flute_length_mm: 20, reach_mm: 40, shank_diameter_mm: 6, holder_diameter_mm: 32, tool_material: 'carbide', pocket: 4, tool_number: 4, length_offset_number: 4, diameter_offset_number: 4 },
    { assembly_id: 'EM-3', name: '3mm 3F Flat End Mill', category: 'end_mill', diameter_mm: 3, flutes: 3, flute_length_mm: 12, reach_mm: 26, shank_diameter_mm: 6, holder_diameter_mm: 28, tool_material: 'carbide', pocket: 5, tool_number: 5, length_offset_number: 5, diameter_offset_number: 5 },
    { assembly_id: 'BM-6', name: '6mm 2F Ball End Mill', category: 'ball_end_mill', diameter_mm: 6, flutes: 2, flute_length_mm: 18, reach_mm: 40, shank_diameter_mm: 6, holder_diameter_mm: 32, tool_material: 'carbide', pocket: 6, tool_number: 6, length_offset_number: 6, diameter_offset_number: 6 },
    { assembly_id: 'CM-10', name: '10mm 90° Chamfer Mill', category: 'chamfer_mill', diameter_mm: 10, flutes: 4, flute_length_mm: 10, reach_mm: 38, shank_diameter_mm: 10, holder_diameter_mm: 34, tool_material: 'carbide', pocket: 7, tool_number: 7, length_offset_number: 7, diameter_offset_number: 7 },
    { assembly_id: 'SD-8', name: '8mm 90° Carbide Spot Drill', category: 'spot_drill', diameter_mm: 8, flutes: 2, flute_length_mm: 18, reach_mm: 42, shank_diameter_mm: 8, holder_diameter_mm: 32, tool_material: 'carbide', pocket: 8, tool_number: 8, length_offset_number: 8, diameter_offset_number: 8 },
    { assembly_id: 'DR-5.0', name: '5.0mm Carbide Twist Drill', category: 'drill_bit', diameter_mm: 5.0, flutes: 2, flute_length_mm: 34, reach_mm: 52, shank_diameter_mm: 6, holder_diameter_mm: 32, tool_material: 'carbide', pocket: 9, tool_number: 9, length_offset_number: 9, diameter_offset_number: 9 },
    { assembly_id: 'DR-6.8', name: '6.8mm Carbide Drill (M8 Tap)', category: 'drill_bit', diameter_mm: 6.8, flutes: 2, flute_length_mm: 42, reach_mm: 60, shank_diameter_mm: 8, holder_diameter_mm: 34, tool_material: 'carbide', pocket: 10, tool_number: 10, length_offset_number: 10, diameter_offset_number: 10 },
    { assembly_id: 'TAP-M8', name: 'M8x1.25 Spiral-Flute Rigid Tap', category: 'tap', diameter_mm: 8.0, flutes: 3, flute_length_mm: 24, reach_mm: 55, pitch_mm: 1.25, shank_diameter_mm: 8, holder_diameter_mm: 36, tool_material: 'hss', pocket: 11, tool_number: 11, length_offset_number: 11, diameter_offset_number: 11 },
    { assembly_id: 'PROBE-1', name: '3D Spindle Touch Probe (Ø6 Ruby)', category: 'touch_probe', diameter_mm: 6.0, stylus_dia: 6.0, stylus_len: 50.0, flutes: 1, flute_length_mm: 40, reach_mm: 50, shank_diameter_mm: 16, holder_diameter_mm: 52, probe_protocol: 'auto', approach_feed: 1500, measure_feed: 150, overtravel: 3, tool_material: 'carbide', pocket: 12, tool_number: 12, length_offset_number: 12, diameter_offset_number: 12 },
    { ...UDRILL_METRIC_PRESETS[1], category: 'u_drill', pocket: 13, tool_number: 13, length_offset_number: 13, diameter_offset_number: 13 },
  ].map((t, i) => sanitizeMillTool(t, i + 1));

  const latheTools = [
    { assembly_id: 'OD-CNMG', name: 'PCLNL CNMG 120408 OD Rougher (80°)', type: 'od_turn', tool_number: 1, length_offset_number: 1, nose_rad_mm: 0.8, hand: 'left', mounting: 'upright', tip_direction: 3, nose_comp: true },
    { assembly_id: 'OD-DNMG', name: 'PDJNL DNMG 150604 OD Finisher (55°)', type: 'od_turn', tool_number: 2, length_offset_number: 2, nose_rad_mm: 0.4, hand: 'left', mounting: 'upright', tip_direction: 3, nose_comp: true },
    { assembly_id: 'CD-3.15', name: 'Ø3.15×8mm 60° ISO Center Drill', type: 'center_drill', tool_number: 3, length_offset_number: 3, nose_rad_mm: 0, hand: 'neutral', mounting: 'upright', tip_direction: 7, nose_comp: false, diameter_mm: 3.15, body_dia_mm: 8.0, pilot_len_mm: 3.15, angle_deg: 60, max_depth_mm: 10 },
    { assembly_id: 'DR-12', name: 'Ø12.0mm Carbide Twist Drill', type: 'twist_drill', tool_number: 4, length_offset_number: 4, nose_rad_mm: 0, hand: 'neutral', mounting: 'upright', tip_direction: 7, nose_comp: false, diameter_mm: 12.0, angle_deg: 118, max_depth_mm: 72 },
    { assembly_id: 'ID-CCMT', name: 'Ø14mm SCLCL CCMT 09T304 Boring Bar', type: 'id_bore', tool_number: 5, length_offset_number: 5, nose_rad_mm: 0.4, hand: 'left', mounting: 'upright', tip_direction: 2, nose_comp: true, min_bore_mm: 16, max_reach_mm: 70 },
    { assembly_id: 'GRV-OD3', name: '3.0mm OD Grooving Blade', type: 'od_groove', tool_number: 6, length_offset_number: 6, nose_rad_mm: 0.2, hand: 'left', mounting: 'upright', tip_direction: 3, nose_comp: false, width_mm: 3.0, max_depth_mm: 18 },
    { assembly_id: 'GRV-ID2', name: '2.0mm ID Grooving Bar', type: 'id_groove', tool_number: 7, length_offset_number: 7, nose_rad_mm: 0.15, hand: 'left', mounting: 'upright', tip_direction: 2, nose_comp: false, min_bore_mm: 18, max_reach_mm: 50, width_mm: 2.0, max_depth_mm: 6 },
    { assembly_id: 'THD-OD60', name: '60° Metric ISO OD Threading', type: 'od_thread', tool_number: 8, length_offset_number: 8, nose_rad_mm: 0.15, hand: 'left', mounting: 'upright', tip_direction: 3, nose_comp: false },
    { assembly_id: 'TAP-M10', name: 'M10x1.5 Rigid Axial Tap', type: 'tap', tool_number: 9, length_offset_number: 9, nose_rad_mm: 0, hand: 'neutral', mounting: 'upright', tip_direction: 7, nose_comp: false, diameter_mm: 10.0, pitch_mm: 1.5, max_depth_mm: 40 },
    { assembly_id: 'PART-3', name: '3.0mm Part-Off Blade', type: 'part_off', tool_number: 10, length_offset_number: 10, nose_rad_mm: 0.2, hand: 'left', mounting: 'upright', tip_direction: 3, nose_comp: false, width_mm: 3.0, max_depth_mm: 38 },
    { ...UDRILL_METRIC_PRESETS[1], type: 'u_drill', tool_number: 11, length_offset_number: 11, hand: 'neutral', mounting: 'upright', tip_direction: 7, nose_comp: false },
  ].map((t, i) => sanitizeLatheTool(t, i + 1));

  return [
    {
      id: 'crib_starter_mill_3axis',
      name: 'Metric VMC Starter Magazine',
      flavor: 'mill_3axis',
      machineId: '',
      builtinStarter: true,
      applyOffsetsToCompile: true,
      tools: mill3Tools,
      updatedAt: now,
    },
    createInternalShopM80MillCrib(now),
    {
      id: 'crib_starter_lathe',
      name: 'Metric CNC Lathe Starter Turret',
      flavor: 'lathe',
      machineId: '',
      builtinStarter: true,
      applyOffsetsToCompile: true,
      tools: latheTools,
      updatedAt: now,
    },
    {
      id: 'crib_starter_mill_5axis',
      name: 'Metric 5-Axis Starter Magazine',
      flavor: 'mill_5axis',
      machineId: '',
      builtinStarter: true,
      applyOffsetsToCompile: true,
      tools: mill3Tools.map((t) => ({ ...t })),
      updatedAt: now,
    },
    {
      id: 'crib_starter_mill_turn',
      name: 'Metric Mill-Turn Starter Magazine',
      flavor: 'mill_turn',
      machineId: '',
      builtinStarter: true,
      applyOffsetsToCompile: true,
      tools: mill3Tools.slice(0, 8).map((t) => ({ ...t })),
      updatedAt: now,
    },
  ];
}

export function sanitizeToolCrib(raw = {}, now = Date.now()) {
  const flavor = VALID_FLAVORS.has(raw.flavor) ? raw.flavor : 'mill_3axis';
  const id =
    typeof raw.id === 'string' && raw.id.trim()
      ? raw.id.trim()
      : `crib_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 7)}`;
  const name = String(raw.name || `Shop ${flavor} Tool Crib`).trim() || 'Shop Tool Crib';
  const tools = Array.isArray(raw.tools)
    ? raw.tools.map((t, idx) => sanitizeTool(t, flavor, idx + 1))
    : [];

  return {
    id,
    name,
    flavor,
    machineId: typeof raw.machineId === 'string' ? raw.machineId : '',
    builtinStarter: Boolean(raw.builtinStarter),
    applyOffsetsToCompile: raw.applyOffsetsToCompile !== false,
    tools,
    updatedAt: Number.isFinite(Number(raw.updatedAt)) ? Number(raw.updatedAt) : now,
  };
}

/**
 * Create default Material, Stock & Workholding setup presets.
 */
export function createDefaultSetupPresets() {
  return {
    material: {
      family: 'aluminum',
      grade: 'AL6061-T6',
      customGrade: '',
    },
    stock: {
      mode: 'auto', // 'auto' | 'explicit'
      autoAllowanceMm: 2.0,
      millBlock: { x_mm: 120, y_mm: 80, z_mm: 30 },
      latheBar: { dia_mm: 50, length_mm: 110, stickout_mm: 80 },
    },
    workholding: {
      mill: {
        type: 'hard_vise', // 'hard_vise' | 'soft_jaws' | 'toe_clamps'
        parallels_height_mm: 32,
        jaw_grip_height_mm: 6,
        jaw_width_mm: 150,
        clamp_clearance_z_mm: 18,
      },
      lathe: {
        chuck_type: 'hard_jaws', // 'hard_jaws' | 'soft_jaws' | 'collet_chuck'
        turret_position: 'rear_slant', // 'rear_slant' | 'front_flat'
        tool_mounting: 'upright', // 'upright' (M04 on rear slant, LH tools) | 'inverted' (M03 on rear slant, RH tools)
        min_grip_mm: 20,
        jaw_face_clearance_mm: 3,
        min_dia_mm: 10,
        max_dia_mm: 200,
        tailstock_enabled: false,
        tailstock_min_ld_ratio: 3.0,
      },
    },
    generation: {
      processOverride: 'auto', // 'auto' | 'mill_3axis' | 'lathe'
      programNumber: 1001,
      optimizeToolChanges: true,
      resolution: 'standard', // 'draft' | 'standard' | 'high'
      splitLatheSetups: false,
      evaluationDepth: 'fast', // 'fast' | 'full'
    },
    datumPickupFallback: 'auto', // 'auto' (Guided Macro when no probe declared) | 'manual' (M00 checklist)
  };
}

export function sanitizeSetupPresets(raw = {}) {
  const def = createDefaultSetupPresets();
  const mat = raw.material || {};
  const stock = raw.stock || {};
  const wh = raw.workholding || {};
  const whMill = wh.mill || {};
  const whLathe = wh.lathe || {};
  const gen = raw.generation || {};

  return {
    material: {
      family: typeof mat.family === 'string' && mat.family.trim() ? mat.family.trim() : def.material.family,
      grade: typeof mat.grade === 'string' && mat.grade.trim() ? mat.grade.trim() : def.material.grade,
      customGrade: typeof mat.customGrade === 'string' ? mat.customGrade.trim() : '',
    },
    stock: {
      mode: stock.mode === 'explicit' ? 'explicit' : 'auto',
      autoAllowanceMm: toNonNegNum(stock.autoAllowanceMm, def.stock.autoAllowanceMm),
      millBlock: {
        x_mm: toPosNum(stock.millBlock?.x_mm, def.stock.millBlock.x_mm),
        y_mm: toPosNum(stock.millBlock?.y_mm, def.stock.millBlock.y_mm),
        z_mm: toPosNum(stock.millBlock?.z_mm, def.stock.millBlock.z_mm),
      },
      latheBar: {
        dia_mm: toPosNum(stock.latheBar?.dia_mm, def.stock.latheBar.dia_mm),
        length_mm: toPosNum(stock.latheBar?.length_mm, def.stock.latheBar.length_mm),
        stickout_mm: toPosNum(stock.latheBar?.stickout_mm, def.stock.latheBar.stickout_mm),
      },
    },
    workholding: {
      mill: {
        type: ['hard_vise', 'soft_jaws', 'toe_clamps'].includes(whMill.type)
          ? whMill.type
          : def.workholding.mill.type,
        parallels_height_mm: toNonNegNum(whMill.parallels_height_mm, def.workholding.mill.parallels_height_mm),
        jaw_grip_height_mm: toPosNum(whMill.jaw_grip_height_mm, def.workholding.mill.jaw_grip_height_mm),
        jaw_width_mm: toPosNum(whMill.jaw_width_mm, def.workholding.mill.jaw_width_mm),
        clamp_clearance_z_mm: toNonNegNum(whMill.clamp_clearance_z_mm, def.workholding.mill.clamp_clearance_z_mm),
      },
      lathe: {
        chuck_type: ['hard_jaws', 'soft_jaws', 'collet_chuck'].includes(whLathe.chuck_type)
          ? whLathe.chuck_type
          : def.workholding.lathe.chuck_type,
        turret_position: whLathe.turret_position === 'front_flat' ? 'front_flat' : 'rear_slant',
        tool_mounting: whLathe.tool_mounting === 'inverted' ? 'inverted' : 'upright',
        min_grip_mm: toPosNum(whLathe.min_grip_mm, def.workholding.lathe.min_grip_mm),
        jaw_face_clearance_mm: toNonNegNum(whLathe.jaw_face_clearance_mm, def.workholding.lathe.jaw_face_clearance_mm),
        min_dia_mm: toPosNum(whLathe.min_dia_mm, def.workholding.lathe.min_dia_mm),
        max_dia_mm: toPosNum(whLathe.max_dia_mm, def.workholding.lathe.max_dia_mm),
        tailstock_enabled: Boolean(whLathe.tailstock_enabled),
        tailstock_min_ld_ratio: toPosNum(whLathe.tailstock_min_ld_ratio, def.workholding.lathe.tailstock_min_ld_ratio),
      },
    },
    generation: {
      processOverride: ['auto', 'mill_3axis', 'lathe'].includes(gen.processOverride)
        ? gen.processOverride
        : def.generation.processOverride,
      programNumber: toIntInRange(gen.programNumber, 1, 99999, def.generation.programNumber),
      optimizeToolChanges: gen.optimizeToolChanges !== false,
      resolution: ['draft', 'standard', 'high'].includes(gen.resolution)
        ? gen.resolution
        : def.generation.resolution,
      splitLatheSetups: Boolean(gen.splitLatheSetups),
      evaluationDepth: gen.evaluationDepth === 'full' ? 'full' : 'fast',
    },
    datumPickupFallback: raw.datumPickupFallback === 'manual' ? 'manual' : 'auto',
  };
}

/**
 * Extract all declared `tool <ident> {` or `tool "<name>" {` logical tool names from ClearNC source text,
 * along with whether each declaration specifies an explicit `station`/`pocket`/`tool_number`/`index`.
 */
function extractDeclaredToolSlotPresence(source) {
  const explicitSet = new Set();
  const text = String(source || '');
  const re = /\btool\s+(?:"([^"]+)"|([A-Za-z_][A-Za-z0-9_]*))\s*\{([^}]*)\}/g;
  let m;
  while ((m = re.exec(text)) !== null) {
    const name = (m[1] || m[2] || '').trim();
    const body = m[3] || '';
    if (name && /\b(?:station|pocket|tool_number|index)\s*:/.test(body)) {
      explicitSet.add(name);
    }
  }
  return explicitSet;
}

/**
 * Extract all declared `tool <ident> {` or `tool "<name>" {` logical tool names from ClearNC source text.
 */
export function extractDeclaredToolNames(source) {
  const names = [];
  const seen = new Set();
  const text = String(source || '');
  const re = /\btool\s+(?:"([^"]+)"|([A-Za-z_][A-Za-z0-9_]*))\s*\{/g;
  let m;
  while ((m = re.exec(text)) !== null) {
    const name = (m[1] || m[2] || '').trim();
    if (name && !seen.has(name)) {
      seen.add(name);
      names.push(name);
    }
  }
  return names;
}

function stripClearNcComments(source) {
  return String(source || '')
    .replace(/\/\*[\s\S]*?\*\//g, '')
    .replace(/\/\/[^\n]*/g, '');
}

/**
 * Extract explicit `referenced: true|false` declarations from ClearNC source text
 * (supporting both block-level `tools { referenced: ... }` and per-tool `tool x { referenced: ... }`).
 * Only tools with an explicit source-level `referenced` value appear in the returned Map.
 *
 * @param {string} [source='']
 * @returns {Map<string, boolean>}
 */
export function extractDeclaredToolReferencedMap(source = '') {
  const result = new Map();
  const text = stripClearNcComments(source);
  if (!text) return result;

  // Detect optional block-level `tools { referenced: true|false ... }`
  let blockReferenced = null;
  const toolsBlockStart = /\btools\s*\{/g;
  let bm;
  while ((bm = toolsBlockStart.exec(text)) !== null) {
    let depth = 1;
    let i = bm.index + bm[0].length;
    let topLevelBody = '';
    while (i < text.length && depth > 0) {
      const ch = text[i];
      if (ch === '{') {
        depth++;
      } else if (ch === '}') {
        depth--;
      } else if (depth === 1) {
        topLevelBody += ch;
      }
      i++;
    }
    const refMatch = topLevelBody.match(/\breferenced\s*:\s*(true|false)\b/);
    if (refMatch) {
      blockReferenced = refMatch[1] === 'true';
    }
  }

  const re = /\btool\s+(?:"([^"]+)"|([A-Za-z_][A-Za-z0-9_]*))\s*\{([^}]*)\}/g;
  let m;
  while ((m = re.exec(text)) !== null) {
    const name = (m[1] || m[2] || '').trim();
    if (!name) continue;
    const body = m[3] || '';
    const refMatch = body.match(/\breferenced\s*:\s*(true|false)\b/);
    if (refMatch) {
      result.set(name, refMatch[1] === 'true');
    } else if (blockReferenced !== null && !result.has(name)) {
      result.set(name, blockReferenced);
    }
  }

  return result;
}

/**
 * Build the `tool_referenced_overrides` map (`Record<string, boolean>`) sent in
 * `CompileReq.tool_setup.tool_referenced_overrides`.
 *
 * Layering order (highest priority wins):
 * 1. Per-job Studio UI overrides (`jobOverrides`: `Map<string, boolean>` or plain object)
 * 2. Active Tool Crib tools marked `referenced: true` ("Already Set"), matched by
 *    exact `assembly_id` and normalized tool name against tools declared in `source`.
 *
 * Tools marked `referenced: false` in the Tool Crib are NOT emitted into the override map
 * so explicit source-level `referenced: true` declarations remain respected unless
 * overridden per job in Studio.
 *
 * @param {object|null} crib
 * @param {string} [source='']
 * @param {Map<string, boolean>|Record<string, boolean>|null} [jobOverrides=null]
 * @returns {Record<string, boolean>}
 */
export function buildToolReferencedOverrides(crib, source = '', jobOverrides = null) {
  const overrides = {};
  const normKey = (s) => String(s || '').toLowerCase().replace(/[^a-z0-9]/g, '');

  if (crib && Array.isArray(crib.tools) && crib.tools.length > 0) {
    const refExact = new Set();
    const refNorm = new Set();

    for (const raw of crib.tools) {
      if (!raw || !raw.referenced) continue;
      const id = String(raw.assembly_id || '').trim();
      if (id) {
        overrides[id] = true;
        refExact.add(id);
        const nk = normKey(id);
        if (nk) refNorm.add(nk);
      }
      const nameNorm = normKey(raw.name);
      if (nameNorm) refNorm.add(nameNorm);
    }

    if (source && (refExact.size > 0 || refNorm.size > 0)) {
      for (const toolName of extractDeclaredToolNames(source)) {
        if (refExact.has(toolName) || refNorm.has(normKey(toolName))) {
          overrides[toolName] = true;
        }
      }
    }
  }

  if (jobOverrides instanceof Map) {
    for (const [toolName, val] of jobOverrides.entries()) {
      if (toolName && typeof val === 'boolean') {
        overrides[toolName] = val;
      }
    }
  } else if (jobOverrides && typeof jobOverrides === 'object') {
    for (const [toolName, val] of Object.entries(jobOverrides)) {
      if (toolName && typeof val === 'boolean') {
        overrides[toolName] = val;
      }
    }
  }

  return overrides;
}

/**
 * Build ClearNC compiler `tool_offsets` map (`ToolingMap` in Rust `src/motion.rs`)
 * from an active Tool Crib.
 *
 * Returns `null` if the crib has offset mapping disabled or contains no tools.
 * Maps each tool's `assembly_id` (and case-insensitive / slug-matched names found in
 * `source` when provided) to `{ tool_number, length_offset_number, diameter_offset_number }`.
 * Tools that declare an explicit `station`/`pocket`/`tool_number`/`index` in `source` are
 * never overwritten by fuzzy Tool Crib defaults.
 *
 * @param {object|null} crib
 * @param {string} [source='']
 * @returns {Record<string, { tool_number: number, length_offset_number: number, diameter_offset_number?: number }> | null}
 */
export function buildToolOffsetsMap(crib, source = '') {
  if (!crib || crib.applyOffsetsToCompile === false || !Array.isArray(crib.tools) || crib.tools.length === 0) {
    return null;
  }

  const isLathe = isLatheFlavor(crib.flavor);
  const explicitInSource = source ? extractDeclaredToolSlotPresence(source) : new Set();
  const byExact = new Map();
  const byNorm = new Map();
  const offsets = {};

  const normKey = (s) => String(s || '').toLowerCase().replace(/[^a-z0-9]/g, '');

  for (const raw of crib.tools) {
    const id = String(raw.assembly_id || '').trim();
    if (!id) continue;
    const tNum = Math.max(1, Math.round(Number(raw.tool_number ?? raw.pocket ?? 1)));
    const hNum = Math.max(1, Math.round(Number(raw.length_offset_number ?? tNum)));
    const slot = {
      tool_number: tNum,
      length_offset_number: hNum,
    };
    if (!isLathe) {
      slot.diameter_offset_number = Math.max(1, Math.round(Number(raw.diameter_offset_number ?? tNum)));
    }
    if (!explicitInSource.has(id)) {
      offsets[id] = slot;
    }
    byExact.set(id, slot);
    const nk = normKey(id);
    if (nk && !byNorm.has(nk)) byNorm.set(nk, slot);
  }

  // Also bind exact/normalized matches for `tool "..."` declarations in the active source
  // (skipping tools that already declare an explicit station/pocket/index in the program)
  if (source) {
    for (const toolName of extractDeclaredToolNames(source)) {
      if (explicitInSource.has(toolName) || byExact.has(toolName)) continue;
      const nk = normKey(toolName);
      if (nk && byNorm.has(nk)) {
        offsets[toolName] = { ...byNorm.get(nk) };
      }
    }
  }

  return Object.keys(offsets).length > 0 ? offsets : null;
}

/**
 * Map a ClearNC built-in `MachineProfile` (from `schema.machines`) into the canonical
 * `machine_profile` payload expected by external STEP-to-ClearNC providers.
 */
export function buildProviderMachineProfile(machine, fallbackController = 'mitsubishi_m80') {
  const ctrlId = (machine && typeof machine === 'object' && machine.id) || fallbackController || 'mitsubishi_m80';
  const isVm11M80 = ctrlId === 'mitsubishi_m80';
  if (!machine || typeof machine !== 'object') {
    if (isVm11M80) {
      return {
        id: 'mitsubishi_m80',
        name: 'VM11 M80V 3-Axis VMC',
        controller: 'mitsubishi_m80',
        taper: 'BT40',
        tool_capacity: 24,
        maximum_spindle_speed_rpm: 8000,
        spindle_power_kw: 11.0,
        base_rpm: 1500.0,
        max_torque_nm: 70.0,
        const_power_max_rpm: 4500.0,
        rapid_xyz_m_min: [30.0, 30.0, 24.0],
        travels: { x: 1018, y: 602, z: 612 },
      };
    }
    return {
      name: '3-Axis VMC',
      controller: ctrlId,
      maximum_spindle_speed_rpm: 12000,
      travels: { x: 800, y: 500, z: 500 },
    };
  }
  const kin = machine.kinematics || {};
  const opts = machine.options || {};
  const profile = {
    id: ctrlId,
    name: machine.name || machine.model || 'CNC Machine',
    oem: machine.oem || undefined,
    flavor: machine.flavor || 'mill_3axis',
    controller: ctrlId,
    dialect: machine.dialect || undefined,
    maximum_spindle_speed_rpm: Number(kin.max_spindle_rpm) || (isVm11M80 ? 8000 : 12000),
    travels: {
      x: Number(kin.x_travel_mm) || (isVm11M80 ? 1018 : 800),
      y: Number(kin.y_travel_mm) || (isVm11M80 ? 602 : 500),
      z: Number(kin.z_travel_mm) || (isVm11M80 ? 612 : 500),
    },
  };
  if (kin.taper) profile.taper = kin.taper;
  if (Number(kin.tool_capacity) > 0) profile.tool_capacity = Number(kin.tool_capacity);
  if (Array.isArray(kin.rapid_xyz_m_min) && kin.rapid_xyz_m_min.length === 3) {
    profile.rapid_xyz_m_min = kin.rapid_xyz_m_min.map(Number);
  }
  if (Number(kin.chuck_size_mm) > 0) profile.chuck_size_mm = Number(kin.chuck_size_mm);
  if (Number(opts.spindle_power_kw) > 0) profile.spindle_power_kw = Number(opts.spindle_power_kw);
  if (Number(opts.base_rpm) > 0) profile.base_rpm = Number(opts.base_rpm);
  if (Number(opts.max_torque_nm) > 0) profile.max_torque_nm = Number(opts.max_torque_nm);
  if (Number(opts.const_power_max_rpm) > 0) profile.const_power_max_rpm = Number(opts.const_power_max_rpm);
  if (opts.tailstock_mode) profile.tailstock_mode = opts.tailstock_mode;
  return profile;
}

/**
 * Export a single Tool Crib as a clean, shareable JSON string.
 */
export function exportToolCribJson(crib) {
  const clean = sanitizeToolCrib(crib);
  return JSON.stringify(
    {
      schema: TOOL_CRIB_SCHEMA,
      exportedAt: new Date().toISOString(),
      crib: {
        name: clean.name,
        flavor: clean.flavor,
        machineId: clean.machineId || '',
        applyOffsetsToCompile: clean.applyOffsetsToCompile,
        tools: clean.tools,
      },
    },
    null,
    2
  );
}

/**
 * Import and validate a Tool Crib JSON file (supports canonical wrapper or raw `{ tools: [...] }` / tool array).
 */
export function importToolCribJson(jsonText, fallbackFlavor = 'mill_3axis') {
  let parsed;
  if (typeof jsonText === 'string') {
    try {
      parsed = JSON.parse(jsonText);
    } catch (err) {
      throw new Error(`Invalid Tool Crib JSON: ${err.message}`);
    }
  } else if (jsonText && typeof jsonText === 'object') {
    parsed = jsonText;
  } else {
    throw new Error('Tool Crib import must be a JSON string or object.');
  }

  let rawCrib;
  if (Array.isArray(parsed)) {
    rawCrib = { name: 'Imported Tool Crib', flavor: fallbackFlavor, tools: parsed };
  } else if (parsed.crib && typeof parsed.crib === 'object') {
    rawCrib = parsed.crib;
  } else if (Array.isArray(parsed.tools)) {
    rawCrib = parsed;
  } else {
    throw new Error('Invalid Tool Crib format: expected a "crib" object or "tools" array.');
  }

  const sanitized = sanitizeToolCrib({
    ...rawCrib,
    id: `crib_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 7)}`,
    builtinStarter: false,
    flavor: VALID_FLAVORS.has(rawCrib.flavor) ? rawCrib.flavor : fallbackFlavor,
  });

  if (sanitized.tools.length === 0) {
    throw new Error('Imported Tool Crib contains no valid tools.');
  }

  return sanitized;
}
