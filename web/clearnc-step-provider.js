/**
 * ClearNC Studio Pluggable External STEP-to-ClearNC Provider Client
 *
 * Manages lazy-loaded external WebAssembly STEP providers via an isolated ES module
 * Web Worker (`./clearnc-step-worker.js`), plus embedder adapters and an optional
 * lightweight in-repo Mock/Test Provider for automated verification & demoing without
 * bundling any STEP-to-CAM engine binary.
 *
 * Configuration precedence:
 *   1. Embedder programmatic adapter / bytes / URL (`studio.setStepProvider(...)` or `<clearnc-studio step-provider-url>`)
 *   2. User Studio Settings (HTTPS URL, local `.wasm` drop-in, or opt-in Mock/Test provider)
 *
 * Zero external dependencies. Self-contained ES module.
 */

import {
  buildProviderMachineProfile,
  createDefaultSetupPresets,
  isLatheFlavor,
} from './clearnc-tooling.js?v=0.29.49';
import {
  encodeFloat32LEBase64,
  encodeUint32LEBase64,
} from './clearnc-step-preview.js?v=0.29.49';

const assetQuery = new URL(import.meta.url).search;
const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8');

export const LOCAL_WASM_BLOB_KEY = 'local_step_provider_wasm';

/**
 * Compute hex SHA-256 of a Uint8Array (uses SubtleCrypto when available, deterministic fallback otherwise).
 * @param {Uint8Array} bytes
 * @returns {Promise<string>}
 */
export async function computeSha256Hex(bytes) {
  const u8 = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes || 0);
  if (typeof crypto !== 'undefined' && crypto.subtle && typeof crypto.subtle.digest === 'function') {
    const hashBuf = await crypto.subtle.digest('SHA-256', u8);
    return Array.from(new Uint8Array(hashBuf))
      .map((b) => b.toString(16).padStart(2, '0'))
      .join('');
  }
  // Lightweight FNV-1a fallback for non-secure contexts
  let h1 = 0x811c9dc5;
  let h2 = 0x9e3779b9;
  for (let i = 0; i < u8.length; i++) {
    h1 ^= u8[i];
    h1 = Math.imul(h1, 0x01000193) >>> 0;
    h2 ^= u8[i] ^ (i & 0xff);
    h2 = Math.imul(h2, 0x85ebca6b) >>> 0;
  }
  return `${h1.toString(16).padStart(8, '0')}${h2.toString(16).padStart(8, '0')}_${u8.byteLength}`;
}

/**
 * Pure zero-import WASM C-ABI evaluator usable in Node unit tests or non-Worker environments.
 * Mirrors `clearnc-step-worker.js` byte-for-byte in memory safety & cleanup semantics.
 */
export async function evaluateZeroImportWasmStep({ wasmBytes, stepBytes, request }) {
  const rawWasm = wasmBytes instanceof Uint8Array ? wasmBytes : new Uint8Array(wasmBytes);
  const { instance } = await WebAssembly.instantiate(rawWasm, {});
  const ex = instance.exports;
  const required = ['memory', 'alloc', 'free', 'result_ptr', 'result_len', 'step_to_nc_eval'];
  for (const name of required) {
    if (name === 'memory') {
      if (!(ex?.memory instanceof WebAssembly.Memory)) {
        throw new Error(`Missing required export "${name}"`);
      }
    } else if (typeof ex?.[name] !== 'function') {
      throw new Error(`Missing required export "${name}"`);
    }
  }

  const stepU8 = stepBytes instanceof Uint8Array ? stepBytes : textEncoder.encode(String(stepBytes || ''));
  const reqU8 = textEncoder.encode(typeof request === 'string' ? request : JSON.stringify(request || {}));

  let stepPtr = 0;
  let reqPtr = 0;
  let trapped = false;
  try {
    if (stepU8.byteLength > 0) {
      stepPtr = ex.alloc(stepU8.byteLength) >>> 0;
      new Uint8Array(ex.memory.buffer, stepPtr, stepU8.byteLength).set(stepU8);
    }
    if (reqU8.byteLength > 0) {
      reqPtr = ex.alloc(reqU8.byteLength) >>> 0;
      new Uint8Array(ex.memory.buffer, reqPtr, reqU8.byteLength).set(reqU8);
    }
    const status = ex.step_to_nc_eval(stepPtr, stepU8.byteLength, reqPtr, reqU8.byteLength) | 0;
    const outPtr = ex.result_ptr() >>> 0;
    const outLen = ex.result_len() >>> 0;
    const text = textDecoder.decode(new Uint8Array(ex.memory.buffer, outPtr, outLen));
    const parsed = JSON.parse(text);
    return { status, ok: status === 0 && parsed?.ok !== false, result: parsed };
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
    }
    throw err;
  } finally {
    if (!trapped) {
      if (reqPtr && reqU8.byteLength > 0) ex.free(reqPtr, reqU8.byteLength);
      if (stepPtr && stepU8.byteLength > 0) ex.free(stepPtr, stepU8.byteLength);
    }
  }
}

/**
 * Assemble the canonical Request JSON payload defined by the ClearNC External STEP Provider Contract.
 */
export function buildStepEvalRequest({
  partName,
  processOverride = 'auto',
  materialFamily = 'aluminum',
  materialGrade = 'AL6061-T6',
  controller = 'mitsubishi_m80',
  machine = null,
  tools = [],
  stock = null,
  workholding = null,
  programNumber = 1001,
  optimizeToolChanges = true,
  resolution = 'standard',
  evaluationDepth = 'fast',
  splitLatheSetups = false,
  previewOnly = false,
  includeCadMesh = false,
  meshDeflectionMm = null,
  strictOwnedTools = false,
  optionalStop = true,
  providerOptions = null,
} = {}) {
  const presets = createDefaultSetupPresets();
  const cleanPart =
    String(partName || 'part')
      .replace(/^.*[\\/]/, '')
      .replace(/\.(step|stp)$/i, '')
      .trim() || 'part';

  const effectiveFlavor =
    processOverride === 'lathe'
      ? 'lathe'
      : processOverride === 'mill_3axis'
        ? 'mill_3axis'
        : machine?.flavor || 'mill_3axis';

  let stockOverride = null;
  if (stock && stock.mode === 'explicit') {
    if (isLatheFlavor(effectiveFlavor)) {
      stockOverride = {
        shape: 'round_bar',
        diameter_mm: Number(stock.latheBar?.dia_mm) || presets.stock.latheBar.dia_mm,
        length_mm: Number(stock.latheBar?.length_mm) || presets.stock.latheBar.length_mm,
        stickout_mm: Number(stock.latheBar?.stickout_mm) || presets.stock.latheBar.stickout_mm,
      };
    } else {
      stockOverride = {
        shape: 'block',
        x_mm: Number(stock.millBlock?.x_mm) || presets.stock.millBlock.x_mm,
        y_mm: Number(stock.millBlock?.y_mm) || presets.stock.millBlock.y_mm,
        z_mm: Number(stock.millBlock?.z_mm) || presets.stock.millBlock.z_mm,
      };
    }
  }

  const fullEval = evaluationDepth === 'full';
  const req = {
    part_name: cleanPart,
    process_override: ['auto', 'mill_3axis', 'lathe'].includes(processOverride) ? processOverride : 'auto',
    material_family: materialFamily || presets.material.family,
    material_grade: materialGrade || presets.material.grade,
    controller: controller || machine?.id || 'mitsubishi_m80',
    machine_profile: buildProviderMachineProfile(machine, controller),
    tools: Array.isArray(tools) ? tools : [],
    stock_override: stockOverride,
    stock_allowance_mm: Number(stock?.autoAllowanceMm ?? presets.stock.autoAllowanceMm),
    workholding: workholding
      ? isLatheFlavor(effectiveFlavor)
        ? { ...(workholding.lathe || presets.workholding.lathe) }
        : { ...(workholding.mill || presets.workholding.mill) }
      : null,
    program_number: Math.max(1, Math.round(Number(programNumber) || 1001)),
    optimize_tool_changes: optimizeToolChanges !== false,
    resolution: ['draft', 'standard', 'high'].includes(resolution) ? resolution : 'standard',
    include_simulation: fullEval,
    include_geom_verify: fullEval,
    split_lathe_setups: Boolean(splitLatheSetups),
  };

  if (previewOnly) req.preview_only = true;
  if (includeCadMesh) req.include_cad_mesh = true;
  if (Number(meshDeflectionMm) > 0) req.mesh_deflection_mm = Number(meshDeflectionMm);
  if (strictOwnedTools) req.strict_owned_tools = true;
  if (optionalStop !== undefined && optionalStop !== null) req.optional_stop = Boolean(optionalStop);

  if (providerOptions && typeof providerOptions === 'object' && Object.keys(providerOptions).length > 0) {
    req.provider_options = providerOptions;
  }

  return req;
}

/**
 * Lightweight in-repo Mock / Test STEP Provider (zero external CAD kernel).
 *
 * Inspects basic ASCII STEP entity cues (`CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`,
 * `REVOLVED`, `SHAFT`, `BUSHING`, filename) when `process_override === 'auto'` and emits
 * a valid, safety-verified ClearNC `.cnc` program honoring the user's selected material,
 * stock override, and active Tool Crib IDs.
 *
 * Intended strictly for UI demos, contract testing, and offline evaluation.
 */
export function createMockStepProvider({ delayMs = 240 } = {}) {
  return {
    name: 'Built-in Mock / Test STEP Provider',
    async verify() {
      return {
        ok: true,
        info: {
          mode: 'mock',
          exports: ['memory', 'alloc', 'free', 'result_ptr', 'result_len', 'step_to_nc_eval'],
        },
      };
    },
    async evaluate(stepBytes, request, { signal, onProgress } = {}) {
      const checkAbort = () => {
        if (signal?.aborted) {
          throw new Error('STEP import cancelled by user.');
        }
      };

      onProgress?.('evaluating', 'Mock provider parsing STEP header entities...');
      if (delayMs > 0) {
        await new Promise((resolve, reject) => {
          const timer = setTimeout(resolve, delayMs);
          if (signal) {
            const onAbort = () => {
              clearTimeout(timer);
              reject(new Error('STEP import cancelled by user.'));
            };
            if (signal.aborted) return onAbort();
            signal.addEventListener('abort', onAbort, { once: true });
          }
        });
      }
      checkAbort();

      const headerSnippet = textDecoder.decode(
        stepBytes instanceof Uint8Array ? stepBytes.subarray(0, Math.min(stepBytes.byteLength, 65536)) : new Uint8Array(0)
      );
      const upper = headerSnippet.toUpperCase();
      const partName = String(request?.part_name || 'step_part').replace(/"/g, "'");
      const matGrade = String(request?.material_grade || 'AL6061-T6').replace(/"/g, "'");

      let family = request?.process_override || 'auto';
      let confidence = 0.94;
      if (family === 'auto') {
        const looksTurned =
          /(SHAFT|BUSHING|SPINDLE|PIN|PULLEY|FLANGE_TURN|LATHE|AXLE)/i.test(partName) ||
          (upper.includes('CONICAL_SURFACE') && !upper.includes('RECTANGULAR')) ||
          (upper.includes('TOROIDAL_SURFACE') && !upper.includes('B_SPLINE'));
        family = looksTurned ? 'lathe' : 'mill_3axis';
        confidence = looksTurned ? 0.91 : 0.96;
      } else {
        confidence = 1.0;
      }

      const tools = Array.isArray(request?.tools) ? request.tools : [];
      const stock = request?.stock_override || null;

      let clearncSource = '';
      let estCycle = 64.0;
      const warnings = [
        'Generated by Built-in Mock / Test STEP Provider (synthetic fixture geometry). Configure an external STEP-to-ClearNC WASM provider URL or local .wasm binary for real B-Rep feature recognition.',
      ];

      const toIdent = (raw, fallback) => {
        const cleaned = String(raw || '')
          .trim()
          .toLowerCase()
          .replace(/[^a-z0-9_]+/g, '_')
          .replace(/^_+|_+$/g, '');
        if (!cleaned) return fallback;
        return /^[0-9]/.test(cleaned) ? `t_${cleaned}` : cleaned;
      };

      if (family === 'lathe') {
        const odRough = toIdent(tools.find((t) => t.type === 'od_turn')?.assembly_id, 'od_rough');
        const odFinishCand = toIdent(tools.filter((t) => t.type === 'od_turn')[1]?.assembly_id, 'od_finish');
        const odFinish = odFinishCand === odRough ? `${odFinishCand}_fin` : odFinishCand;
        const partOff = toIdent(tools.find((t) => t.type === 'part_off')?.assembly_id, 'part_off');

        const barDia = Math.max(24, Math.min(120, Number(stock?.diameter_mm) || 40));
        const stickout = Math.max(45, Math.min(120, Number(stock?.stickout_mm) || 75));
        const od1 = Math.round(barDia * 0.68 * 10) / 10;
        const od2 = Math.round(barDia * 0.88 * 10) / 10;
        const zMid = Math.round(stickout * 0.34 * 10) / 10;
        const zBack = Math.round(stickout * 0.68 * 10) / 10;
        const zJaw = Math.round((zBack + 12) * 10) / 10;
        estCycle = 52.4;

        clearncSource = `clearnc v1

program "${partName}" {
  flavor:   lathe
  units:    metric
  material: "${matGrade}"
  author:   step_provider
}

stock {
  form:      round_bar
  dia:       ${barDia}mm
  stick_out: ${stickout}mm
}

tools {
  tool ${odRough}  { type: od_turn,  insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool ${odFinish} { type: od_turn,  insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool ${partOff}  { type: part_off, width: 3.0mm, max_dia: ${Math.max(40, Math.ceil(barDia + 6))}mm }
}

profile step_od (side: od) {
  start dia 0mm, z 0mm
  line  dia ${od1}mm, z 0mm chamfer 1.0mm
  line  dia ${od1}mm, z -${zMid}mm
  line  dia ${od2}mm, z -${zMid}mm chamfer 1.0mm
  line  dia ${od2}mm, z -${zBack}mm
}

setup "Op 1 - Turned Part from STEP" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -${zJaw}mm
  }

  datum {
    z_zero: finished_front_face
  }

  safety {
    safe_index:    (dia ${Math.round(barDia + 120)}mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2600 rpm
  }

  step "Face front datum to Z0" {
    face {
      tool:    ${odRough}
      from_z:  1.5mm
      to_z:    0mm
      doc:     1.0mm
      speed:   180 m/min
      feed:    0.20 mm/rev
      coolant: flood
    }
  }

  step "Rough & finish stepped OD" {
    turn_rough {
      tool:      ${odRough}
      profile:   step_od
      doc:       1.5mm
      leave_dia: 0.4mm
      leave_z:   0.15mm
      speed:     180 m/min
      feed:      0.24 mm/rev
      coolant:   flood
    }

    turn_finish {
      tool:    ${odFinish}
      profile: step_od
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }

  step "Part off finished component" {
    part_off {
      tool:            ${partOff}
      at_z:            -${zBack}mm
      to_dia:          dia 0mm
      back_chamfer:    0.5mm
      slow_feed_below: dia 12mm
      speed:           120 m/min
      feed:            0.06 mm/rev
      coolant:         flood
    }
  }
}
`;
      } else {
        const faceTool = toIdent(tools.find((t) => t.category === 'face_mill')?.assembly_id, 'fm_50');
        const endMill = toIdent(
          tools.find((t) => t.category === 'end_mill' && Number(t.diameter_mm) >= 8 && Number(t.diameter_mm) <= 12)?.assembly_id ||
            tools.find((t) => t.category === 'end_mill')?.assembly_id,
          'em_10'
        );
        const spotTool = toIdent(tools.find((t) => t.category === 'spot_drill')?.assembly_id, 'sd_8');
        const drillTool = toIdent(tools.find((t) => t.category === 'drill_bit')?.assembly_id, 'dr_6_8');

        const sx = Math.max(80, Math.min(400, Number(stock?.x_mm) || 120));
        const sy = Math.max(60, Math.min(300, Number(stock?.y_mm) || 80));
        const sz = Math.max(20, Math.min(100, Number(stock?.z_mm) || 26));
        const pW = Math.round(sx * 0.50);
        const pH = Math.round(sy * 0.45);
        const hx = Math.round(sx * 0.36);
        const hy = Math.round(sy * 0.34);
        const jawTopZ = Math.round((sz - 6) * 10) / 10;
        estCycle = 78.6;

        clearncSource = `clearnc v1

program "${partName}" {
  flavor:   mill_3axis
  units:    metric
  material: "${matGrade}"
  author:   step_provider
}

stock {
  form: block
  size: (${sx}mm, ${sy}mm, ${sz}mm)
}

tools {
  tool ${faceTool}  { type: face_mill,     dia: 50mm, flutes: 5, reach: 45mm, max_step_over: 75% }
  tool ${endMill}   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 50mm, center_cutting: true }
  tool ${spotTool}  { type: spot_drill,    dia: 8mm,  angle: 90deg, reach: 42mm }
  tool ${drillTool} { type: twist_drill,   dia: 6.8mm, max_depth: 50mm }
}

contour center_pocket {
  rect center: (0mm, 0mm), size: (${pW}mm, ${pH}mm), corner_rad: 6mm
}

setup "Op 1 - Top Features from STEP" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -${jawTopZ}mm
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

  step "Face top datum surface to Z0" {
    face_mill {
      tool:      ${faceTool}
      from_z:    1.5mm
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1400 mm/min
      coolant:   flood
    }
  }

  step "Machine central rectangular pocket" {
    pocket {
      tool:        ${endMill}
      boundary:    center_pocket
      z_top:       0mm
      z_bottom:    -8mm
      step_down:   2.5mm
      step_over:   45%
      entry:       helix(dia: 8mm, ramp: 3deg)
      leave_wall:  0.2mm
      leave_floor: 0.1mm
      speed:       8000 rpm
      feed:        1200 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      ${endMill}
      contour:   center_pocket
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 8mm
      lead_in:   arc(rad: 3mm)
      speed:     8500 rpm
      feed:      1000 mm/min
      coolant:   flood
    }
  }

  step "Spot and drill 4 corner mounting holes" {
    spot_drill {
      tool:    ${spotTool}
      at:      [(-${hx}mm, -${hy}mm), (${hx}mm, -${hy}mm), (${hx}mm, ${hy}mm), (-${hx}mm, ${hy}mm)]
      z_top:   0mm
      depth:   2.5mm
      speed:   4500 rpm
      feed:    280 mm/min
      coolant: flood
    }

    drill {
      tool:    ${drillTool}
      at:      [(-${hx}mm, -${hy}mm), (${hx}mm, -${hy}mm), (${hx}mm, ${hy}mm), (-${hx}mm, ${hy}mm)]
      z_top:   0mm
      depth:   12mm
      peck:    4mm
      speed:   4200 rpm
      feed:    360 mm/min
      coolant: flood
    }
  }
}
`;
      }

      checkAbort();
      onProgress?.('done', request?.preview_only ? 'Preview mesh ready' : 'Generated ClearNC program');

      const buildMockBoxMesh = (sx, sy, sz, zMin, frame, convention) => {
        const hx = sx * 0.5, hy = sy * 0.5, zMax = zMin + sz;
        const pos = new Float32Array([
          // +Z top
          -hx,-hy,zMax,  hx,-hy,zMax,  hx,hy,zMax,  -hx,hy,zMax,
          // -Z bottom
          -hx,hy,zMin,   hx,hy,zMin,   hx,-hy,zMin, -hx,-hy,zMin,
          // +Y back
          -hx,hy,zMin,  -hx,hy,zMax,   hx,hy,zMax,   hx,hy,zMin,
          // -Y front
          -hx,-hy,zMax, -hx,-hy,zMin,  hx,-hy,zMin,  hx,-hy,zMax,
          // +X right
           hx,-hy,zMin,  hx,hy,zMin,   hx,hy,zMax,   hx,-hy,zMax,
          // -X left
          -hx,hy,zMin,  -hx,-hy,zMin, -hx,-hy,zMax, -hx,hy,zMax,
        ]);
        const norm = new Float32Array([
          0,0,1, 0,0,1, 0,0,1, 0,0,1,
          0,0,-1, 0,0,-1, 0,0,-1, 0,0,-1,
          0,1,0, 0,1,0, 0,1,0, 0,1,0,
          0,-1,0, 0,-1,0, 0,-1,0, 0,-1,0,
          1,0,0, 1,0,0, 1,0,0, 1,0,0,
          -1,0,0, -1,0,0, -1,0,0, -1,0,0,
        ]);
        const idx = new Uint32Array([
          0,1,2, 0,2,3,  4,5,6, 4,6,7,  8,9,10, 8,10,11,
          12,13,14, 12,14,15,  16,17,18, 16,18,19,  20,21,22, 20,22,23,
        ]);
        const edges = new Float32Array([
          -hx,-hy,zMin, hx,-hy,zMin,  hx,-hy,zMin, hx,hy,zMin,  hx,hy,zMin, -hx,hy,zMin,  -hx,hy,zMin, -hx,-hy,zMin,
          -hx,-hy,zMax, hx,-hy,zMax,  hx,-hy,zMax, hx,hy,zMax,  hx,hy,zMax, -hx,hy,zMax,  -hx,hy,zMax, -hx,-hy,zMax,
          -hx,-hy,zMin,-hx,-hy,zMax,  hx,-hy,zMin, hx,-hy,zMax, hx,hy,zMin, hx,hy,zMax,   -hx,hy,zMin,-hx,hy,zMax,
        ]);
        return {
          format: 'indexed_f32_le_b64',
          positions_f32_b64: encodeFloat32LEBase64(pos),
          normals_f32_b64: encodeFloat32LEBase64(norm),
          indices_u32_b64: encodeUint32LEBase64(idx),
          edges_f32_b64: encodeFloat32LEBase64(edges),
          vertex_count: 24,
          triangle_count: 12,
          edge_segment_count: 12,
          bbox_mm: { min: [-hx, -hy, zMin], max: [hx, hy, zMax] },
          dimensions_mm: { x: sx, y: sy, z: sz },
          frame,
          units: 'mm',
          coordinate_convention: convention,
        };
      };

      const wantMesh = Boolean(request?.preview_only || request?.include_cad_mesh);
      let cadMesh = null;
      if (wantMesh) {
        if (family === 'lathe') {
          const barDia = Math.max(24, Math.min(120, Number(stock?.diameter_mm) || 40));
          const stickout = Math.max(45, Math.min(120, Number(stock?.stickout_mm) || 75));
          const zBack = Math.round(stickout * 0.68 * 10) / 10;
          const od2 = Math.round(barDia * 0.88 * 10) / 10;
          cadMesh = buildMockBoxMesh(
            od2,
            od2,
            zBack,
            request?.preview_only ? 0 : -zBack,
            request?.preview_only ? 'raw_step' : 'op1_datum',
            request?.preview_only ? 'raw_step_mm' : 'lathe_op1_spindle_z'
          );
        } else {
          const sx = Math.max(80, Math.min(400, Number(stock?.x_mm) || 120));
          const sy = Math.max(60, Math.min(300, Number(stock?.y_mm) || 80));
          const sz = Math.max(20, Math.min(100, Number(stock?.z_mm) || 26));
          cadMesh = buildMockBoxMesh(
            sx - 4,
            sy - 4,
            sz - 4,
            request?.preview_only ? 0 : -(sz - 2),
            request?.preview_only ? 'raw_step' : 'op1_datum',
            request?.preview_only ? 'raw_step_mm' : 'mill_op1_workpiece'
          );
        }
      }

      const resp = {
        ok: true,
        process_family: family,
        part_name: partName,
        material: matGrade,
        controller: request?.controller || 'mitsubishi_m80',
        classification_summary: {
          status: 'classified',
          family,
          confidence,
          source: 'mock_provider',
        },
        clearnc_source: request?.preview_only ? '' : clearncSource,
        estimated_cycle_seconds: request?.preview_only ? null : estCycle,
        warnings: request?.preview_only ? [] : warnings,
        errors: [],
      };
      if (cadMesh) resp.cad_mesh = cadMesh;
      return resp;
    },
  };
}

/**
 * Main Studio STEP Provider Manager.
 * Strictly lazy-spawns the Web Worker only when verifying or evaluating a STEP file.
 */
const DESIGN2CNC_CDN_PREFIX = 'https://cdn.primeform.in/step-provider/';
const MANIFEST_TTL_MS = 60_000;

export function isDesign2CncUrl(url) {
  const s = String(url || '').toLowerCase();
  return s.includes('design2cnc') || s.includes('cdn.primeform.in/step-provider/');
}

function isDesign2CncLatestUrl(url) {
  const s = String(url || '').trim().toLowerCase();
  return s.startsWith(DESIGN2CNC_CDN_PREFIX) && s.includes('/latest/');
}

function extractVersionFromUrl(url) {
  const m = String(url || '').match(/\/(v\d+\.\d+\.\d+(?:[-+][0-9A-Za-z.-]+)?)\//i);
  return m ? m[1] : null;
}

export class ClearNCStepProviderClient {
  constructor({ workspace = null } = {}) {
    this._workspace = workspace;
    this._embedderConfig = null; // { mode: 'url'|'bytes'|'adapter'|'mock', url?, bytes?, sha256?, name?, adapter? }
    this._sessionLocalWasm = null; // { name, bytes, sha256 }
    this._worker = null;
    this._reqId = 0;
    this._inflight = null; // { id, reject, abortController }
    this._resolvedManifest = null; // { sourceUrl, version, sha256, bytes, resolvedUrl, fetchedAt }
    this._manifestPromise = null;
    this._runtimeProviderVersion = null;
  }

  /**
   * Configure provider programmatically (Embedder API: `studio.setStepProvider(...)`).
   * Pass `null` to clear embedder override and revert to user Studio settings.
   */
  setEmbedderProvider(spec) {
    if (!spec) {
      this._embedderConfig = null;
      return;
    }
    if (typeof spec === 'string') {
      const cleanUrl = spec.trim();
      this._embedderConfig = {
        mode: 'url',
        url: cleanUrl,
        label: isDesign2CncUrl(cleanUrl) ? null : cleanUrl,
      };
      return;
    }
    if (spec.adapter && typeof spec.adapter.evaluate === 'function') {
      this._embedderConfig = {
        mode: 'adapter',
        adapter: spec.adapter,
        label: spec.name || spec.adapter.name || 'Custom JS Provider Adapter',
      };
      return;
    }
    if (spec.mock) {
      this._embedderConfig = {
        mode: 'mock',
        adapter: createMockStepProvider(typeof spec.mock === 'object' ? spec.mock : {}),
        label: 'Built-in Mock / Test Provider',
      };
      return;
    }
    if (spec.bytes) {
      const u8 = spec.bytes instanceof Uint8Array ? spec.bytes : new Uint8Array(spec.bytes);
      this._embedderConfig = {
        mode: 'bytes',
        bytes: u8,
        sha256: spec.sha256 || '',
        label: spec.name || 'Embedded WASM Provider',
      };
      return;
    }
    if (spec.url && typeof spec.url === 'string') {
      const cleanUrl = spec.url.trim();
      let hostLabel = 'External HTTPS WASM Provider';
      try {
        hostLabel = `External WASM (${new URL(cleanUrl).hostname})`;
      } catch (_e) { /* keep default */ }
      this._embedderConfig = {
        mode: 'url',
        url: cleanUrl,
        label: spec.name || (isDesign2CncUrl(cleanUrl) ? null : hostLabel),
      };
      return;
    }
    throw new Error('setStepProvider expects { url }, { bytes }, { adapter }, { mock: true }, or null.');
  }

  /**
   * Store a local `.wasm` binary picked/dropped by the user (and optionally cache it in local IndexedDB).
   */
  async setLocalWasmFile(name, bytes, { cacheLocally = true } = {}) {
    const u8 = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
    const sha256 = await computeSha256Hex(u8);
    this._sessionLocalWasm = { name: name || 'provider.wasm', bytes: u8, sha256 };

    if (this._workspace) {
      if (cacheLocally) {
        await this._workspace.saveProviderWasmBlob(LOCAL_WASM_BLOB_KEY, this._sessionLocalWasm).catch(() => {});
      } else {
        await this._workspace.deleteProviderWasmBlob(LOCAL_WASM_BLOB_KEY).catch(() => {});
      }
      await this._workspace.saveStepProviderConfig({
        mode: 'local',
        localFileName: this._sessionLocalWasm.name,
        localSha256: sha256,
        cacheLocalWasm: Boolean(cacheLocally),
      });
    }
    return { name: this._sessionLocalWasm.name, sha256, byteLength: u8.byteLength };
  }

  async clearUserProvider() {
    this._sessionLocalWasm = null;
    if (this._workspace) {
      await this._workspace.deleteProviderWasmBlob(LOCAL_WASM_BLOB_KEY).catch(() => {});
      await this._workspace.saveStepProviderConfig({
        mode: 'none',
        url: '',
        localFileName: '',
        localSha256: '',
      });
    }
    this._recycleWorker();
  }

  /**
   * Resolve the live version manifest (`.../latest/version.json`) for Design2CNC `latest` URLs
   * so Studio automatically picks up new releases and caches the immutable versioned `.wasm` binary.
   */
  async resolveLatestManifest(url, { force = false } = {}) {
    const cleanUrl = String(url || '').trim();
    if (!isDesign2CncLatestUrl(cleanUrl)) {
      return null;
    }
    const now = Date.now();
    if (
      !force &&
      this._resolvedManifest &&
      this._resolvedManifest.sourceUrl === cleanUrl &&
      now - this._resolvedManifest.fetchedAt < MANIFEST_TTL_MS
    ) {
      return this._resolvedManifest;
    }
    if (!force && this._manifestPromise && this._manifestPromise.sourceUrl === cleanUrl) {
      return this._manifestPromise.promise;
    }
    const manifestUrl = cleanUrl.replace(/\/[^/]+$/, '/version.json');
    const promise = (async () => {
      try {
        const resp = await fetch(manifestUrl, {
          mode: 'cors',
          credentials: 'omit',
          cache: 'no-cache',
        });
        if (!resp.ok) return null;
        const data = await resp.json();
        const ver = typeof data?.version === 'string' ? data.version.trim() : '';
        if (!ver) return null;
        const wasmFile = cleanUrl.slice(cleanUrl.lastIndexOf('/') + 1) || 'clearnc-step-provider.wasm';
        const basePrefix = cleanUrl.replace(/\/latest\/[^/]+$/i, '');
        const resolvedUrl = `${basePrefix}/${encodeURIComponent(ver)}/${wasmFile}`;
        const entry = {
          sourceUrl: cleanUrl,
          version: ver,
          sha256: typeof data?.sha256 === 'string' ? data.sha256 : null,
          bytes: Number.isFinite(Number(data?.bytes)) ? Number(data.bytes) : null,
          resolvedUrl,
          fetchedAt: Date.now(),
        };
        this._resolvedManifest = entry;
        return entry;
      } catch (_err) {
        return this._resolvedManifest && this._resolvedManifest.sourceUrl === cleanUrl
          ? this._resolvedManifest
          : null;
      } finally {
        if (this._manifestPromise && this._manifestPromise.sourceUrl === cleanUrl) {
          this._manifestPromise = null;
        }
      }
    })();
    this._manifestPromise = { sourceUrl: cleanUrl, promise };
    return promise;
  }

  /**
   * Refresh live metadata (e.g., latest Design2CNC version) for the active URL provider.
   */
  async refreshProviderMetadata({ force = false } = {}) {
    const activeUrl =
      this._embedderConfig?.mode === 'url'
        ? this._embedderConfig.url
        : this._workspace?.getStepProviderConfig?.()?.mode === 'url'
          ? this._workspace.getStepProviderConfig().url
          : '';
    if (activeUrl && isDesign2CncLatestUrl(activeUrl)) {
      await this.resolveLatestManifest(activeUrl, { force });
    }
    return this.getStatusSummary();
  }

  /**
   * Return a clean UI-ready description of the currently active provider configuration.
   */
  getStatusSummary() {
    const resolveUrlVersion = (u) => {
      if (this._resolvedManifest && this._resolvedManifest.sourceUrl === u && this._resolvedManifest.version) {
        return this._resolvedManifest.version;
      }
      return extractVersionFromUrl(u) || this._runtimeProviderVersion || null;
    };
    const resolveUrlDetail = (u) => {
      if (this._resolvedManifest && this._resolvedManifest.sourceUrl === u && this._resolvedManifest.resolvedUrl) {
        return this._resolvedManifest.resolvedUrl;
      }
      return u;
    };
    if (this._embedderConfig) {
      const embedUrl = this._embedderConfig.url || '';
      const isD2c = isDesign2CncUrl(embedUrl);
      const version = isD2c ? resolveUrlVersion(embedUrl) : extractVersionFromUrl(embedUrl);
      const defaultLabel = isD2c ? 'Design2CNC' : 'Embedder Provider';
      return {
        configured: true,
        source: 'embedder',
        mode: this._embedderConfig.mode,
        isDesign2Cnc: isD2c,
        version,
        channel: isDesign2CncLatestUrl(embedUrl) ? 'latest' : version ? 'pinned' : null,
        label: this._embedderConfig.label || defaultLabel,
        detail: resolveUrlDetail(embedUrl) || this._embedderConfig.mode,
      };
    }
    const cfg = this._workspace?.getStepProviderConfig?.() || { mode: 'none' };
    if (cfg.mode === 'url' && cfg.url) {
      const isD2c = isDesign2CncUrl(cfg.url);
      const version = isD2c ? resolveUrlVersion(cfg.url) : extractVersionFromUrl(cfg.url);
      return {
        configured: true,
        source: 'user',
        mode: 'url',
        isDesign2Cnc: isD2c,
        version,
        channel: isDesign2CncLatestUrl(cfg.url) ? 'latest' : version ? 'pinned' : null,
        label: isD2c ? 'Design2CNC' : 'External HTTPS WASM Provider',
        detail: resolveUrlDetail(cfg.url),
      };
    }
    if (cfg.mode === 'local' && (this._sessionLocalWasm || cfg.localFileName)) {
      const fileName = this._sessionLocalWasm?.name || cfg.localFileName;
      const sha = this._sessionLocalWasm?.sha256 || cfg.localSha256 || '';
      const isD2c = isDesign2CncUrl(fileName);
      return {
        configured: true,
        source: 'user',
        mode: 'local',
        isDesign2Cnc: isD2c,
        version: this._runtimeProviderVersion || null,
        channel: null,
        label: isD2c ? `Design2CNC Local (${fileName})` : `Local WASM (${fileName})`,
        detail: sha ? `SHA-256 ${sha.slice(0, 12)}…` : fileName,
      };
    }
    if (cfg.mode === 'mock') {
      return {
        configured: true,
        source: 'user',
        mode: 'mock',
        isDesign2Cnc: false,
        version: null,
        channel: null,
        label: 'Built-in Mock / Test Provider',
        detail: 'Synthetic fixture generator (no external STEP engine)',
      };
    }
    return {
      configured: false,
      source: 'none',
      mode: 'none',
      isDesign2Cnc: false,
      version: null,
      channel: null,
      label: 'No STEP Provider Configured',
      detail: 'Configure an HTTPS .wasm URL, drop a local .wasm binary, or enable the Mock Provider.',
    };
  }

  _ensureWorker() {
    if (!this._worker) {
      const workerUrl = new URL(`./clearnc-step-worker.js${assetQuery}`, import.meta.url);
      this._worker = new Worker(workerUrl, { type: 'module' });
    }
    return this._worker;
  }

  _recycleWorker() {
    if (this._worker) {
      try {
        this._worker.terminate();
      } catch (_e) { /* ignore */ }
      this._worker = null;
    }
  }

  /**
   * Immediately cancel any in-flight STEP evaluation and recycle the Worker cleanly.
   */
  cancel() {
    if (!this._inflight) return false;
    const active = this._inflight;
    this._inflight = null;
    if (active.abortController) {
      try {
        active.abortController.abort();
      } catch (_e) { /* ignore */ }
    }
    this._recycleWorker();
    active.reject(new Error('STEP import cancelled by user.'));
    return true;
  }

  async _resolveExecutionTarget() {
    if (this._embedderConfig) {
      if (this._embedderConfig.mode === 'adapter' || this._embedderConfig.mode === 'mock') {
        return { kind: 'adapter', adapter: this._embedderConfig.adapter };
      }
      if (this._embedderConfig.mode === 'bytes') {
        const sha = this._embedderConfig.sha256 || (await computeSha256Hex(this._embedderConfig.bytes));
        this._embedderConfig.sha256 = sha;
        return { kind: 'wasm', cacheKey: `bytes:${sha}`, wasmBytes: this._embedderConfig.bytes };
      }
      if (this._embedderConfig.mode === 'url') {
        const rawUrl = this._embedderConfig.url;
        const manifest = await this.resolveLatestManifest(rawUrl);
        const effUrl = manifest?.resolvedUrl || rawUrl;
        return { kind: 'wasm', cacheKey: `url:${effUrl}`, url: effUrl };
      }
    }

    const cfg = this._workspace?.getStepProviderConfig?.() || { mode: 'none' };
    if (cfg.mode === 'mock') {
      return { kind: 'adapter', adapter: createMockStepProvider() };
    }
    if (cfg.mode === 'url' && cfg.url) {
      const manifest = await this.resolveLatestManifest(cfg.url);
      const effUrl = manifest?.resolvedUrl || cfg.url;
      return { kind: 'wasm', cacheKey: `url:${effUrl}`, url: effUrl };
    }
    if (cfg.mode === 'local') {
      if (this._sessionLocalWasm?.bytes) {
        return {
          kind: 'wasm',
          cacheKey: `local:${this._sessionLocalWasm.sha256}`,
          wasmBytes: this._sessionLocalWasm.bytes,
        };
      }
      if (this._workspace) {
        const cached = await this._workspace.getProviderWasmBlob(LOCAL_WASM_BLOB_KEY).catch(() => null);
        if (cached && cached.bytes) {
          const u8 = cached.bytes instanceof Uint8Array ? cached.bytes : new Uint8Array(cached.bytes);
          this._sessionLocalWasm = {
            name: cached.name || cfg.localFileName || 'provider.wasm',
            bytes: u8,
            sha256: cached.sha256 || cfg.localSha256 || (await computeSha256Hex(u8)),
          };
          return {
            kind: 'wasm',
            cacheKey: `local:${this._sessionLocalWasm.sha256}`,
            wasmBytes: this._sessionLocalWasm.bytes,
          };
        }
      }
      throw new Error(
        'Local .wasm provider was not cached across sessions. Please select the local .wasm file again in Provider Settings.'
      );
    }

    throw new Error(
      'No external STEP-to-ClearNC provider is configured. Set an HTTPS .wasm URL, load a local .wasm file, or enable the Mock Provider in Settings.'
    );
  }

  _sendWorkerRequest(payload, { onProgress } = {}) {
    const worker = this._ensureWorker();
    const id = ++this._reqId;

    return new Promise((resolve, reject) => {
      const cleanup = () => {
        worker.removeEventListener('message', onMsg);
        worker.removeEventListener('error', onErr);
        if (this._inflight && this._inflight.id === id) {
          this._inflight = null;
        }
      };

      const onMsg = (event) => {
        const data = event.data || {};
        if (data.id !== id) return;
        if (data.type === 'progress') {
          onProgress?.(data.stage, data.message);
          return;
        }
        cleanup();
        if (data.type === 'error') {
          reject(new Error(data.error || 'External STEP provider worker failed.'));
        } else {
          resolve(data);
        }
      };

      const onErr = (err) => {
        cleanup();
        this._recycleWorker();
        reject(new Error(`STEP provider worker crashed: ${err?.message || 'Worker error'}`));
      };

      this._inflight = { id, reject, abortController: null };
      worker.addEventListener('message', onMsg);
      worker.addEventListener('error', onErr);
      worker.postMessage({ ...payload, id });
    });
  }

  /**
   * Explicitly verify the active provider (lazy-loads, compiles, and verifies all 6 C-ABI exports).
   */
  async verifyProvider({ onProgress } = {}) {
    const target = await this._resolveExecutionTarget();
    if (target.kind === 'adapter') {
      if (typeof target.adapter.verify === 'function') {
        return target.adapter.verify();
      }
      return { ok: true, info: { mode: 'adapter' } };
    }
    const res = await this._sendWorkerRequest(
      {
        type: 'verify',
        cacheKey: target.cacheKey,
        url: target.url || null,
        wasmBytes: target.wasmBytes || null,
      },
      { onProgress }
    );
    return res;
  }

  /**
   * Fast pre-generation 3D preview (`preview_only: true` on v0.2.0+ providers).
   * Returns classification + `cad_mesh` without running full CAM planning.
   */
  async previewStep(stepBytes, { partName = 'part', meshDeflectionMm = null } = {}, { onProgress } = {}) {
    const cleanPart =
      String(partName || 'part')
        .replace(/^.*[\\/]/, '')
        .replace(/\.(step|stp)$/i, '')
        .trim() || 'part';
    const req = {
      part_name: cleanPart,
      preview_only: true,
    };
    if (Number(meshDeflectionMm) > 0) {
      req.mesh_deflection_mm = Number(meshDeflectionMm);
    }
    return this.evaluateStep(stepBytes, req, { onProgress });
  }

  /**
   * Evaluate raw `.step` / `.stp` bytes with the canonical JSON request payload.
   */
  async evaluateStep(stepBytes, request, { onProgress } = {}) {
    const target = await this._resolveExecutionTarget();
    const stepU8 = stepBytes instanceof Uint8Array ? stepBytes : new Uint8Array(stepBytes);

    if (target.kind === 'adapter') {
      const abortController = new AbortController();
      const id = ++this._reqId;
      return new Promise((resolve, reject) => {
        this._inflight = { id, reject, abortController };
        Promise.resolve(
          target.adapter.evaluate(stepU8, request, {
            signal: abortController.signal,
            onProgress,
          })
        )
          .then((res) => {
            if (this._inflight && this._inflight.id === id) this._inflight = null;
            resolve(res);
          })
          .catch((err) => {
            if (this._inflight && this._inflight.id === id) this._inflight = null;
            reject(err);
          });
      });
    }

    const res = await this._sendWorkerRequest(
      {
        type: 'evaluate',
        cacheKey: target.cacheKey,
        url: target.url || null,
        wasmBytes: target.wasmBytes || null,
        stepBytes: stepU8,
        requestJson: JSON.stringify(request),
      },
      { onProgress }
    );

    if (!res.ok) {
      throw new Error(res.error || 'STEP provider evaluation failed.');
    }
    const runtimeVer =
      res.result?.provider_version ||
      res.result?.engine_version ||
      res.result?.meta?.provider_version ||
      res.result?.version ||
      null;
    if (typeof runtimeVer === 'string' && runtimeVer.trim()) {
      this._runtimeProviderVersion = runtimeVer.trim();
    }
    return res.result;
  }
}
