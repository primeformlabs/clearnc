/**
 * ClearNC Studio Tool Crib, Workholding Setup, Provider Settings & STEP Import Modals
 *
 * Framework-free Shadow-DOM modal components styled with ClearNC Studio's dark/light
 * datasheet CSS variables. Zero external dependencies.
 */

import {
  MILL_TOOL_CATEGORIES,
  LATHE_TOOL_TYPES,
  PROBE_PROTOCOLS,
  TOOL_MATERIALS,
  UDRILL_METRIC_PRESETS,
  MATERIAL_PRESETS,
  MILL_WORKHOLDING_TYPES,
  LATHE_CHUCK_TYPES,
  isLatheFlavor,
  sanitizeTool,
  validateTool,
  createUDrillFromPreset,
  exportToolCribJson,
  importToolCribJson,
} from './clearnc-tooling.js?v=0.29.45';
import {
  downloadTextFile,
  DEFAULT_STEP_PROVIDER_URL,
  DESIGN2CNC_REPO_URL,
  DESIGN2CNC_SITE_URL,
} from './clearnc-workspace.js?v=0.29.45';
import { buildStepEvalRequest } from './clearnc-step-provider.js?v=0.29.45';
import { StepPreviewCanvas } from './clearnc-step-preview.js?v=0.29.45';
import { tessellateStepWithSolidcoreWasm, meshToPreviewCadMesh } from './clearnc-step-diff.js?v=0.29.45';

function escapeHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&#39;');
}

function formatBytes(n) {
  const num = Number(n) || 0;
  if (num < 1024) return `${num} B`;
  if (num < 1024 * 1024) return `${(num / 1024).toFixed(1)} KB`;
  return `${(num / (1024 * 1024)).toFixed(2)} MB`;
}

function fmtToolCode(tool, flavor) {
  const t = Number(tool.tool_number ?? tool.pocket ?? 1);
  const h = Number(tool.length_offset_number ?? t);
  if (isLatheFlavor(flavor)) {
    return `T${String(t).padStart(2, '0')}${String(h).padStart(2, '0')}`;
  }
  const d = Number(tool.diameter_offset_number ?? t);
  const parts = [`T${t}`];
  if (h !== t || d !== t) {
    parts.push(`H${h}`, `D${d}`);
  } else {
    parts.push(`H${h}/D${d}`);
  }
  return parts.join(' ');
}

function fmtToolGeometry(tool, flavor) {
  const isProbe = isLatheFlavor(flavor) ? tool.type === 'touch_probe' : tool.category === 'touch_probe';
  if (isProbe) {
    const sDia = tool.stylus_dia ?? tool.diameter_mm ?? 6;
    const sLen = tool.stylus_len ?? tool.reach_mm ?? tool.max_reach_mm ?? 50;
    const proto = tool.probe_protocol || 'auto';
    const appF = tool.approach_feed ?? 1500;
    const measF = tool.measure_feed ?? 150;
    const ot = tool.overtravel ?? 3;
    return `Ruby Ø${sDia}mm · L ${sLen}mm · ${proto} · F${appF}/${measF} · OT ${ot}mm`;
  }
  if (isLatheFlavor(flavor)) {
    if (tool.type === 'u_drill') {
      const bits = [
        `Ø${tool.diameter_mm}mm`,
        `${tool.angle_deg || 180}° Flat`,
        `${tool.insert_count || tool.flutes || 2} Inserts`,
      ];
      if (tool.max_depth_mm) bits.push(`depth ${tool.max_depth_mm}`);
      if (tool.through_coolant !== false) bits.push('TSC');
      if (tool.nose_rad_mm) bits.push(`R${tool.nose_rad_mm}`);
      return bits.join(' · ');
    }
    const bits = [];
    if (tool.diameter_mm) {
      bits.push(tool.body_dia_mm ? `Ø${tool.diameter_mm}×Ø${tool.body_dia_mm}` : `Ø${tool.diameter_mm}`);
    }
    if (tool.angle_deg) bits.push(`${tool.angle_deg}°`);
    if (tool.nose_rad_mm) bits.push(`R${tool.nose_rad_mm}`);
    if (tool.width_mm) bits.push(`W${tool.width_mm}`);
    if (tool.min_bore_mm) bits.push(`minØ${tool.min_bore_mm}`);
    if (tool.max_depth_mm) bits.push(`depth ${tool.max_depth_mm}`);
    const handTag = tool.hand === 'left' ? 'LH' : tool.hand === 'neutral' ? 'N' : 'RH';
    const mountTag = tool.mounting === 'upright' ? ' · upright' : '';
    bits.push(`${handTag}${mountTag} · tip ${tool.tip_direction}`);
    return bits.join(' · ');
  }
  if (tool.category === 'u_drill') {
    const bits = [
      `Ø${tool.diameter_mm}mm`,
      `${tool.angle_deg || 180}° Flat`,
      `${tool.insert_count || tool.flutes || 2} Inserts`,
      `FL ${tool.flute_length_mm}`,
      `reach ${tool.reach_mm}`,
    ];
    if (tool.through_coolant !== false) bits.push('TSC');
    bits.push('Indexable');
    return bits.join(' · ');
  }
  const bits = [`Ø${tool.diameter_mm}mm`, `${tool.flutes}F`, `FL ${tool.flute_length_mm}`, `reach ${tool.reach_mm}`];
  if (tool.angle_deg) bits.push(`${tool.angle_deg}°`);
  if (tool.pitch_mm) bits.push(`P${tool.pitch_mm}`);
  const matBadge =
    tool.tool_material === 'hss'
      ? 'HSS (M2)'
      : tool.tool_material === 'hss_co'
        ? 'HSS-Co'
        : tool.tool_material === 'coated_carbide'
          ? 'Coated Carbide'
          : tool.tool_material === 'indexable'
            ? 'Indexable'
            : 'Carbide';
  bits.push(matBadge);
  return bits.join(' · ');
}

const FLAVOR_TABS = [
  { id: 'mill_3axis', label: '3-Axis Mill' },
  { id: 'lathe', label: 'CNC Lathe' },
  { id: 'mill_5axis', label: '5-Axis Mill' },
  { id: 'mill_turn', label: 'Mill-Turn' },
];

/* ============================================================================
 * 1. Tool Crib, Workholding Setup & STEP Provider Settings Modal
 * ========================================================================== */

export function openToolsAndSetupModal(
  shadowRoot,
  {
    workspace,
    providerClient,
    initialTab = 'crib', // 'crib' | 'setup' | 'provider'
    initialFlavor = 'mill_3axis',
    onChanged = null,
    onToast = null,
  } = {}
) {
  // Remove any existing setup modal
  const mountRoot = shadowRoot.querySelector('.studio-root') || shadowRoot;
  shadowRoot.querySelector('.cnc-setup-backdrop')?.remove();

  let activeTab = ['crib', 'setup', 'provider'].includes(initialTab) ? initialTab : 'crib';
  let activeFlavor = FLAVOR_TABS.some((f) => f.id === initialFlavor) ? initialFlavor : 'mill_3axis';
  let searchQuery = '';
  let categoryFilter = 'all';
  let editingIndex = null; // null | number | -1 (new)
  let draftTool = null;
  let formErrors = [];
  let providerVerifyMsg = null; // { kind: 'ok'|'err'|'info', text: string }
  let verifyingProvider = false;
  let syncingCompany = false;
  let viewerSelectedCribId = null;

  const backdrop = document.createElement('div');
  backdrop.className = 'studio-modal-backdrop cnc-setup-backdrop';
  backdrop.setAttribute('role', 'dialog');
  backdrop.setAttribute('aria-modal', 'true');
  backdrop.setAttribute('aria-label', 'Tool Crib, Setup & STEP Provider');

  const close = () => {
    backdrop.remove();
    document.removeEventListener('keydown', onKeyDown);
  };
  backdrop.addEventListener('click', (e) => {
    if (e.target === backdrop) close();
  });
  const onKeyDown = (e) => {
    if (e.key === 'Escape') {
      e.preventDefault();
      close();
    }
  };
  document.addEventListener('keydown', onKeyDown);

  const notifyChange = (reason) => {
    try {
      onChanged?.(reason);
    } catch (_e) { /* ignore */ }
  };

  function getCompanyStatus() {
    return typeof workspace?.getCompanyToolsStatus === 'function'
      ? workspace.getCompanyToolsStatus()
      : {
          isCompanyMode: false,
          teamId: null,
          teamName: '',
          readOnly: false,
          synced: false,
          updatedBy: null,
          updatedByName: null,
          updatedAt: null,
        };
  }

  function isReadOnly() {
    const st = getCompanyStatus();
    return Boolean(st.isCompanyMode && st.readOnly);
  }

  function getActiveCrib() {
    if (isReadOnly() && viewerSelectedCribId) {
      const rec = workspace.getToolCrib(viewerSelectedCribId);
      if (rec && rec.flavor === activeFlavor) return rec;
    }
    return workspace.getActiveToolCrib(activeFlavor);
  }

  function makeBlankTool(flavor, crib) {
    const nextNum =
      (crib?.tools || []).reduce((max, t) => Math.max(max, Number(t.tool_number ?? t.pocket ?? 0)), 0) + 1;
    if (isLatheFlavor(flavor)) {
      return sanitizeTool(
        {
          assembly_id: `L-${nextNum}`,
          name: `Station ${nextNum} OD Tool`,
          type: 'od_turn',
          tool_number: nextNum,
          length_offset_number: nextNum,
          nose_rad_mm: 0.4,
          hand: 'left',
          mounting: 'upright',
          tip_direction: 3,
          nose_comp: true,
        },
        flavor,
        nextNum
      );
    }
    return sanitizeTool(
      {
        assembly_id: `T-${nextNum}`,
        name: `10mm End Mill`,
        category: 'end_mill',
        diameter_mm: 10,
        flutes: 3,
        flute_length_mm: 25,
        reach_mm: 45,
        shank_diameter_mm: 10,
        holder_diameter_mm: 34,
        tool_material: 'carbide',
        pocket: nextNum,
        tool_number: nextNum,
        length_offset_number: nextNum,
        diameter_offset_number: nextNum,
      },
      flavor,
      nextNum
    );
  }

  function renderToolCribTab() {
    const cribs = workspace.listToolCribs(activeFlavor);
    const activeCrib = getActiveCrib() || cribs[0];
    const lathe = isLatheFlavor(activeFlavor);
    const categories = lathe ? LATHE_TOOL_TYPES : MILL_TOOL_CATEGORIES;
    const q = searchQuery.trim().toLowerCase();
    const readOnly = isReadOnly();
    const roDisabled = readOnly ? ' disabled' : '';

    const filteredTools = (activeCrib?.tools || [])
      .map((tool, idx) => ({ tool, idx }))
      .filter(({ tool }) => {
        const cat = lathe ? tool.type : tool.category;
        if (categoryFilter !== 'all' && cat !== categoryFilter) return false;
        if (!q) return true;
        return (
          String(tool.assembly_id || '').toLowerCase().includes(q) ||
          String(tool.name || '').toLowerCase().includes(q) ||
          String(cat || '').toLowerCase().includes(q) ||
          String(tool.tool_number ?? '').includes(q)
        );
      });

    return `
      <div class="tc-bar">
        <div class="tc-flavor-pills" role="tablist">
          ${FLAVOR_TABS.map(
            (f) => `<button type="button" class="tc-pill${f.id === activeFlavor ? ' is-active' : ''}" data-tc-flavor="${f.id}">${f.label}</button>`
          ).join('')}
        </div>
        <div class="tc-crib-controls">
          <select class="tc-select" data-el="tc-crib-select" aria-label="Active Tool Crib">
            ${cribs
              .map(
                (c) =>
                  `<option value="${escapeHtml(c.id)}"${c.id === activeCrib?.id ? ' selected' : ''}>${escapeHtml(c.name)} (${c.tools.length})</option>`
              )
              .join('')}
          </select>
          <button type="button" class="btn" data-tc-action="new-crib"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>+ New</button>
          <button type="button" class="btn" data-tc-action="dup-crib"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>Duplicate</button>
          <button type="button" class="btn" data-tc-action="reset-starter"${roDisabled} title="${readOnly ? 'View-only access' : 'Restore curated metric starter toolkit'}">Reset Starter</button>
          ${activeFlavor === 'mill_3axis' ? `<button type="button" class="btn" data-tc-action="load-m80-crib"${roDisabled} title="${readOnly ? 'View-only access' : 'Load Internal Shop M80 VMC physical tool crib (11 proven cutters)'}">M80 Shop Crib</button>` : ''}
          ${cribs.length > 1 ? `<button type="button" class="btn btn-danger-outline" data-tc-action="del-crib"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>Delete</button>` : ''}
        </div>
      </div>

      <div class="tc-subbar">
        <div class="tc-search-row">
          <input type="search" class="tc-input" data-el="tc-search" placeholder="Search ID, name, or pocket..." value="${escapeHtml(searchQuery)}" />
          <select class="tc-select" data-el="tc-cat-filter">
            <option value="all">All ${lathe ? 'Types' : 'Categories'}</option>
            ${categories
              .map(
                (c) => `<option value="${c.id}"${c.id === categoryFilter ? ' selected' : ''}>${escapeHtml(c.label)}</option>`
              )
              .join('')}
          </select>
          <button type="button" class="btn btn-primary" data-tc-action="add-tool"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>+ Add Tool</button>
        </div>
        <div class="tc-io-row">
          <label class="tc-check-label" title="Send active Tool Crib T/H/D numbers as tool_offsets when compiling in ClearNC Studio">
            <input type="checkbox" data-el="tc-apply-offsets"${activeCrib?.applyOffsetsToCompile !== false ? ' checked' : ''}${roDisabled} />
            <span>Apply T/H/D offsets to compiler</span>
          </label>
          <div style="display:flex;gap:6px;">
            <button type="button" class="btn" data-tc-action="import-json"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>Import JSON</button>
            <button type="button" class="btn" data-tc-action="export-json">Export JSON</button>
          </div>
        </div>
      </div>

      <div class="tc-workspace-split${!readOnly && editingIndex !== null ? ' has-editor' : ''}">
        <div class="tc-table-wrap">
          <table class="tc-table">
            <thead>
              <tr>
                <th>${lathe ? 'Station' : 'Pocket / Offsets'}</th>
                <th>Logical ID</th>
                <th>Display Name</th>
                <th>${lathe ? 'Type' : 'Category'}</th>
                <th>Geometry</th>
                <th>Offset Status</th>
                <th style="text-align:right;">Actions</th>
              </tr>
            </thead>
            <tbody>
              ${
                filteredTools.length === 0
                  ? `<tr><td colspan="7" class="tc-empty">No tools match the current filter.${readOnly ? '' : ' Click <strong>+ Add Tool</strong> to create one.'}</td></tr>`
                  : filteredTools
                      .map(({ tool, idx }) => {
                        const catVal = lathe ? tool.type : tool.category;
                        const catLabel = categories.find((c) => c.id === catVal)?.label || catVal;
                        const isRef = Boolean(tool.referenced);
                        return `
                          <tr class="${!readOnly && editingIndex === idx ? 'is-selected' : ''}" data-tc-row="${idx}">
                            <td><span class="tc-code-pill">${escapeHtml(fmtToolCode(tool, activeFlavor))}</span></td>
                            <td><code class="tc-id">${escapeHtml(tool.assembly_id)}</code></td>
                            <td>${escapeHtml(tool.name)}</td>
                            <td><span class="tc-cat-badge">${escapeHtml(catLabel)}</span></td>
                            <td class="tc-geom-cell">${escapeHtml(fmtToolGeometry(tool, activeFlavor))}</td>
                            <td>
                              <button type="button" class="tc-ref-badge ${isRef ? 'is-referenced' : 'is-unreferenced'}" data-tc-tool-act="toggle-ref" data-idx="${idx}" aria-pressed="${isRef ? 'true' : 'false'}"${roDisabled} title="${readOnly ? 'View-only access' : isRef ? 'Already Set on machine (auto-skipped in Tool Setup). Click to mark Needs Touch-Off.' : 'Needs Touch-Off (included in Tool Setup). Click to mark Already Set.'}">
                                ${isRef ? '&#10003; Already Set' : '&#9675; Needs Touch-Off'}
                              </button>
                            </td>
                            <td class="tc-row-actions">
                              <button type="button" class="ws-mini-btn" data-tc-tool-act="edit" data-idx="${idx}"${roDisabled}>Edit</button>
                              <button type="button" class="ws-mini-btn" data-tc-tool-act="dup" data-idx="${idx}"${roDisabled}>Dup</button>
                              <button type="button" class="ws-mini-btn is-danger" data-tc-tool-act="del" data-idx="${idx}"${roDisabled}>&times;</button>
                            </td>
                          </tr>
                        `;
                      })
                      .join('')
              }
            </tbody>
          </table>
        </div>

        ${!readOnly && editingIndex !== null && draftTool ? renderToolEditorForm(draftTool, activeFlavor) : ''}
      </div>
      <input type="file" accept=".json,application/json" data-el="tc-import-file" style="display:none;" />
    `;
  }

  function renderToolEditorForm(tool, flavor) {
    const lathe = isLatheFlavor(flavor);
    const categories = lathe ? LATHE_TOOL_TYPES : MILL_TOOL_CATEGORIES;
    const isNew = editingIndex === -1;
    const kindVal = lathe ? tool.type : tool.category;
    const isUDrill = kindVal === 'u_drill';
    const isTouchProbe = kindVal === 'touch_probe';

    return `
      <form class="tc-editor" data-el="tc-tool-form">
        <div class="tc-editor-head">
          <strong>${isNew ? 'Add New Tool' : `Edit Tool: ${escapeHtml(tool.assembly_id)}`}</strong>
          <button type="button" class="ws-act-btn" data-tc-action="cancel-edit" aria-label="Close editor">&times;</button>
        </div>

        ${
          formErrors.length > 0
            ? `<div class="tc-err-box">${formErrors.map((e) => `<div>&bull; ${escapeHtml(e)}</div>`).join('')}</div>`
            : ''
        }

        ${
          isUDrill
            ? `
              <div class="tc-udrill-preset-bar" style="margin:6px 0 10px;padding:8px 10px;border:1px solid var(--border,#334155);border-radius:6px;background:rgba(245,158,11,0.08);">
                <div style="font-size:11px;font-weight:600;margin-bottom:6px;display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;">
                  <span>Indexable U-Drill Metric Presets</span>
                  <span style="font-weight:400;opacity:0.85;">Flat 180° Nose &middot; 2 Carbide Inserts &middot; Through-Coolant (TSC)${lathe ? ' &middot; Eccentric Boring Ready' : ''}</span>
                </div>
                <div style="display:flex;gap:6px;flex-wrap:wrap;">
                  ${UDRILL_METRIC_PRESETS.map(
                    (p) =>
                      `<button type="button" class="ws-mini-btn" data-tc-udrill-preset="${escapeHtml(p.id)}" title="${escapeHtml(p.name)}">${escapeHtml(p.label)}</button>`
                  ).join('')}
                </div>
              </div>
            `
            : ''
        }

        <div class="tc-form-grid">
          <label class="tc-field">
            <span>Logical ID (<code>assembly_id</code>)</span>
            <input type="text" name="assembly_id" value="${escapeHtml(tool.assembly_id)}" required />
          </label>
          <label class="tc-field">
            <span>Display Name</span>
            <input type="text" name="name" value="${escapeHtml(tool.name)}" required />
          </label>
          <label class="tc-field">
            <span>${lathe ? 'Turret Tool Type' : 'Tool Category'}</span>
            <select name="${lathe ? 'type' : 'category'}">
              ${categories
                .map(
                  (c) =>
                    `<option value="${c.id}"${(lathe ? tool.type : tool.category) === c.id ? ' selected' : ''}>${escapeHtml(c.label)}</option>`
                )
                .join('')}
            </select>
          </label>

          ${
            isTouchProbe
              ? `
                <label class="tc-field">
                  <span>${lathe ? 'Turret Station (<code>Txx</code>)' : 'Magazine Pocket (<code>T</code>)'}</span>
                  <input type="number" name="tool_number" min="1" max="${lathe ? 99 : 999}" step="1" value="${tool.tool_number}" />
                </label>
                <label class="tc-field">
                  <span>${lathe ? 'Offset Register (<code>TxxYY</code>)' : 'Length Offset (<code>H</code>)'}</span>
                  <input type="number" name="length_offset_number" min="1" max="${lathe ? 99 : 999}" step="1" value="${tool.length_offset_number}" />
                </label>
                ${
                  lathe
                    ? ''
                    : `
                      <label class="tc-field">
                        <span>Diameter Offset (<code>D</code>)</span>
                        <input type="number" name="diameter_offset_number" min="1" max="999" step="1" value="${tool.diameter_offset_number ?? tool.tool_number}" />
                      </label>
                    `
                }
                <label class="tc-field">
                  <span>Ruby Ball Ø (<code>stylus_dia</code>, mm)</span>
                  <input type="number" name="stylus_dia" min="0.5" step="0.5" value="${tool.stylus_dia ?? tool.diameter_mm ?? 6}" />
                </label>
                <label class="tc-field">
                  <span>Stylus Length / Reach (<code>stylus_len</code>, mm)</span>
                  <input type="number" name="stylus_len" min="5" step="1" value="${tool.stylus_len ?? tool.reach_mm ?? tool.max_reach_mm ?? 50}" />
                </label>
                <label class="tc-field">
                  <span>Probe Protocol (<code>probe_protocol</code>)</span>
                  <select name="probe_protocol">
                    ${PROBE_PROTOCOLS.map(
                      (p) => `<option value="${p.id}"${(tool.probe_protocol || 'auto') === p.id ? ' selected' : ''}>${escapeHtml(p.label)}</option>`
                    ).join('')}
                  </select>
                </label>
                <label class="tc-field">
                  <span>Approach Feed (<code>approach_feed</code>, mm/min)</span>
                  <input type="number" name="approach_feed" min="50" step="50" value="${tool.approach_feed ?? 1500}" />
                </label>
                <label class="tc-field">
                  <span>Measure Feed (<code>measure_feed</code>, mm/min)</span>
                  <input type="number" name="measure_feed" min="10" step="10" value="${tool.measure_feed ?? 150}" />
                </label>
                <label class="tc-field">
                  <span>Max Overtravel (<code>overtravel</code>, mm)</span>
                  <input type="number" name="overtravel" min="0.5" step="0.5" value="${tool.overtravel ?? 3}" />
                </label>
                ${
                  lathe
                    ? ''
                    : `
                      <label class="tc-field">
                        <span>Probe Body / Holder Dia (mm)</span>
                        <input type="number" name="holder_diameter_mm" min="10" step="1" value="${tool.holder_diameter_mm ?? 52}" />
                      </label>
                    `
                }
              `
              : lathe
              ? `
                <label class="tc-field">
                  <span>Turret Station (<code>Txx</code>)</span>
                  <input type="number" name="tool_number" min="1" max="99" step="1" value="${tool.tool_number}" />
                </label>
                <label class="tc-field">
                  <span>Offset Register (<code>TxxYY</code>)</span>
                  <input type="number" name="length_offset_number" min="1" max="99" step="1" value="${tool.length_offset_number}" />
                </label>
                <label class="tc-field">
                  <span>Hand</span>
                  <select name="hand">
                    <option value="right"${tool.hand === 'right' ? ' selected' : ''}>Right-Hand (RH)</option>
                    <option value="left"${tool.hand === 'left' ? ' selected' : ''}>Left-Hand (LH)</option>
                    <option value="neutral"${tool.hand === 'neutral' ? ' selected' : ''}>Neutral (N)</option>
                  </select>
                </label>
                <label class="tc-field">
                  <span>Insert Mounting</span>
                  <select name="mounting">
                    <option value="inverted"${tool.mounting !== 'upright' ? ' selected' : ''}>Inverted (Rake Down · M03 Rear)</option>
                    <option value="upright"${tool.mounting === 'upright' ? ' selected' : ''}>Upright (Rake Up · M04 Rear)</option>
                  </select>
                </label>
                <label class="tc-field">
                  <span>ISO Tip Direction (1–8)</span>
                  <input type="number" name="tip_direction" min="1" max="8" step="1" value="${tool.tip_direction}" />
                </label>
                <label class="tc-field">
                  <span>Nose Radius (mm)</span>
                  <input type="number" name="nose_rad_mm" min="0" step="0.05" value="${tool.nose_rad_mm ?? 0.4}" />
                </label>
                <label class="tc-field">
                  <span>Min Bore Dia (mm, internal)</span>
                  <input type="number" name="min_bore_mm" min="0" step="0.5" value="${tool.min_bore_mm ?? ''}" placeholder="optional" />
                </label>
                <label class="tc-field">
                  <span>Max Reach (mm)</span>
                  <input type="number" name="max_reach_mm" min="0" step="1" value="${tool.max_reach_mm ?? ''}" placeholder="optional" />
                </label>
                <label class="tc-field">
                  <span>Blade Width (mm, groove/part)</span>
                  <input type="number" name="width_mm" min="0" step="0.1" value="${tool.width_mm ?? ''}" placeholder="optional" />
                </label>
                <label class="tc-field">
                  <span>Max Radial / Drill Depth (mm)</span>
                  <input type="number" name="max_depth_mm" min="0" step="0.5" value="${tool.max_depth_mm ?? ''}" placeholder="optional" />
                </label>
                <label class="tc-field">
                  <span>Drill / Pilot Diameter (mm)</span>
                  <input type="number" name="diameter_mm" min="0" step="0.05" value="${tool.diameter_mm ?? ''}" placeholder="optional" />
                </label>
                <label class="tc-field">
                  <span>Included Angle (°)</span>
                  <input type="number" name="angle_deg" min="10" max="180" step="1" value="${tool.angle_deg ?? ''}" placeholder="60 (center) / 118 (drill) / 180 (U-drill)" />
                </label>
                <label class="tc-field">
                  <span>Center Drill Body Ø (mm)</span>
                  <input type="number" name="body_dia_mm" min="0" step="0.5" value="${tool.body_dia_mm ?? ''}" placeholder="e.g. 8" />
                </label>
                <label class="tc-field">
                  <span>Pilot Length (mm)</span>
                  <input type="number" name="pilot_len_mm" min="0" step="0.1" value="${tool.pilot_len_mm ?? ''}" placeholder="e.g. 3.15" />
                </label>
                <label class="tc-field">
                  <span>Thread / Tap Pitch (mm)</span>
                  <input type="number" name="pitch_mm" min="0" step="0.05" value="${tool.pitch_mm ?? ''}" placeholder="optional" />
                </label>
                <label class="tc-check-label" style="grid-column:1/-1;margin-top:2px;">
                  <input type="checkbox" name="nose_comp"${tool.nose_comp ? ' checked' : ''} />
                  <span>Enable Tool Nose Radius Compensation (G41/G42)</span>
                </label>
              `
              : `
                <label class="tc-field">
                  <span>Magazine Pocket (<code>T</code>)</span>
                  <input type="number" name="tool_number" min="1" max="999" step="1" value="${tool.tool_number}" />
                </label>
                <label class="tc-field">
                  <span>Length Offset (<code>H</code>)</span>
                  <input type="number" name="length_offset_number" min="1" max="999" step="1" value="${tool.length_offset_number}" />
                </label>
                <label class="tc-field">
                  <span>Diameter Offset (<code>D</code>)</span>
                  <input type="number" name="diameter_offset_number" min="1" max="999" step="1" value="${tool.diameter_offset_number}" />
                </label>
                <label class="tc-field">
                  <span>Diameter (mm)</span>
                  <input type="number" name="diameter_mm" min="0.1" step="0.1" value="${tool.diameter_mm}" />
                </label>
                <label class="tc-field">
                  <span>Flutes</span>
                  <input type="number" name="flutes" min="1" max="24" step="1" value="${tool.flutes}" />
                </label>
                <label class="tc-field">
                  <span>Flute Length (mm)</span>
                  <input type="number" name="flute_length_mm" min="1" step="0.5" value="${tool.flute_length_mm}" />
                </label>
                <label class="tc-field">
                  <span>Usable Reach (mm)</span>
                  <input type="number" name="reach_mm" min="1" step="0.5" value="${tool.reach_mm}" />
                </label>
                <label class="tc-field">
                  <span>Shank Dia (mm)</span>
                  <input type="number" name="shank_diameter_mm" min="1" step="0.5" value="${tool.shank_diameter_mm}" />
                </label>
                <label class="tc-field">
                  <span>Holder Dia (mm)</span>
                  <input type="number" name="holder_diameter_mm" min="1" step="1" value="${tool.holder_diameter_mm}" />
                </label>
                <label class="tc-field">
                  <span>Tool Material</span>
                  <select name="tool_material">
                    ${TOOL_MATERIALS.map(
                      (m) => `<option value="${m.id}"${tool.tool_material === m.id ? ' selected' : ''}>${escapeHtml(m.label)}</option>`
                    ).join('')}
                  </select>
                </label>
                <label class="tc-field">
                  <span>Included Angle (°)</span>
                  <input type="number" name="angle_deg" min="10" max="180" step="1" value="${tool.angle_deg ?? ''}" placeholder="60 / 90 / 118 / 180" />
                </label>
                <label class="tc-field">
                  <span>Tap Pitch (mm, taps only)</span>
                  <input type="number" name="pitch_mm" min="0" step="0.05" value="${tool.pitch_mm ?? ''}" placeholder="e.g. 1.25" />
                </label>
              `
          }
          <label class="tc-check-label tc-ref-field" style="grid-column:1/-1;margin-top:4px;">
            <input type="checkbox" name="referenced"${tool.referenced ? ' checked' : ''} />
            <span><strong>Offset Status: Already Set</strong> &mdash; permanently loaded in ${lathe ? 'turret' : 'magazine'} (auto-skip in Tool Setup program)</span>
          </label>
        </div>

        <div class="tc-editor-foot">
          <button type="button" class="btn" data-tc-action="cancel-edit">Cancel</button>
          <button type="submit" class="btn btn-primary">${isNew ? 'Add to Tool Crib' : 'Save Tool'}</button>
        </div>
      </form>
    `;
  }

  function renderSetupTab() {
    const presets = workspace.getSetupPresets();
    const matFam = MATERIAL_PRESETS.find((m) => m.family === presets.material.family) || MATERIAL_PRESETS[0];
    const readOnly = isReadOnly();
    const roDisabled = readOnly ? ' disabled' : '';

    return `
      <form class="tc-setup-form" data-el="tc-setup-form">
        <div class="tc-section-card">
          <div class="tc-section-head">Workpiece Material Preset</div>
          <div class="tc-form-grid tc-grid-3">
            <label class="tc-field">
              <span>Material Family</span>
              <select name="mat_family" data-el="setup-mat-family"${roDisabled}>
                ${MATERIAL_PRESETS.map(
                  (m) => `<option value="${m.family}"${m.family === presets.material.family ? ' selected' : ''}>${escapeHtml(m.label)}</option>`
                ).join('')}
              </select>
            </label>
            <label class="tc-field">
              <span>Alloy Grade</span>
              <select name="mat_grade" data-el="setup-mat-grade"${roDisabled}>
                ${matFam.grades
                  .map(
                    (g) => `<option value="${escapeHtml(g.id)}"${g.id === presets.material.grade ? ' selected' : ''}>${escapeHtml(g.label)}</option>`
                  )
                  .join('')}
              </select>
            </label>
            <label class="tc-field">
              <span>Custom Grade Override (optional)</span>
              <input type="text" name="mat_custom" value="${escapeHtml(presets.material.customGrade || '')}" placeholder="e.g. 6082-T6 or S45C"${roDisabled} />
            </label>
          </div>
        </div>

        <div class="tc-section-card">
          <div class="tc-section-head">Stock Sizing Strategy</div>
          <div class="tc-radio-row">
            <label class="tc-check-label">
              <input type="radio" name="stock_mode" value="auto"${presets.stock.mode !== 'explicit' ? ' checked' : ''}${roDisabled} />
              <span><strong>Auto</strong> &mdash; Size stock from STEP bounding geometry + allowance</span>
            </label>
            <label class="tc-check-label">
              <input type="radio" name="stock_mode" value="explicit"${presets.stock.mode === 'explicit' ? ' checked' : ''}${roDisabled} />
              <span><strong>Explicit Override</strong> &mdash; Use exact bar / block dimensions below</span>
            </label>
          </div>

          <div class="tc-form-grid tc-grid-4" style="margin-top:8px;">
            <label class="tc-field">
              <span>Auto Stock Allowance (mm)</span>
              <input type="number" name="stock_allowance" min="0" step="0.5" value="${presets.stock.autoAllowanceMm}"${roDisabled} />
            </label>
            <label class="tc-field">
              <span>Mill Block X (mm)</span>
              <input type="number" name="block_x" min="5" step="1" value="${presets.stock.millBlock.x_mm}"${roDisabled} />
            </label>
            <label class="tc-field">
              <span>Mill Block Y (mm)</span>
              <input type="number" name="block_y" min="5" step="1" value="${presets.stock.millBlock.y_mm}"${roDisabled} />
            </label>
            <label class="tc-field">
              <span>Mill Block Z (mm)</span>
              <input type="number" name="block_z" min="2" step="1" value="${presets.stock.millBlock.z_mm}"${roDisabled} />
            </label>
            <label class="tc-field">
              <span>Lathe Bar Ø (mm)</span>
              <input type="number" name="bar_dia" min="4" step="1" value="${presets.stock.latheBar.dia_mm}"${roDisabled} />
            </label>
            <label class="tc-field">
              <span>Lathe Bar Length (mm)</span>
              <input type="number" name="bar_len" min="10" step="1" value="${presets.stock.latheBar.length_mm}"${roDisabled} />
            </label>
            <label class="tc-field">
              <span>Lathe Stickout (mm)</span>
              <input type="number" name="bar_stickout" min="10" step="1" value="${presets.stock.latheBar.stickout_mm}"${roDisabled} />
            </label>
          </div>
        </div>

        <div class="tc-two-col">
          <div class="tc-section-card">
            <div class="tc-section-head">Milling Workholding Preset</div>
            <div class="tc-form-grid">
              <label class="tc-field" style="grid-column:1/-1;">
                <span>Fixture Style</span>
                <select name="wh_mill_type"${roDisabled}>
                  ${MILL_WORKHOLDING_TYPES.map(
                    (w) => `<option value="${w.id}"${w.id === presets.workholding.mill.type ? ' selected' : ''}>${escapeHtml(w.label)}</option>`
                  ).join('')}
                </select>
              </label>
              <label class="tc-field">
                <span>Parallels Height (mm)</span>
                <input type="number" name="wh_parallels" min="0" step="1" value="${presets.workholding.mill.parallels_height_mm}"${roDisabled} />
              </label>
              <label class="tc-field">
                <span>Jaw Grip Height (mm)</span>
                <input type="number" name="wh_jaw_grip" min="1" step="0.5" value="${presets.workholding.mill.jaw_grip_height_mm}"${roDisabled} />
              </label>
              <label class="tc-field">
                <span>Jaw Width (mm)</span>
                <input type="number" name="wh_jaw_width" min="20" step="5" value="${presets.workholding.mill.jaw_width_mm}"${roDisabled} />
              </label>
              <label class="tc-field">
                <span>Clamp Z Clearance (mm)</span>
                <input type="number" name="wh_clamp_z" min="0" step="1" value="${presets.workholding.mill.clamp_clearance_z_mm}"${roDisabled} />
              </label>
            </div>
          </div>

          <div class="tc-section-card">
            <div class="tc-section-head">Lathe Machine Layout, Chuck &amp; Tailstock Preset</div>
            <div class="tc-form-grid">
              <label class="tc-field">
                <span>Turret Position</span>
                <select name="wh_lathe_turret"${roDisabled}>
                  <option value="rear_slant"${presets.workholding.lathe.turret_position !== 'front_flat' ? ' selected' : ''}>Rear Slant-Bed Turret</option>
                  <option value="front_flat"${presets.workholding.lathe.turret_position === 'front_flat' ? ' selected' : ''}>Front Flat-Bed Toolpost</option>
                </select>
              </label>
              <label class="tc-field">
                <span>Default Tool Mounting</span>
                <select name="wh_lathe_mounting"${roDisabled}>
                  <option value="inverted"${presets.workholding.lathe.tool_mounting !== 'upright' ? ' selected' : ''}>Inverted (Rake Down · M03 Rear)</option>
                  <option value="upright"${presets.workholding.lathe.tool_mounting === 'upright' ? ' selected' : ''}>Upright (Rake Up · M04 Rear)</option>
                </select>
              </label>
              <label class="tc-field" style="grid-column:1/-1;">
                <span>Chuck / Jaw Style</span>
                <select name="wh_lathe_chuck"${roDisabled}>
                  ${LATHE_CHUCK_TYPES.map(
                    (w) => `<option value="${w.id}"${w.id === presets.workholding.lathe.chuck_type ? ' selected' : ''}>${escapeHtml(w.label)}</option>`
                  ).join('')}
                </select>
              </label>
              <label class="tc-field">
                <span>Min Chuck Grip (mm)</span>
                <input type="number" name="wh_lathe_grip" min="5" step="1" value="${presets.workholding.lathe.min_grip_mm}"${roDisabled} />
              </label>
              <label class="tc-field">
                <span>Jaw Face Clearance (mm)</span>
                <input type="number" name="wh_lathe_clear" min="0" step="0.5" value="${presets.workholding.lathe.jaw_face_clearance_mm}"${roDisabled} />
              </label>
              <label class="tc-field">
                <span>Min Grip Dia (mm)</span>
                <input type="number" name="wh_lathe_min_dia" min="2" step="1" value="${presets.workholding.lathe.min_dia_mm}"${roDisabled} />
              </label>
              <label class="tc-field">
                <span>Max Grip Dia (mm)</span>
                <input type="number" name="wh_lathe_max_dia" min="10" step="5" value="${presets.workholding.lathe.max_dia_mm}"${roDisabled} />
              </label>
              <label class="tc-check-label" style="grid-column:1/-1;">
                <input type="checkbox" name="wh_lathe_tailstock"${presets.workholding.lathe.tailstock_enabled ? ' checked' : ''}${roDisabled} />
                <span>Enable Live-Center Tailstock Support (when L/D &ge; threshold)</span>
              </label>
              <label class="tc-field">
                <span>Tailstock L/D Threshold</span>
                <input type="number" name="wh_lathe_ld" min="1.5" step="0.5" value="${presets.workholding.lathe.tailstock_min_ld_ratio}"${roDisabled} />
              </label>
            </div>
          </div>
        </div>

        <div class="tc-section-card" data-el="setup-datum-pickup-card">
          <div class="tc-section-head">Datum Pickup Default (When No Touch Probe Is Declared)</div>
          <p class="tc-hint" style="margin:0 0 8px;">When a ClearNC program declares a <code>touch_probe</code> tool, ClearNC automatically uses it for <code>locate_datum</code> / <code>datum_pickup</code>. Otherwise, choose the shop default when the program does not explicitly specify <code>safety { datum_pickup: ... }</code> or <code>method: ...</code>:</p>
          <div class="tc-form-grid">
            <label class="tc-field" style="grid-column:1/-1;">
              <span>Default Multi-Setup Datum Pickup Mode</span>
              <select name="datum_pickup_fallback" data-el="setup-datum-pickup-fallback"${roDisabled}>
                <option value="auto"${presets.datumPickupFallback !== 'manual' ? ' selected' : ''}>Auto (Guided Macro when no probe declared)</option>
                <option value="manual"${presets.datumPickupFallback === 'manual' ? ' selected' : ''}>Manual M00 Checklist (operator edge-finder / indicator)</option>
              </select>
            </label>
          </div>
        </div>

        <div class="tc-setup-foot">
          <button type="button" class="btn" data-tc-action="reset-setup"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>Reset Defaults</button>
          <button type="submit" class="btn btn-primary"${roDisabled}${readOnly ? ' title="View-only access"' : ''}>Save Setup Presets</button>
        </div>
      </form>
    `;
  }

  function renderProviderTab() {
    const status = providerClient.getStatusSummary();
    const cfg = workspace.getStepProviderConfig();

    const statusVer = status.version || (status.channel === 'latest' ? 'latest' : '');
    return `
      <div class="tc-provider-pane">
        <div class="tc-provider-status${status.configured ? ' is-ready' : ''}">
          <div>
            <div class="tc-provider-status-title">
              <span class="tc-dot${status.configured ? ' is-ok' : ''}"></span>
              <strong>${escapeHtml(status.label)}</strong>
              ${statusVer ? `<span class="tc-ver-badge" data-el="prov-ver-badge">${escapeHtml(statusVer)}</span>` : ''}
              ${status.channel === 'latest' ? '<span class="tc-cat-badge">Auto-Update</span>' : ''}
              ${status.source === 'embedder' ? '<span class="tc-cat-badge">Embedder API</span>' : ''}
            </div>
            <div class="tc-provider-status-sub" data-el="prov-status-sub">${escapeHtml(status.detail)}</div>
            ${
              status.isDesign2Cnc
                ? `<div class="tc-powered-inline">Powered by <a href="${DESIGN2CNC_REPO_URL}" target="_blank" rel="noopener noreferrer">Design2CNC</a>${status.version ? ` <code>${escapeHtml(status.version)}</code>` : ''} &middot; <a href="${DESIGN2CNC_SITE_URL}" target="_blank" rel="noopener noreferrer">design2order.in</a></div>`
                : ''
            }
          </div>
          <div style="display:flex;gap:6px;flex-wrap:wrap;">
            ${
              status.configured
                ? `<button type="button" class="btn" data-prov-action="verify"${verifyingProvider ? ' disabled' : ''}>${verifyingProvider ? 'Verifying...' : 'Verify Provider'}</button>`
                : ''
            }
            ${
              status.configured && status.source === 'user'
                ? `<button type="button" class="btn btn-danger-outline" data-prov-action="clear">Disconnect</button>`
                : ''
            }
          </div>
        </div>

        ${
          providerVerifyMsg
            ? `<div class="tc-verify-msg is-${providerVerifyMsg.kind}">${escapeHtml(providerVerifyMsg.text)}</div>`
            : ''
        }

        <div class="tc-section-card">
          <div class="tc-section-head">Option 1 &mdash; Design2CNC (Official Open-Source STEP &rarr; ClearNC Engine) or Custom HTTPS URL</div>
          <p class="tc-hint">Powered by <a href="${DESIGN2CNC_REPO_URL}" target="_blank" rel="noopener noreferrer"><strong>Design2CNC</strong></a> (MIT open-source by <a href="${DESIGN2CNC_SITE_URL}" target="_blank" rel="noopener noreferrer"><strong>design2order.in</strong></a>) — automatically tracks the latest Design2CNC release, or point Studio to any CORS-enabled HTTPS <code>.wasm</code> module implementing ClearNC&rsquo;s zero-import C-ABI. Strictly lazy-loaded on first STEP import.</p>
          <div class="tc-inline-row">
            <input type="url" class="tc-input" data-el="prov-url-input" value="${escapeHtml(cfg.url || (status.mode === 'url' ? status.detail : '') || '')}" placeholder="${DEFAULT_STEP_PROVIDER_URL}" />
            <button type="button" class="btn btn-primary" data-prov-action="save-url">Save URL</button>
            <button type="button" class="btn" data-prov-action="save-verify-url"${verifyingProvider ? ' disabled' : ''}>Save &amp; Verify</button>
            <button type="button" class="btn" data-prov-action="use-design2cnc">Use Design2CNC Default</button>
          </div>
        </div>

        <div class="tc-section-card">
          <div class="tc-section-head">Option 2 &mdash; Load Local <code>design2cnc.wasm</code> Binary from Disk (100% Local)</div>
          <p class="tc-hint">Select a local <code>design2cnc.wasm</code> (or custom STEP-to-ClearNC <code>.wasm</code>) module directly from your machine. It executes strictly inside an isolated browser Web Worker and is never uploaded to any server.</p>
          <div class="tc-inline-row" style="justify-content:space-between;flex-wrap:wrap;">
            <label class="tc-check-label">
              <input type="checkbox" data-el="prov-cache-local"${cfg.cacheLocalWasm !== false ? ' checked' : ''} />
              <span>Cache binary locally in browser IndexedDB (instant reuse across reloads)</span>
            </label>
            <button type="button" class="btn" data-prov-action="pick-wasm">Select Local .wasm File…</button>
          </div>
          <input type="file" accept=".wasm,application/wasm" data-el="prov-wasm-file" style="display:none;" />
        </div>

        <div class="tc-section-card">
          <div class="tc-section-head">Option 3 &mdash; Built-in Mock / Test Provider (Offline Demo)</div>
          <p class="tc-hint">Test the full STEP import workflow, Tool Crib mapping, and ClearNC safety verification without an external STEP engine. Emits a valid synthetic 3-axis mill or lathe <code>.cnc</code> program.</p>
          <div class="tc-inline-row">
            <button type="button" class="btn${cfg.mode === 'mock' ? ' btn-primary' : ''}" data-prov-action="toggle-mock">
              ${cfg.mode === 'mock' ? '✓ Mock Provider Active (Click to Disable)' : 'Enable Built-in Mock Provider'}
            </button>
          </div>
        </div>
      </div>
    `;
  }

  function renderFooterHtml() {
    const st = getCompanyStatus();
    if (!st.isCompanyMode) {
      return `
        <span class="tc-foot-note" data-el="tc-foot-note">&#128274; Stored locally in your browser (IndexedDB / localStorage)</span>
        <button type="button" class="btn btn-primary" data-modal-close>Done</button>
      `;
    }
    const teamLabel = escapeHtml(st.teamName || 'Team');
    if (st.readOnly) {
      const bySuffix = st.synced && st.updatedByName ? ` &middot; Updated by ${escapeHtml(st.updatedByName)}` : '';
      return `
        <span class="tc-foot-note" data-el="tc-foot-note">&#128065; Shared by ${teamLabel} &middot; View-only${bySuffix}</span>
        <button type="button" class="btn btn-primary" data-modal-close>Done</button>
      `;
    }
    if (!st.synced) {
      return `
        <span class="tc-foot-note" data-el="tc-foot-note">&#9729; Not yet synced to ${teamLabel}</span>
        <button type="button" class="btn" data-tc-action="sync-company"${syncingCompany ? ' disabled' : ''}>${syncingCompany ? 'Syncing…' : `Sync to ${teamLabel}`}</button>
        <button type="button" class="btn btn-primary" data-modal-close>Done</button>
      `;
    }
    const bySuffix = st.updatedByName ? ` &middot; Updated by ${escapeHtml(st.updatedByName)}` : '';
    return `
      <span class="tc-foot-note" data-el="tc-foot-note">&#9729; Shared with ${teamLabel} &middot; Synced live${bySuffix}</span>
      <button type="button" class="btn btn-primary" data-modal-close>Done</button>
    `;
  }

  function render() {
    backdrop.innerHTML = `
      <div class="studio-modal tc-modal">
        <div class="studio-modal-head">
          <div class="tc-modal-title-group">
            <span>Tools, Workholding &amp; STEP Provider</span>
            <div class="tc-main-tabs" role="tablist">
              <button type="button" class="tc-main-tab${activeTab === 'crib' ? ' is-active' : ''}" data-main-tab="crib">Tool Crib</button>
              <button type="button" class="tc-main-tab${activeTab === 'setup' ? ' is-active' : ''}" data-main-tab="setup">Material &amp; Workholding</button>
              <button type="button" class="tc-main-tab${activeTab === 'provider' ? ' is-active' : ''}" data-main-tab="provider">STEP Provider</button>
            </div>
          </div>
          <button type="button" class="ws-act-btn" data-modal-close aria-label="Close">&times;</button>
        </div>

        <div class="studio-modal-body tc-modal-body">
          ${activeTab === 'crib' ? renderToolCribTab() : activeTab === 'setup' ? renderSetupTab() : renderProviderTab()}
        </div>

        <div class="studio-modal-foot">
          ${renderFooterHtml()}
        </div>
      </div>
    `;
    bindEvents();
  }

  function bindEvents() {
    backdrop.querySelectorAll('[data-modal-close]').forEach((btn) => {
      btn.addEventListener('click', close);
    });

    backdrop.querySelectorAll('[data-main-tab]').forEach((btn) => {
      btn.addEventListener('click', () => {
        activeTab = btn.dataset.mainTab;
        providerVerifyMsg = null;
        render();
      });
    });

    const syncCompanyBtn = backdrop.querySelector('[data-tc-action="sync-company"]');
    syncCompanyBtn?.addEventListener('click', async () => {
      if (isReadOnly() || syncingCompany) return;
      if (typeof workspace?.syncCurrentToCompany !== 'function') return;
      syncingCompany = true;
      render();
      try {
        const res = await workspace.syncCurrentToCompany();
        if (res?.ok) {
          const st = getCompanyStatus();
          notifyChange('tool_crib');
          onToast?.(`Synced Tools & Setup to ${st.teamName || 'Team'}`);
        }
      } catch (err) {
        onToast?.(err?.message || 'Could not sync Tools & Setup to company');
      } finally {
        syncingCompany = false;
        if (backdrop.isConnected) render();
      }
    });

    if (activeTab === 'crib') bindToolCribEvents();
    if (activeTab === 'setup') bindSetupEvents();
    if (activeTab === 'provider') bindProviderEvents();
  }

  function bindToolCribEvents() {
    backdrop.querySelectorAll('[data-tc-flavor]').forEach((btn) => {
      btn.addEventListener('click', () => {
        activeFlavor = btn.dataset.tcFlavor;
        viewerSelectedCribId = null;
        searchQuery = '';
        categoryFilter = 'all';
        editingIndex = null;
        draftTool = null;
        formErrors = [];
        render();
      });
    });

    const cribSelect = backdrop.querySelector('[data-el="tc-crib-select"]');
    cribSelect?.addEventListener('change', async () => {
      if (isReadOnly()) {
        viewerSelectedCribId = cribSelect.value;
        render();
        return;
      }
      await workspace.setActiveToolCribId(activeFlavor, cribSelect.value);
      editingIndex = null;
      draftTool = null;
      notifyChange('tool_crib');
      render();
    });

    const searchInput = backdrop.querySelector('[data-el="tc-search"]');
    searchInput?.addEventListener('input', () => {
      searchQuery = searchInput.value;
      const caret = searchInput.selectionStart;
      render();
      const nextInp = backdrop.querySelector('[data-el="tc-search"]');
      if (nextInp) {
        nextInp.focus();
        nextInp.setSelectionRange(caret, caret);
      }
    });

    const catSelect = backdrop.querySelector('[data-el="tc-cat-filter"]');
    catSelect?.addEventListener('change', () => {
      categoryFilter = catSelect.value;
      render();
    });

    const applyOffsetsCb = backdrop.querySelector('[data-el="tc-apply-offsets"]');
    applyOffsetsCb?.addEventListener('change', async () => {
      if (isReadOnly()) return;
      const crib = getActiveCrib();
      if (!crib) return;
      crib.applyOffsetsToCompile = applyOffsetsCb.checked;
      await workspace.saveToolCrib(crib);
      notifyChange('tool_offsets');
      onToast?.(
        crib.applyOffsetsToCompile
          ? 'Tool Crib T/H/D offsets enabled for ClearNC compilation'
          : 'Tool Crib T/H/D offsets paused'
      );
      render();
    });

    const importFileInput = backdrop.querySelector('[data-el="tc-import-file"]');
    importFileInput?.addEventListener('change', async () => {
      if (isReadOnly()) return;
      const file = importFileInput.files?.[0];
      if (!file) return;
      try {
        const text = await file.text();
        const imported = importToolCribJson(text, activeFlavor);
        await workspace.saveToolCrib(imported);
        await workspace.setActiveToolCribId(imported.flavor, imported.id);
        activeFlavor = imported.flavor;
        editingIndex = null;
        draftTool = null;
        notifyChange('tool_crib');
        onToast?.(`Imported Tool Crib "${imported.name}" (${imported.tools.length} tools)`);
        render();
      } catch (err) {
        onToast?.(`Import failed: ${err?.message || 'Invalid JSON'}`);
      }
    });

    backdrop.querySelectorAll('[data-tc-action]').forEach((btn) => {
      btn.addEventListener('click', async () => {
        const act = btn.dataset.tcAction;
        if (act === 'sync-company') return; // handled in bindEvents()
        const crib = getActiveCrib();
        if (act === 'export-json' && crib) {
          const json = exportToolCribJson(crib);
          const slug = crib.name.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '') || 'tool-crib';
          downloadTextFile(`${slug}.json`, json, 'application/json;charset=utf-8');
          onToast?.(`Exported ${slug}.json (${crib.tools.length} tools)`);
          return;
        }
        if (isReadOnly()) return;
        if (act === 'new-crib') {
          const created = await workspace.saveToolCrib({
            name: `Custom ${FLAVOR_TABS.find((f) => f.id === activeFlavor)?.label || activeFlavor} Crib`,
            flavor: activeFlavor,
            builtinStarter: false,
            applyOffsetsToCompile: true,
            tools: [],
          });
          await workspace.setActiveToolCribId(activeFlavor, created.id);
          editingIndex = -1;
          draftTool = makeBlankTool(activeFlavor, created);
          formErrors = [];
          notifyChange('tool_crib');
          render();
        } else if (act === 'dup-crib' && crib) {
          const dup = await workspace.saveToolCrib({
            ...crib,
            id: undefined,
            name: `${crib.name} (Copy)`,
            builtinStarter: false,
          });
          await workspace.setActiveToolCribId(activeFlavor, dup.id);
          notifyChange('tool_crib');
          onToast?.(`Duplicated "${dup.name}"`);
          render();
        } else if (act === 'reset-starter') {
          await workspace.resetStarterToolCrib(activeFlavor);
          editingIndex = null;
          draftTool = null;
          notifyChange('tool_crib');
          onToast?.('Restored metric starter toolkit');
          render();
        } else if (act === 'load-m80-crib') {
          const loaded = await workspace.loadShopPresetCrib('crib_shop_m80_mill_3axis');
          if (loaded) {
            editingIndex = null;
            draftTool = null;
            notifyChange('tool_crib');
            onToast?.(`Loaded "${loaded.name}" (${loaded.tools.length} physical shop tools)`);
            render();
          }
        } else if (act === 'del-crib' && crib) {
          const ok = await workspace.deleteToolCrib(crib.id);
          if (ok) {
            editingIndex = null;
            draftTool = null;
            notifyChange('tool_crib');
            onToast?.(`Deleted Tool Crib "${crib.name}"`);
            render();
          }
        } else if (act === 'add-tool' && crib) {
          editingIndex = -1;
          draftTool = makeBlankTool(activeFlavor, crib);
          formErrors = [];
          render();
        } else if (act === 'cancel-edit') {
          editingIndex = null;
          draftTool = null;
          formErrors = [];
          render();
        } else if (act === 'import-json') {
          importFileInput.value = '';
          importFileInput.click();
        }
      });
    });

    backdrop.querySelectorAll('[data-tc-tool-act]').forEach((btn) => {
      btn.addEventListener('click', async (e) => {
        e.stopPropagation();
        if (isReadOnly()) return;
        const act = btn.dataset.tcToolAct;
        const idx = Number(btn.dataset.idx);
        const crib = getActiveCrib();
        if (!crib || !crib.tools[idx]) return;

        if (act === 'toggle-ref') {
          const target = crib.tools[idx];
          target.referenced = !Boolean(target.referenced);
          if (editingIndex === idx && draftTool) {
            draftTool.referenced = target.referenced;
          }
          await workspace.saveToolCrib(crib);
          notifyChange('tool_crib');
          onToast?.(
            target.referenced
              ? `${target.assembly_id} marked Already Set (auto-skipped in Tool Setup)`
              : `${target.assembly_id} marked Needs Touch-Off (included in Tool Setup)`
          );
          render();
        } else if (act === 'edit') {
          editingIndex = idx;
          draftTool = { ...crib.tools[idx] };
          formErrors = [];
          render();
        } else if (act === 'dup') {
          const src = crib.tools[idx];
          const nextNum = crib.tools.reduce((m, t) => Math.max(m, Number(t.tool_number ?? t.pocket ?? 0)), 0) + 1;
          const copy = sanitizeTool(
            {
              ...src,
              assembly_id: `${src.assembly_id}_2`,
              name: `${src.name} (Copy)`,
              pocket: nextNum,
              tool_number: nextNum,
              length_offset_number: nextNum,
              diameter_offset_number: nextNum,
            },
            activeFlavor,
            nextNum
          );
          crib.tools.splice(idx + 1, 0, copy);
          await workspace.saveToolCrib(crib);
          notifyChange('tool_crib');
          onToast?.(`Duplicated ${src.assembly_id}`);
          render();
        } else if (act === 'del') {
          const removed = crib.tools.splice(idx, 1)[0];
          if (editingIndex === idx) {
            editingIndex = null;
            draftTool = null;
          } else if (editingIndex !== null && editingIndex > idx) {
            editingIndex--;
          }
          await workspace.saveToolCrib(crib);
          notifyChange('tool_crib');
          onToast?.(`Removed ${removed.assembly_id}`);
          render();
        }
      });
    });

    const form = backdrop.querySelector('[data-el="tc-tool-form"]');
    const typeSelect = form?.querySelector('select[name="type"], select[name="category"]');
    typeSelect?.addEventListener('change', () => {
      if (!draftTool) return;
      const nextKind = typeSelect.value;
      const lathe = isLatheFlavor(activeFlavor);
      const slot = Number(form.querySelector('input[name="tool_number"]')?.value || draftTool.tool_number || 1);
      if (nextKind === 'u_drill') {
        const presetTool = createUDrillFromPreset('udrill_20_3d', activeFlavor, slot);
        draftTool = {
          ...presetTool,
          referenced: Boolean(form.querySelector('input[name="referenced"]')?.checked),
        };
      } else if (nextKind === 'touch_probe') {
        draftTool = sanitizeTool(
          {
            ...draftTool,
            ...(lathe ? { type: 'touch_probe' } : { category: 'touch_probe' }),
            assembly_id: draftTool.assembly_id && !/^[TL]-?\d+$/i.test(draftTool.assembly_id) ? draftTool.assembly_id : `PROBE-${slot}`,
            name: draftTool.name && /probe/i.test(draftTool.name) ? draftTool.name : '3D Spindle Touch Probe (Ø6 Ruby)',
            tool_number: slot,
            pocket: slot,
            length_offset_number: slot,
            diameter_offset_number: slot,
            stylus_dia: draftTool.stylus_dia ?? 6,
            stylus_len: draftTool.stylus_len ?? 50,
            probe_protocol: draftTool.probe_protocol || 'auto',
            approach_feed: draftTool.approach_feed ?? 1500,
            measure_feed: draftTool.measure_feed ?? 150,
            overtravel: draftTool.overtravel ?? 3,
            referenced: Boolean(form.querySelector('input[name="referenced"]')?.checked),
          },
          activeFlavor,
          slot
        );
      } else {
        draftTool = {
          ...draftTool,
          ...(lathe ? { type: nextKind } : { category: nextKind }),
        };
      }
      render();
    });

    backdrop.querySelectorAll('[data-tc-udrill-preset]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const presetId = btn.dataset.tcUdrillPreset;
        const slot = Number(form?.querySelector('input[name="tool_number"]')?.value || draftTool?.tool_number || 1);
        const hOff = Number(form?.querySelector('input[name="length_offset_number"]')?.value || slot);
        const dOff = Number(form?.querySelector('input[name="diameter_offset_number"]')?.value || slot);
        const presetTool = createUDrillFromPreset(presetId, activeFlavor, slot);
        draftTool = {
          ...presetTool,
          length_offset_number: Number.isFinite(hOff) && hOff >= 1 ? hOff : slot,
          ...(isLatheFlavor(activeFlavor) ? {} : { diameter_offset_number: Number.isFinite(dOff) && dOff >= 1 ? dOff : slot }),
          referenced: Boolean(form?.querySelector('input[name="referenced"]')?.checked),
        };
        formErrors = [];
        render();
      });
    });

    form?.addEventListener('submit', async (e) => {
      e.preventDefault();
      if (isReadOnly()) return;
      const crib = getActiveCrib();
      if (!crib) return;
      const fd = new FormData(form);
      const raw = {};
      for (const [k, v] of fd.entries()) {
        raw[k] = v;
      }
      const lathe = isLatheFlavor(activeFlavor);
      raw.referenced = Boolean(form.querySelector('input[name="referenced"]')?.checked);
      if (lathe) {
        raw.nose_comp = form.querySelector('input[name="nose_comp"]')?.checked ?? false;
      } else {
        raw.pocket = raw.tool_number;
      }

      const isProbeSubmit = (lathe ? raw.type : raw.category) === 'touch_probe';
      // Preserve validation accuracy on raw inputs before sanitizing
      const candidate = {
        ...raw,
        tool_number: Number(raw.tool_number),
        pocket: Number(raw.tool_number),
        length_offset_number: Number(raw.length_offset_number),
        diameter_offset_number: lathe ? undefined : Number(raw.diameter_offset_number),
        diameter_mm: isProbeSubmit
          ? (raw.stylus_dia !== '' && raw.stylus_dia !== undefined ? Number(raw.stylus_dia) : undefined)
          : (raw.diameter_mm !== '' && raw.diameter_mm !== undefined ? Number(raw.diameter_mm) : undefined),
        stylus_dia: raw.stylus_dia !== '' && raw.stylus_dia !== undefined ? Number(raw.stylus_dia) : undefined,
        stylus_len: raw.stylus_len !== '' && raw.stylus_len !== undefined ? Number(raw.stylus_len) : undefined,
        probe_protocol: raw.probe_protocol !== undefined ? String(raw.probe_protocol).trim().toLowerCase() : undefined,
        approach_feed: raw.approach_feed !== '' && raw.approach_feed !== undefined ? Number(raw.approach_feed) : undefined,
        measure_feed: raw.measure_feed !== '' && raw.measure_feed !== undefined ? Number(raw.measure_feed) : undefined,
        overtravel: raw.overtravel !== '' && raw.overtravel !== undefined ? Number(raw.overtravel) : undefined,
        flutes: raw.flutes !== undefined ? Number(raw.flutes) : undefined,
        flute_length_mm: isProbeSubmit
          ? (raw.stylus_len !== '' && raw.stylus_len !== undefined ? Number(raw.stylus_len) : undefined)
          : (raw.flute_length_mm !== undefined ? Number(raw.flute_length_mm) : undefined),
        reach_mm: isProbeSubmit
          ? (raw.stylus_len !== '' && raw.stylus_len !== undefined ? Number(raw.stylus_len) : undefined)
          : (raw.reach_mm !== undefined ? Number(raw.reach_mm) : undefined),
        shank_diameter_mm: raw.shank_diameter_mm !== undefined ? Number(raw.shank_diameter_mm) : undefined,
        holder_diameter_mm: raw.holder_diameter_mm !== undefined ? Number(raw.holder_diameter_mm) : undefined,
        pitch_mm: raw.pitch_mm ? Number(raw.pitch_mm) : undefined,
        angle_deg: raw.angle_deg !== '' && raw.angle_deg !== undefined ? Number(raw.angle_deg) : undefined,
        body_dia_mm: raw.body_dia_mm !== '' && raw.body_dia_mm !== undefined ? Number(raw.body_dia_mm) : undefined,
        pilot_len_mm: raw.pilot_len_mm !== '' && raw.pilot_len_mm !== undefined ? Number(raw.pilot_len_mm) : undefined,
        nose_rad_mm: raw.nose_rad_mm !== '' && raw.nose_rad_mm !== undefined ? Number(raw.nose_rad_mm) : 0,
        tip_direction: raw.tip_direction !== undefined ? Number(raw.tip_direction) : undefined,
        min_bore_mm: raw.min_bore_mm ? Number(raw.min_bore_mm) : undefined,
        max_reach_mm: isProbeSubmit
          ? (raw.stylus_len !== '' && raw.stylus_len !== undefined ? Number(raw.stylus_len) : undefined)
          : (raw.max_reach_mm ? Number(raw.max_reach_mm) : undefined),
        width_mm: raw.width_mm ? Number(raw.width_mm) : undefined,
        max_depth_mm: raw.max_depth_mm ? Number(raw.max_depth_mm) : undefined,
      };

      const check = validateTool(candidate, activeFlavor);
      if (!check.valid) {
        formErrors = check.errors;
        draftTool = candidate;
        render();
        return;
      }

      const clean = sanitizeTool(candidate, activeFlavor, crib.tools.length + 1);
      if (editingIndex === -1) {
        crib.tools.push(clean);
      } else if (editingIndex >= 0 && editingIndex < crib.tools.length) {
        crib.tools[editingIndex] = clean;
      }
      await workspace.saveToolCrib(crib);
      editingIndex = null;
      draftTool = null;
      formErrors = [];
      notifyChange('tool_crib');
      onToast?.(`Saved tool ${clean.assembly_id}`);
      render();
    });
  }

  function bindSetupEvents() {
    const famSel = backdrop.querySelector('[data-el="setup-mat-family"]');
    const gradeSel = backdrop.querySelector('[data-el="setup-mat-grade"]');
    famSel?.addEventListener('change', () => {
      const fam = MATERIAL_PRESETS.find((m) => m.family === famSel.value) || MATERIAL_PRESETS[0];
      if (gradeSel) {
        gradeSel.innerHTML = fam.grades
          .map((g) => `<option value="${escapeHtml(g.id)}">${escapeHtml(g.label)}</option>`)
          .join('');
      }
    });

    const resetSetupBtn = backdrop.querySelector('[data-tc-action="reset-setup"]');
    resetSetupBtn?.addEventListener('click', async () => {
      if (isReadOnly()) return;
      if (typeof workspace?.resetSetupPresets === 'function') {
        await workspace.resetSetupPresets();
      }
      notifyChange('setup_presets');
      onToast?.('Reset material, stock & workholding presets to defaults');
      render();
    });

    const form = backdrop.querySelector('[data-el="tc-setup-form"]');
    form?.addEventListener('submit', async (e) => {
      e.preventDefault();
      if (isReadOnly()) return;
      const fd = new FormData(form);
      const current = workspace.getSetupPresets();
      const next = {
        ...current,
        material: {
          family: fd.get('mat_family') || 'aluminum',
          grade: fd.get('mat_grade') || 'AL6061-T6',
          customGrade: String(fd.get('mat_custom') || '').trim(),
        },
        stock: {
          mode: fd.get('stock_mode') === 'explicit' ? 'explicit' : 'auto',
          autoAllowanceMm: Number(fd.get('stock_allowance')),
          millBlock: {
            x_mm: Number(fd.get('block_x')),
            y_mm: Number(fd.get('block_y')),
            z_mm: Number(fd.get('block_z')),
          },
          latheBar: {
            dia_mm: Number(fd.get('bar_dia')),
            length_mm: Number(fd.get('bar_len')),
            stickout_mm: Number(fd.get('bar_stickout')),
          },
        },
        workholding: {
          mill: {
            type: fd.get('wh_mill_type') || 'hard_vise',
            parallels_height_mm: Number(fd.get('wh_parallels')),
            jaw_grip_height_mm: Number(fd.get('wh_jaw_grip')),
            jaw_width_mm: Number(fd.get('wh_jaw_width')),
            clamp_clearance_z_mm: Number(fd.get('wh_clamp_z')),
          },
          lathe: {
            chuck_type: fd.get('wh_lathe_chuck') || 'hard_jaws',
            turret_position: fd.get('wh_lathe_turret') === 'front_flat' ? 'front_flat' : 'rear_slant',
            tool_mounting: fd.get('wh_lathe_mounting') === 'upright' ? 'upright' : 'inverted',
            min_grip_mm: Number(fd.get('wh_lathe_grip')),
            jaw_face_clearance_mm: Number(fd.get('wh_lathe_clear')),
            min_dia_mm: Number(fd.get('wh_lathe_min_dia')),
            max_dia_mm: Number(fd.get('wh_lathe_max_dia')),
            tailstock_enabled: Boolean(form.querySelector('input[name="wh_lathe_tailstock"]')?.checked),
            tailstock_min_ld_ratio: Number(fd.get('wh_lathe_ld')),
          },
        },
        datumPickupFallback: fd.get('datum_pickup_fallback') === 'manual' ? 'manual' : 'auto',
      };
      await workspace.saveSetupPresets(next);
      notifyChange('setup_presets');
      onToast?.('Saved material, stock & workholding presets');
      render();
    });
  }

  function bindProviderEvents() {
    const urlInput = backdrop.querySelector('[data-el="prov-url-input"]');
    const cacheLocalCb = backdrop.querySelector('[data-el="prov-cache-local"]');
    const wasmFileInput = backdrop.querySelector('[data-el="prov-wasm-file"]');

    const runVerify = async () => {
      verifyingProvider = true;
      providerVerifyMsg = { kind: 'info', text: 'Lazy-loading and verifying zero-import WASM C-ABI exports...' };
      render();
      try {
        const res = await providerClient.verifyProvider({
          onProgress: (_stage, msg) => {
            providerVerifyMsg = { kind: 'info', text: msg };
          },
        });
        const sizeTxt = res?.info?.byteLength ? ` (${formatBytes(res.info.byteLength)})` : '';
        providerVerifyMsg = {
          kind: 'ok',
          text: `Verified provider exports successfully${sizeTxt}: memory, alloc, free, result_ptr, result_len, step_to_nc_eval.`,
        };
      } catch (err) {
        providerVerifyMsg = {
          kind: 'err',
          text: err?.message || 'Provider verification failed.',
        };
      } finally {
        verifyingProvider = false;
        notifyChange('step_provider');
        render();
      }
    };

    wasmFileInput?.addEventListener('change', async () => {
      const file = wasmFileInput.files?.[0];
      if (!file) return;
      try {
        const buf = await file.arrayBuffer();
        const cacheLocally = cacheLocalCb ? cacheLocalCb.checked : true;
        const info = await providerClient.setLocalWasmFile(file.name, new Uint8Array(buf), { cacheLocally });
        notifyChange('step_provider');
        onToast?.(`Loaded local WASM provider "${info.name}"`);
        await runVerify();
      } catch (err) {
        providerVerifyMsg = { kind: 'err', text: err?.message || 'Failed to read local .wasm file.' };
        render();
      }
    });

    backdrop.querySelectorAll('[data-prov-action]').forEach((btn) => {
      btn.addEventListener('click', async () => {
        const act = btn.dataset.provAction;
        if (act === 'save-url' || act === 'save-verify-url') {
          const url = String(urlInput?.value || '').trim();
          if (!url || !/^https?:\/\//i.test(url)) {
            providerVerifyMsg = { kind: 'err', text: 'Please enter a valid http(s):// URL to a .wasm provider binary.' };
            render();
            return;
          }
          await workspace.saveStepProviderConfig({ mode: 'url', url });
          notifyChange('step_provider');
          if (act === 'save-verify-url') {
            await runVerify();
          } else {
            providerVerifyMsg = { kind: 'ok', text: `Saved provider URL (lazy-loaded on first STEP import).` };
            render();
          }
        } else if (act === 'use-design2cnc') {
          if (urlInput) urlInput.value = DEFAULT_STEP_PROVIDER_URL;
          await workspace.saveStepProviderConfig({ mode: 'url', url: DEFAULT_STEP_PROVIDER_URL });
          const refreshed = await providerClient.refreshProviderMetadata?.({ force: true }).catch(() => null);
          notifyChange('step_provider');
          providerVerifyMsg = {
            kind: 'ok',
            text: `Configured official Design2CNC${refreshed?.version ? ` ${refreshed.version}` : ''} WebAssembly provider (auto-updates to latest release).`,
          };
          render();
        } else if (act === 'verify') {
          await runVerify();
        } else if (act === 'pick-wasm') {
          wasmFileInput.value = '';
          wasmFileInput.click();
        } else if (act === 'toggle-mock') {
          const cur = workspace.getStepProviderConfig();
          const enable = cur.mode !== 'mock';
          await workspace.saveStepProviderConfig({ mode: enable ? 'mock' : 'none' });
          notifyChange('step_provider');
          providerVerifyMsg = enable
            ? { kind: 'ok', text: 'Built-in Mock / Test STEP Provider enabled for offline demos & verification.' }
            : { kind: 'info', text: 'Built-in Mock Provider disabled.' };
          render();
        } else if (act === 'clear') {
          await providerClient.clearUserProvider();
          notifyChange('step_provider');
          providerVerifyMsg = { kind: 'info', text: 'Disconnected external STEP provider.' };
          render();
        }
      });
    });
  }

  const refresh = () => {
    if (!backdrop.isConnected) return;
    if (isReadOnly()) {
      editingIndex = null;
      draftTool = null;
      formErrors = [];
    } else if (editingIndex !== null && editingIndex >= 0) {
      const crib = getActiveCrib();
      if (!crib || !crib.tools[editingIndex]) {
        editingIndex = null;
        draftTool = null;
        formErrors = [];
      }
    }
    render();
  };

  render();
  mountRoot.appendChild(backdrop);
  providerClient.refreshProviderMetadata?.().then((st) => {
    if (!backdrop.isConnected) return;
    if (activeTab === 'provider' && st?.version) {
      render();
    }
  }).catch(() => {});
  return { close, refresh, isOpen: () => backdrop.isConnected };
}

/* ============================================================================
 * 2. STEP Import & Configure Modal
 * ========================================================================== */

export function openStepImportModal(
  shadowRoot,
  {
    file, // { name: string, size: number, bytes: Uint8Array }
    workspace,
    providerClient,
    machines = [],
    activeController = '',
    onOpenToolsModal = null,
    onCompleted = null,
    onToast = null,
  } = {}
) {
  const mountRoot = shadowRoot.querySelector('.studio-root') || shadowRoot;
  shadowRoot.querySelector('.cnc-step-backdrop')?.remove();

  const presets = workspace.getSetupPresets();
  const state = {
    processOverride: presets.generation.processOverride || 'auto',
    controller: activeController || machines[0]?.id || 'mitsubishi_m80',
    materialFamily: presets.material.family || 'aluminum',
    materialGrade: presets.material.grade || 'AL6061-T6',
    customGrade: presets.material.customGrade || '',
    stockMode: presets.stock.mode || 'auto',
    autoAllowanceMm: presets.stock.autoAllowanceMm ?? 2.0,
    millBlock: { ...presets.stock.millBlock },
    latheBar: { ...presets.stock.latheBar },
    cribId: '',
    programNumber: presets.generation.programNumber || 1001,
    optimizeToolChanges: presets.generation.optimizeToolChanges !== false,
    resolution: presets.generation.resolution || 'standard',
    splitLatheSetups: Boolean(presets.generation.splitLatheSetups),
    evaluationDepth: presets.generation.evaluationDepth || 'fast',
    includeCadMesh: true,
  };

  let running = false;
  let progressText = '';
  let elapsedMs = 0;
  let elapsedTimer = null;
  let errorMsg = '';
  let previewCtrl = null;
  let previewStatus = 'idle'; // 'idle' | 'loading' | 'ready' | 'unavailable' | 'error'
  let previewMsg = '';
  let previewData = null; // { cad_mesh, process_family, classification_summary, elapsedMs }
  let modalClosed = false;

  const backdrop = document.createElement('div');
  backdrop.className = 'studio-modal-backdrop cnc-step-backdrop';
  backdrop.setAttribute('role', 'dialog');
  backdrop.setAttribute('aria-modal', 'true');
  backdrop.setAttribute('aria-label', 'Import STEP CAD Model');

  const stopTimer = () => {
    if (elapsedTimer) {
      clearInterval(elapsedTimer);
      elapsedTimer = null;
    }
  };

  const destroyPreview = () => {
    if (previewCtrl) {
      previewCtrl.destroy();
      previewCtrl = null;
    }
  };

  const close = () => {
    modalClosed = true;
    destroyPreview();
    if (running) {
      providerClient.cancel();
      running = false;
    }
    stopTimer();
    backdrop.remove();
    document.removeEventListener('keydown', onKeyDown);
  };

  const loadPreview = async () => {
    const status = providerClient.getStatusSummary();
    if (!status.configured) {
      previewStatus = 'idle';
      previewData = null;
      previewMsg = '';
      render();
      return;
    }
    previewStatus = 'loading';
    previewMsg = 'Loading 3D STEP preview...';
    previewData = null;
    render();
    const t0 = Date.now();
    try {
      const resp = await providerClient.previewStep(
        file.bytes,
        { partName: file.name },
        {
          onProgress: (_stage, msg) => {
            if (modalClosed || running) return;
            previewMsg = msg;
            const el = backdrop.querySelector('[data-el="step-preview-status"]');
            if (el) el.textContent = msg;
          },
        }
      );
      if (modalClosed) return;
      if (resp && resp.cad_mesh && (resp.cad_mesh.positions_f32_b64 || resp.cad_mesh.pos_f32_b64)) {
        previewStatus = 'ready';
        previewData = {
          cad_mesh: resp.cad_mesh,
          process_family: resp.process_family || null,
          classification_summary: resp.classification_summary || null,
          elapsedMs: Date.now() - t0,
        };
      } else {
        // Fallback to Pure-Blood SolidCore WASM tessellator (with JS fallback) when provider returns no mesh
        const localMesh = await tessellateStepWithSolidcoreWasm(file.bytes);
        if (modalClosed) return;
        const cadMesh = meshToPreviewCadMesh(localMesh);
        if (cadMesh && cadMesh.triangle_count > 0) {
          const engLabel = localMesh.engine === 'solidcore-wasm' ? 'SolidCore B-Rep WASM' : 'Local preview';
          previewStatus = 'ready';
          previewData = {
            cad_mesh: cadMesh,
            process_family: null,
            classification_summary: null,
            elapsedMs: Date.now() - t0,
            localFallbackNote: `${engLabel} (provider returned no mesh)`,
          };
        } else {
          previewStatus = 'unavailable';
          previewMsg = '3D preview mesh is not returned by this provider version — click Generate to plan directly.';
        }
      }
    } catch (err) {
      if (modalClosed) return;
      if (running) return; // User clicked Generate while preview was still running
      const provErr = err?.message || '3D STEP preview failed.';
      try {
        const localMesh = await tessellateStepWithSolidcoreWasm(file.bytes);
        if (modalClosed || running) return;
        const cadMesh = meshToPreviewCadMesh(localMesh);
        if (cadMesh && cadMesh.triangle_count > 0) {
          const engLabel = localMesh.engine === 'solidcore-wasm' ? 'SolidCore B-Rep WASM' : 'Local preview';
          previewStatus = 'ready';
          previewData = {
            cad_mesh: cadMesh,
            process_family: null,
            classification_summary: null,
            elapsedMs: Date.now() - t0,
            localFallbackNote: `${engLabel} (provider failed: ${provErr})`,
          };
        } else {
          previewStatus = 'error';
          previewMsg = provErr;
        }
      } catch (_localErr) {
        previewStatus = 'error';
        previewMsg = provErr;
      }
    }
    if (!modalClosed) render();
  };

  const onKeyDown = (e) => {
    if (e.key === 'Escape' && !running) {
      e.preventDefault();
      close();
    }
  };
  document.addEventListener('keydown', onKeyDown);

  function effectiveFlavor() {
    if (state.processOverride === 'lathe') return 'lathe';
    if (state.processOverride === 'mill_3axis') return 'mill_3axis';
    const m = machines.find((x) => x.id === state.controller);
    return m?.flavor === 'lathe' ? 'lathe' : 'mill_3axis';
  }

  function eligibleMachines() {
    const fl = state.processOverride;
    const list = machines.filter((m) =>
      fl === 'auto'
        ? m.flavor === 'mill_3axis' || m.flavor === 'lathe'
        : m.flavor === fl
    );
    return list.length > 0 ? list : machines;
  }

  function syncMachineAndCrib() {
    const elig = eligibleMachines();
    if (!elig.some((m) => m.id === state.controller)) {
      const def = elig.find((m) => m.default) || elig[0];
      if (def) state.controller = def.id;
    }
    const fl = effectiveFlavor();
    const cribs = workspace.listToolCribs(fl);
    if (!cribs.some((c) => c.id === state.cribId)) {
      state.cribId = workspace.getActiveToolCribId(fl) || cribs[0]?.id || '';
    }
  }

  syncMachineAndCrib();

  function render() {
    syncMachineAndCrib();
    const status = providerClient.getStatusSummary();
    const fl = effectiveFlavor();
    const elig = eligibleMachines();
    const cribs = workspace.listToolCribs(fl);
    const activeCrib = cribs.find((c) => c.id === state.cribId) || cribs[0];
    const matFam = MATERIAL_PRESETS.find((m) => m.family === state.materialFamily) || MATERIAL_PRESETS[0];
    const latestPresets = workspace.getSetupPresets();
    const whSummary = isLatheFlavor(fl)
      ? `${LATHE_CHUCK_TYPES.find((c) => c.id === latestPresets.workholding.lathe.chuck_type)?.label || '3-Jaw Chuck'} · grip ≥ ${latestPresets.workholding.lathe.min_grip_mm}mm${latestPresets.workholding.lathe.tailstock_enabled ? ' · Tailstock ON' : ''}`
      : `${MILL_WORKHOLDING_TYPES.find((w) => w.id === latestPresets.workholding.mill.type)?.label || 'Hard Vise'} · parallels ${latestPresets.workholding.mill.parallels_height_mm}mm`;

    const dims = previewData?.cad_mesh?.dimensions_mm || null;
    const dimText = dims
      ? `${Number(dims.x || 0).toFixed(1)} × ${Number(dims.y || 0).toFixed(1)} × ${Number(dims.z || 0).toFixed(1)} mm`
      : '';
    const triCount = previewData?.cad_mesh?.triangle_count || 0;
    const detFamily = previewData?.process_family;
    const detConf = previewData?.classification_summary?.confidence;
    const detLabel = detFamily
      ? `${typeof detConf === 'number' ? `${Math.round(detConf * 100)}% · ` : ''}${detFamily === 'lathe' ? 'CNC Lathe' : '3-Axis Mill'}`
      : '';

    destroyPreview();

    backdrop.innerHTML = `
      <div class="studio-modal tc-step-modal tc-step-modal-wide">
        <div class="studio-modal-head">
          <span>Import STEP CAD &rarr; ClearNC Program</span>
          <button type="button" class="ws-act-btn" data-step-close aria-label="Close"${running ? ' disabled' : ''}>&times;</button>
        </div>

        <div class="studio-modal-body tc-modal-body">
          <div class="tc-step-file-card">
            <div>
              <div class="tc-step-file-name">${escapeHtml(file.name)}</div>
              <div class="tc-step-file-meta">STEP 3D CAD Model &middot; ${formatBytes(file.size)}${dimText ? ` &middot; ${escapeHtml(dimText)}` : ''}</div>
            </div>
            <div class="tc-step-prov-pill${status.configured ? ' is-ready' : ' is-missing'}">
              <span class="tc-dot${status.configured ? ' is-ok' : ''}"></span>
              <span data-el="step-prov-label">${escapeHtml(status.label)}</span>
              ${
                status.version || status.channel === 'latest'
                  ? `<span class="tc-ver-badge" data-el="step-prov-ver">${escapeHtml(status.version || 'latest')}</span>`
                  : ''
              }
              <button type="button" class="ws-mini-btn" data-step-action="open-provider"${running ? ' disabled' : ''}>${status.configured ? 'Change' : 'Configure'}</button>
            </div>
          </div>

          ${
            !status.configured
              ? `
                <div class="tc-provider-callout">
                  <div>
                    <strong>No external STEP-to-ClearNC provider is configured yet.</strong>
                    <p style="margin:4px 0 0;">ClearNC Studio keeps its bundle lightweight by lazy-loading any external WASM STEP provider on demand. Configure an HTTPS <code>.wasm</code> URL, drop a local <code>.wasm</code> file, or enable the built-in Mock Provider to preview the end-to-end flow.</p>
                  </div>
                  <div style="display:flex;gap:6px;flex-wrap:wrap;margin-top:8px;">
                    <button type="button" class="btn btn-primary" data-step-action="open-provider">Configure External WASM Provider…</button>
                    <button type="button" class="btn" data-step-action="enable-mock-inline">Use Built-in Mock Provider (Demo)</button>
                  </div>
                </div>
              `
              : ''
          }

          ${
            errorMsg
              ? `<div class="tc-err-box"><strong>Provider Error:</strong> ${escapeHtml(errorMsg)}</div>`
              : ''
          }

          <div class="tc-step-layout">
            <div class="tc-step-preview-panel">
              <div class="tc-step-preview-head">
                <span class="tc-section-head">3D STEP Preview</span>
                ${
                  previewStatus === 'ready'
                    ? `
                      <div class="tc-preview-cams">
                        <button type="button" class="ws-mini-btn" data-prev-cam="iso">Iso</button>
                        <button type="button" class="ws-mini-btn" data-prev-cam="top">Top</button>
                        <button type="button" class="ws-mini-btn" data-prev-cam="front">Front</button>
                        <button type="button" class="ws-mini-btn" data-prev-cam="side">Side</button>
                      </div>
                    `
                    : ''
                }
              </div>
              <div class="tc-step-preview-stage">
                <canvas class="tc-step-preview-canvas" data-el="step-preview-canvas"${previewStatus === 'ready' ? '' : ' style="display:none;"'}></canvas>
                ${
                  previewStatus === 'loading'
                    ? `<div class="tc-preview-overlay"><span class="tc-spinner"></span><span data-el="step-preview-status">${escapeHtml(previewMsg || 'Loading 3D STEP preview...')}</span></div>`
                    : previewStatus === 'ready'
                      ? `<div class="tc-preview-hint">Drag to orbit &middot; Scroll to zoom</div>`
                      : previewStatus === 'unavailable' || previewStatus === 'error'
                        ? `<div class="tc-preview-overlay tc-preview-msg">${escapeHtml(previewMsg)}</div>`
                        : `<div class="tc-preview-overlay tc-preview-msg">Configure a STEP provider to preview the 3D CAD model.</div>`
                }
              </div>
              <div class="tc-step-preview-foot">
                ${
                  previewStatus === 'ready'
                    ? `
                      ${detLabel ? `<span class="step-summary-pill">${escapeHtml(detLabel)}</span>` : ''}
                      ${previewData.localFallbackNote ? `<span class="step-summary-pill" title="${escapeHtml(previewData.localFallbackNote)}">Local Preview</span>` : ''}
                      <span class="tc-geom-cell">${escapeHtml(dimText)}</span>
                      <span class="tc-geom-cell">${triCount} tris &middot; ${(previewData.elapsedMs / 1000).toFixed(2)}s</span>
                    `
                    : `<span class="tc-geom-cell">Raw STEP B-Rep geometry preview</span>`
                }
              </div>
            </div>

            <div class="tc-step-config-col">
              <div class="tc-form-grid tc-grid-2">
                <label class="tc-field">
                  <span>Machining Process</span>
                  <select data-step-field="processOverride"${running ? ' disabled' : ''}>
                    <option value="auto"${state.processOverride === 'auto' ? ' selected' : ''}>Auto-Detect from STEP Geometry</option>
                    <option value="mill_3axis"${state.processOverride === 'mill_3axis' ? ' selected' : ''}>3-Axis Vertical Milling</option>
                    <option value="lathe"${state.processOverride === 'lathe' ? ' selected' : ''}>CNC Lathe Turning</option>
                  </select>
                </label>

                <label class="tc-field">
                  <span>Target Machine &amp; Controller</span>
                  <select data-step-field="controller"${running ? ' disabled' : ''}>
                    ${elig
                      .map(
                        (m) =>
                          `<option value="${escapeHtml(m.id)}"${m.id === state.controller ? ' selected' : ''}>${escapeHtml(m.name)} (${escapeHtml(m.flavor)})</option>`
                      )
                      .join('')}
                  </select>
                </label>

                <label class="tc-field">
                  <span>Material Family</span>
                  <select data-step-field="materialFamily"${running ? ' disabled' : ''}>
                    ${MATERIAL_PRESETS.map(
                      (m) => `<option value="${m.family}"${m.family === state.materialFamily ? ' selected' : ''}>${escapeHtml(m.label)}</option>`
                    ).join('')}
                  </select>
                </label>

                <label class="tc-field">
                  <span>Alloy Grade</span>
                  <select data-step-field="materialGrade"${running ? ' disabled' : ''}>
                    ${matFam.grades
                      .map(
                        (g) => `<option value="${escapeHtml(g.id)}"${g.id === state.materialGrade ? ' selected' : ''}>${escapeHtml(g.label)}</option>`
                      )
                      .join('')}
                  </select>
                </label>

                <div class="tc-field">
                  <div style="display:flex;justify-content:space-between;align-items:center;">
                    <span>Active Tool Crib (${activeCrib?.tools?.length || 0} tools)</span>
                    <button type="button" class="ws-mini-btn" data-step-action="edit-tools"${running ? ' disabled' : ''}>Edit Tools…</button>
                  </div>
                  <select data-step-field="cribId"${running ? ' disabled' : ''}>
                    ${cribs
                      .map(
                        (c) =>
                          `<option value="${escapeHtml(c.id)}"${c.id === state.cribId ? ' selected' : ''}>${escapeHtml(c.name)} (${c.tools.length})</option>`
                      )
                      .join('')}
                  </select>
                </div>

                <div class="tc-field">
                  <div style="display:flex;justify-content:space-between;align-items:center;">
                    <span>Stock &amp; Workholding Preset</span>
                    <button type="button" class="ws-mini-btn" data-step-action="edit-setup"${running ? ' disabled' : ''}>Edit Presets…</button>
                  </div>
                  <div class="tc-inline-summary">${escapeHtml(whSummary)}</div>
                </div>
              </div>

              <div class="tc-section-card" style="padding:10px 12px;">
                <div class="tc-radio-row">
                  <label class="tc-check-label">
                    <input type="radio" name="step_stock_mode" value="auto"${state.stockMode !== 'explicit' ? ' checked' : ''}${running ? ' disabled' : ''} />
                    <span>Auto Stock (+${state.autoAllowanceMm}mm allowance)</span>
                  </label>
                  <label class="tc-check-label">
                    <input type="radio" name="step_stock_mode" value="explicit"${state.stockMode === 'explicit' ? ' checked' : ''}${running ? ' disabled' : ''} />
                    <span>Explicit Stock Override</span>
                  </label>
                </div>
                ${
                  state.stockMode === 'explicit'
                    ? isLatheFlavor(fl)
                      ? `
                        <div class="tc-form-grid tc-grid-3" style="margin-top:8px;">
                          <label class="tc-field"><span>Bar Ø (mm)</span><input type="number" data-step-stock="bar_dia" min="4" step="1" value="${state.latheBar.dia_mm}"${running ? ' disabled' : ''} /></label>
                          <label class="tc-field"><span>Length (mm)</span><input type="number" data-step-stock="bar_len" min="10" step="1" value="${state.latheBar.length_mm}"${running ? ' disabled' : ''} /></label>
                          <label class="tc-field"><span>Stickout (mm)</span><input type="number" data-step-stock="bar_stickout" min="10" step="1" value="${state.latheBar.stickout_mm}"${running ? ' disabled' : ''} /></label>
                        </div>
                      `
                      : `
                        <div class="tc-form-grid tc-grid-3" style="margin-top:8px;">
                          <label class="tc-field"><span>Block X (mm)</span><input type="number" data-step-stock="block_x" min="5" step="1" value="${state.millBlock.x_mm}"${running ? ' disabled' : ''} /></label>
                          <label class="tc-field"><span>Block Y (mm)</span><input type="number" data-step-stock="block_y" min="5" step="1" value="${state.millBlock.y_mm}"${running ? ' disabled' : ''} /></label>
                          <label class="tc-field"><span>Block Z (mm)</span><input type="number" data-step-stock="block_z" min="2" step="1" value="${state.millBlock.z_mm}"${running ? ' disabled' : ''} /></label>
                        </div>
                      `
                    : ''
                }
              </div>

              <div class="tc-section-card" style="padding:10px 12px;">
                <div class="tc-section-head" style="margin-bottom:6px;">Generation Options</div>
                <div class="tc-form-grid tc-grid-3">
                  <label class="tc-field">
                    <span>Program Number (<code>Oxxxx</code>)</span>
                    <input type="number" data-step-field="programNumber" min="1" max="99999" value="${state.programNumber}"${running ? ' disabled' : ''} />
                  </label>
                  <label class="tc-field">
                    <span>Simulation Resolution</span>
                    <select data-step-field="resolution"${running ? ' disabled' : ''}>
                      <option value="draft"${state.resolution === 'draft' ? ' selected' : ''}>Draft (Fast)</option>
                      <option value="standard"${state.resolution === 'standard' ? ' selected' : ''}>Standard</option>
                      <option value="high"${state.resolution === 'high' ? ' selected' : ''}>High</option>
                    </select>
                  </label>
                  <label class="tc-field">
                    <span>Provider Eval Depth</span>
                    <select data-step-field="evaluationDepth"${running ? ' disabled' : ''}>
                      <option value="fast"${state.evaluationDepth === 'fast' ? ' selected' : ''}>Fast (.cnc only &mdash; Studio verifies)</option>
                      <option value="full"${state.evaluationDepth === 'full' ? ' selected' : ''}>Full (Include provider sim/verify)</option>
                    </select>
                  </label>
                </div>
                <div class="tc-radio-row" style="margin-top:8px;">
                  <label class="tc-check-label">
                    <input type="checkbox" data-step-check="optimizeToolChanges"${state.optimizeToolChanges ? ' checked' : ''}${running ? ' disabled' : ''} />
                    <span>Optimize Tool Changes</span>
                  </label>
                  <label class="tc-check-label">
                    <input type="checkbox" data-step-check="splitLatheSetups"${state.splitLatheSetups ? ' checked' : ''}${running ? ' disabled' : ''} />
                    <span>Split Op 1 / Op 2 Lathe Setups</span>
                  </label>
                  <label class="tc-check-label">
                    <input type="checkbox" data-step-check="includeCadMesh"${state.includeCadMesh ? ' checked' : ''}${running ? ' disabled' : ''} />
                    <span>Enable STEP Match % &amp; Optional 3D Overlay</span>
                  </label>
                </div>
              </div>
            </div>
          </div>

          ${
            running
              ? `
                <div class="tc-progress-box">
                  <div class="tc-progress-row">
                    <span class="tc-spinner"></span>
                    <span data-el="step-progress-text">${escapeHtml(progressText || 'Running external STEP provider...')}</span>
                    <span class="tc-elapsed" data-el="step-elapsed">${(elapsedMs / 1000).toFixed(1)}s</span>
                  </div>
                </div>
              `
              : ''
          }
        </div>

        <div class="studio-modal-foot tc-step-modal-foot">
          <div class="tc-powered-by" data-el="step-powered-by">
            ${
              status.isDesign2Cnc || !status.configured
                ? `Powered by <a href="${DESIGN2CNC_REPO_URL}" target="_blank" rel="noopener noreferrer"><strong>Design2CNC</strong></a>${
                    status.version
                      ? ` <span class="tc-ver-badge" data-el="step-foot-ver">${escapeHtml(status.version)}</span>`
                      : status.channel === 'latest'
                        ? ` <span class="tc-ver-badge" data-el="step-foot-ver">latest</span>`
                        : ''
                  } &middot; <a href="${DESIGN2CNC_SITE_URL}" target="_blank" rel="noopener noreferrer"><strong>design2order.in</strong></a>`
                : `Provider: <strong>${escapeHtml(status.label)}</strong>${status.version ? ` <span class="tc-ver-badge">${escapeHtml(status.version)}</span>` : ''} &middot; <a href="${DESIGN2CNC_REPO_URL}" target="_blank" rel="noopener noreferrer">Design2CNC</a> &middot; <a href="${DESIGN2CNC_SITE_URL}" target="_blank" rel="noopener noreferrer">design2order.in</a>`
            }
          </div>
          <div class="tc-step-foot-actions">
            ${
              running
                ? `<button type="button" class="btn btn-danger-outline" data-step-action="cancel-run">Cancel Worker</button>`
                : `
                  <button type="button" class="btn" data-step-close>Cancel</button>
                  <button type="button" class="btn btn-primary" data-step-action="generate"${!status.configured ? ' disabled' : ''}>Generate ClearNC Program</button>
                `
            }
          </div>
        </div>
      </div>
    `;

    bindEvents();

    if (previewStatus === 'ready' && previewData?.cad_mesh) {
      const canvas = backdrop.querySelector('[data-el="step-preview-canvas"]');
      if (canvas) {
        const theme = mountRoot?.getAttribute?.('data-theme') === 'light' ? 'light' : 'dark';
        previewCtrl = new StepPreviewCanvas(canvas, { theme });
        previewCtrl.setCadMesh(previewData.cad_mesh);
        // Re-render on next animation frame after modal layout settles
        requestAnimationFrame(() => previewCtrl?.render?.());
      }
    }
  }

  function bindEvents() {
    backdrop.querySelectorAll('[data-step-close]').forEach((btn) => {
      btn.addEventListener('click', close);
    });
    backdrop.addEventListener('click', (e) => {
      if (e.target === backdrop && !running) close();
    });

    backdrop.querySelectorAll('[data-step-field]').forEach((el) => {
      el.addEventListener('change', () => {
        const key = el.dataset.stepField;
        if (key === 'programNumber') {
          state.programNumber = Math.max(1, Math.round(Number(el.value) || 1001));
          return;
        }
        state[key] = el.value;
        if (key === 'materialFamily') {
          const fam = MATERIAL_PRESETS.find((m) => m.family === state.materialFamily) || MATERIAL_PRESETS[0];
          state.materialGrade = fam.grades[0]?.id || state.materialGrade;
        }
        render();
      });
    });

    backdrop.querySelectorAll('input[name="step_stock_mode"]').forEach((r) => {
      r.addEventListener('change', () => {
        state.stockMode = r.value === 'explicit' ? 'explicit' : 'auto';
        render();
      });
    });

    backdrop.querySelectorAll('[data-step-stock]').forEach((el) => {
      el.addEventListener('change', () => {
        const v = Number(el.value);
        if (!(v > 0)) return;
        const k = el.dataset.stepStock;
        if (k === 'block_x') state.millBlock.x_mm = v;
        else if (k === 'block_y') state.millBlock.y_mm = v;
        else if (k === 'block_z') state.millBlock.z_mm = v;
        else if (k === 'bar_dia') state.latheBar.dia_mm = v;
        else if (k === 'bar_len') state.latheBar.length_mm = v;
        else if (k === 'bar_stickout') state.latheBar.stickout_mm = v;
      });
    });

    backdrop.querySelectorAll('[data-step-check]').forEach((el) => {
      el.addEventListener('change', () => {
        state[el.dataset.stepCheck] = el.checked;
      });
    });

    backdrop.querySelectorAll('[data-prev-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        previewCtrl?.setCameraPreset?.(btn.dataset.prevCam);
      });
    });

    backdrop.querySelectorAll('[data-step-action]').forEach((btn) => {
      btn.addEventListener('click', async () => {
        const act = btn.dataset.stepAction;
        if (act === 'open-provider') {
          onOpenToolsModal?.('provider', effectiveFlavor(), () => loadPreview());
        } else if (act === 'edit-tools') {
          onOpenToolsModal?.('crib', effectiveFlavor(), () => render());
        } else if (act === 'edit-setup') {
          onOpenToolsModal?.('setup', effectiveFlavor(), () => render());
        } else if (act === 'enable-mock-inline') {
          await workspace.saveStepProviderConfig({ mode: 'mock' });
          onToast?.('Enabled Built-in Mock / Test STEP Provider');
          loadPreview();
        } else if (act === 'cancel-run') {
          providerClient.cancel();
        } else if (act === 'generate') {
          await runGeneration();
        }
      });
    });
  }

  async function runGeneration() {
    errorMsg = '';
    running = true;
    progressText = 'Preparing STEP payload & launching Web Worker...';
    elapsedMs = 0;
    const startedAt = Date.now();
    render();

    stopTimer();
    elapsedTimer = setInterval(() => {
      elapsedMs = Date.now() - startedAt;
      const el = backdrop.querySelector('[data-el="step-elapsed"]');
      if (el) el.textContent = `${(elapsedMs / 1000).toFixed(1)}s`;
    }, 100);

    try {
      const fl = effectiveFlavor();
      const crib = workspace.getToolCrib(state.cribId) || workspace.getActiveToolCrib(fl);
      const machine = machines.find((m) => m.id === state.controller) || null;
      const latestPresets = workspace.getSetupPresets();

      // Persist chosen setup options back to workspace presets
      await workspace.saveSetupPresets({
        ...latestPresets,
        material: {
          family: state.materialFamily,
          grade: state.materialGrade,
          customGrade: state.customGrade,
        },
        stock: {
          mode: state.stockMode,
          autoAllowanceMm: state.autoAllowanceMm,
          millBlock: { ...state.millBlock },
          latheBar: { ...state.latheBar },
        },
        generation: {
          processOverride: state.processOverride,
          programNumber: state.programNumber,
          optimizeToolChanges: state.optimizeToolChanges,
          resolution: state.resolution,
          splitLatheSetups: state.splitLatheSetups,
          evaluationDepth: state.evaluationDepth,
        },
      });
      if (crib) {
        await workspace.setActiveToolCribId(fl, crib.id);
      }

      const request = buildStepEvalRequest({
        partName: file.name,
        processOverride: state.processOverride,
        materialFamily: state.materialFamily,
        materialGrade: state.customGrade || state.materialGrade,
        controller: state.controller,
        machine,
        tools: crib?.tools || [],
        stock: {
          mode: state.stockMode,
          autoAllowanceMm: state.autoAllowanceMm,
          millBlock: state.millBlock,
          latheBar: state.latheBar,
        },
        workholding: latestPresets.workholding,
        programNumber: state.programNumber,
        optimizeToolChanges: state.optimizeToolChanges,
        resolution: state.resolution,
        evaluationDepth: state.evaluationDepth,
        splitLatheSetups: state.splitLatheSetups,
        includeCadMesh: state.includeCadMesh,
        strictOwnedTools: Boolean(crib && Array.isArray(crib.tools) && crib.tools.length > 0),
        optionalStop: true,
      });

      const response = await providerClient.evaluateStep(file.bytes, request, {
        onProgress: (_stage, msg) => {
          progressText = msg;
          const el = backdrop.querySelector('[data-el="step-progress-text"]');
          if (el) el.textContent = msg;
        },
      });

      stopTimer();
      running = false;

      if (!response || typeof response.clearnc_source !== 'string' || !response.clearnc_source.trim()) {
        throw new Error(response?.error || 'Provider succeeded but returned an empty `clearnc_source` field.');
      }

      close();
      await onCompleted?.({
        fileName: file.name,
        request,
        response,
        crib,
        elapsedMs: Date.now() - startedAt,
      });
    } catch (err) {
      stopTimer();
      running = false;
      errorMsg = err?.message || 'STEP import failed.';
      render();
    }
  }

  render();
  mountRoot.appendChild(backdrop);
  // Immediately resolve live Design2CNC version from `latest/version.json` and update badges in-place
  providerClient.refreshProviderMetadata?.().then((st) => {
    if (modalClosed || !st) return;
    const verText = st.version || (st.channel === 'latest' ? 'latest' : '');
    const lblEl = backdrop.querySelector('[data-el="step-prov-label"]');
    if (lblEl) lblEl.textContent = st.label;
    const verEl = backdrop.querySelector('[data-el="step-prov-ver"]');
    if (verEl && verText) verEl.textContent = verText;
    const footVerEl = backdrop.querySelector('[data-el="step-foot-ver"]');
    if (footVerEl && verText) footVerEl.textContent = verText;
  }).catch(() => {});
  loadPreview();
  return { close };
}
