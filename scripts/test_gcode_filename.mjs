#!/usr/bin/env node
/**
 * Regression tests for Controller-Safe G-Code Export File Naming & CRLF Export Normalization.
 *
 * Zero external dependencies — runnable via `node scripts/test_gcode_filename.mjs`.
 */

import assert from 'node:assert/strict';

// Minimal browser stubs so web/clearnc-studio.js can be imported in Node
if (typeof globalThis.HTMLElement === 'undefined') {
  globalThis.HTMLElement = class HTMLElement {};
}
if (typeof globalThis.customElements === 'undefined') {
  globalThis.customElements = {
    get: () => null,
    define: () => {},
  };
}

const {
  ClearNCStudioElement,
  formatControllerSafeGcodeFilename,
  normalizeGcodeCrlf,
} = await import('../web/clearnc-studio.js');

let passed = 0;
let failed = 0;

function test(name, fn) {
  try {
    fn();
    passed++;
    console.log(`  PASS  ${name}`);
  } catch (err) {
    failed++;
    console.error(`  FAIL  ${name}`);
    console.error(err);
  }
}

function splitStemExt(filename) {
  const dot = filename.lastIndexOf('.');
  assert.ok(dot > 0, `Expected extension dot in '${filename}'`);
  return { stem: filename.slice(0, dot), ext: filename.slice(dot) };
}

console.log('Running Controller-Safe G-Code Filename & CRLF Export tests...\n');

const NASTY_NAME = 'mocha01 outer (4 edges) Ø12 — v2!.cnc';
const DIGIT_HYPHEN_NAME = '12mm_part-test.cnc';
const LONG_50_NAME = 'aerospace_titanium_manifold_housing_rev4_outer_profile_12mm.cnc';

test('Mitsubishi M80 / Fanuc / Haas / Mazak / Syntec / Brother ISO filenames enforce A-Z0-9_, <=32 stem, uppercase ext', () => {
  const isoControllers = [
    { controller: 'mitsubishi_m80', dialect: 'mitsubishi_m80', extension: '.nc', expectedExt: '.NC' },
    { controller: 'fanuc_0i_mf', dialect: 'fanuc_iso', extension: '.nc', expectedExt: '.NC' },
    { controller: 'fanuc_31i', dialect: 'fanuc_iso', extension: '.eia', expectedExt: '.EIA' },
    { controller: 'haas_vf2', dialect: 'haas_ngc', extension: '.nc', expectedExt: '.NC' },
    { controller: 'mazak_vcn', dialect: 'mazak_eia', extension: '.nc', expectedExt: '.NC' },
    { controller: 'syntec_21ma', dialect: 'syntec_mill', extension: '.nc', expectedExt: '.NC' },
    { controller: 'brother_s700x2', dialect: 'brother_speedio', extension: '.nc', expectedExt: '.NC' },
  ];

  for (const cfg of isoControllers) {
    const out = formatControllerSafeGcodeFilename(NASTY_NAME, cfg);
    const { stem, ext } = splitStemExt(out);
    assert.equal(out, `MOCHA01_OUTER_4_EDGES_12_V2${cfg.expectedExt}`);
    assert.equal(ext, cfg.expectedExt);
    assert.ok(stem.length <= 32, `${cfg.controller} stem > 32: ${stem}`);
    assert.match(stem, /^[A-Z0-9]+(?:_[A-Z0-9]+)*$/, `${cfg.controller} invalid stem: ${stem}`);
    assert.ok(!out.includes(' '), 'No spaces allowed');
    assert.ok(!out.includes('-'), 'No hyphens allowed');
  }
});

test('12mm_part-test.cnc strips hyphens on ISO and prepends letter prefix on Siemens & Okuma', () => {
  assert.equal(
    formatControllerSafeGcodeFilename(DIGIT_HYPHEN_NAME, {
      controller: 'mitsubishi_m80',
      dialect: 'mitsubishi_m80',
      extension: '.nc',
    }),
    '12MM_PART_TEST.NC',
  );
  assert.equal(
    formatControllerSafeGcodeFilename(DIGIT_HYPHEN_NAME, {
      controller: 'fanuc_0i',
      dialect: 'fanuc_iso',
      extension: '.nc',
    }),
    '12MM_PART_TEST.NC',
  );
  assert.equal(
    formatControllerSafeGcodeFilename(DIGIT_HYPHEN_NAME, {
      controller: 'haas_vf2',
      dialect: 'haas_ngc',
      extension: '.nc',
    }),
    '12MM_PART_TEST.NC',
  );

  const siemens = formatControllerSafeGcodeFilename(DIGIT_HYPHEN_NAME, {
    controller: 'siemens_840d',
    dialect: 'siemens_840d',
    extension: '.mpf',
  });
  assert.equal(siemens, 'P_12MM_PART_TEST.MPF');
  assert.match(splitStemExt(siemens).stem, /^[A-Z][A-Z0-9_]{0,23}$/);
  assert.ok(!siemens.includes('-'), 'Siemens filename must have zero hyphens');

  const okuma = formatControllerSafeGcodeFilename(DIGIT_HYPHEN_NAME, {
    controller: 'okuma_genos_m560',
    dialect: 'okuma_osp',
    extension: '.min',
  });
  assert.equal(okuma, 'P12MMPARTTEST.MIN');
  assert.match(splitStemExt(okuma).stem, /^[A-Z][A-Z0-9]{0,15}$/);
  assert.ok(!okuma.includes('_') && !okuma.includes('-'), 'Okuma filename must have zero underscores or hyphens');

  const heidenhain = formatControllerSafeGcodeFilename(DIGIT_HYPHEN_NAME, {
    controller: 'heidenhain_tnc640',
    dialect: 'heidenhain_tnc',
    extension: '.h',
  });
  assert.equal(heidenhain, '12MM_PART_TEST.H');
  assert.match(splitStemExt(heidenhain).stem, /^[A-Z0-9][A-Z0-9_]{0,23}$/);
});

test('Nasty Unicode & punctuation filename formats safely for Siemens (.MPF), Okuma (.MIN), and Heidenhain (.H)', () => {
  const siemens = formatControllerSafeGcodeFilename(NASTY_NAME, {
    controller: 'siemens_840d',
    dialect: 'siemens_840d',
    extension: '.mpf',
  });
  assert.equal(siemens, 'MOCHA01_OUTER_4_EDGES_12.MPF');
  assert.ok(splitStemExt(siemens).stem.length <= 24);
  assert.match(splitStemExt(siemens).stem, /^[A-Z][A-Z0-9_]*[A-Z0-9]$/);

  const okuma = formatControllerSafeGcodeFilename(NASTY_NAME, {
    controller: 'okuma_osp_p300',
    dialect: 'okuma_osp',
    extension: '.min',
  });
  assert.equal(okuma, 'MOCHA01OUTER4EDG.MIN');
  assert.equal(splitStemExt(okuma).stem.length, 16);
  assert.match(splitStemExt(okuma).stem, /^[A-Z][A-Z0-9]{0,15}$/);

  const heidenhain = formatControllerSafeGcodeFilename(NASTY_NAME, {
    controller: 'heidenhain_tnc640',
    dialect: 'heidenhain_tnc',
    extension: '.h',
  });
  assert.equal(heidenhain, 'MOCHA01_OUTER_4_EDGES_12.H');
  assert.ok(splitStemExt(heidenhain).stem.length <= 24);
  assert.match(splitStemExt(heidenhain).stem, /^[A-Z0-9]+(?:_[A-Z0-9]+)*$/);
});

test('50-char names preserve setup suffix _op2 cleanly within every controller stem budget', () => {
  const m80 = formatControllerSafeGcodeFilename(LONG_50_NAME, {
    controller: 'mitsubishi_m80',
    dialect: 'mitsubishi_m80',
    setupSuffix: '_op2',
    extension: '.nc',
  });
  assert.equal(m80, 'AEROSPACE_TITANIUM_MANIFOLD_OP2.NC');
  assert.ok(splitStemExt(m80).stem.length <= 32);
  assert.ok(splitStemExt(m80).stem.endsWith('_OP2'));
  assert.ok(!m80.includes('__'), 'Must not leave double underscores before suffix');

  const siemens = formatControllerSafeGcodeFilename(LONG_50_NAME, {
    controller: 'siemens_840d',
    dialect: 'siemens_840d',
    setupSuffix: '_op2',
    extension: '.mpf',
  });
  assert.equal(siemens, 'AEROSPACE_TITANIUM_M_OP2.MPF');
  assert.equal(splitStemExt(siemens).stem.length, 24);
  assert.ok(splitStemExt(siemens).stem.endsWith('_OP2'));
  assert.match(splitStemExt(siemens).stem, /^[A-Z][A-Z0-9_]*$/);

  const okuma = formatControllerSafeGcodeFilename(LONG_50_NAME, {
    controller: 'okuma_osp',
    dialect: 'okuma_osp',
    setupSuffix: '_op2',
    extension: '.min',
  });
  assert.equal(okuma, 'AEROSPACETITAOP2.MIN');
  assert.equal(splitStemExt(okuma).stem.length, 16);
  assert.ok(splitStemExt(okuma).stem.endsWith('OP2'));
  assert.match(splitStemExt(okuma).stem, /^[A-Z][A-Z0-9]{0,15}$/);

  const heidenhain = formatControllerSafeGcodeFilename(LONG_50_NAME, {
    controller: 'heidenhain_tnc',
    dialect: 'heidenhain_tnc',
    setupSuffix: '_op2',
    extension: '.h',
  });
  assert.equal(heidenhain, 'AEROSPACE_TITANIUM_M_OP2.H');
  assert.equal(splitStemExt(heidenhain).stem.length, 24);
  assert.ok(splitStemExt(heidenhain).stem.endsWith('_OP2'));
});

test('Empty / special-only filenames fall back cleanly to PROGRAM with controller extension', () => {
  assert.equal(
    formatControllerSafeGcodeFilename('   --- () [] Ø !@#$% .cnc', {
      dialect: 'mitsubishi_m80',
      extension: '.nc',
    }),
    'PROGRAM.NC',
  );
  assert.equal(
    formatControllerSafeGcodeFilename('', { dialect: 'siemens_840d' }),
    'PROGRAM.MPF',
  );
  assert.equal(
    formatControllerSafeGcodeFilename('!!!', { dialect: 'okuma_osp', setupSuffix: '_op2' }),
    'PROGRAMOP2.MIN',
  );
  assert.equal(
    formatControllerSafeGcodeFilename('***', { dialect: 'heidenhain_tnc' }),
    'PROGRAM.H',
  );
});

test('normalizeGcodeCrlf enforces CNC-standard CRLF (\\r\\n) and trailing \\r\\n on final %', () => {
  const lf = '%\nO1001 (TEST PART)\nG90 G17 G40 G49 G80\nM30\n%';
  const crlf = normalizeGcodeCrlf(lf);
  assert.equal(crlf, '%\r\nO1001 (TEST PART)\r\nG90 G17 G40 G49 G80\r\nM30\r\n%\r\n');
  assert.ok(crlf.endsWith('%\r\n'), 'Must end with %\\r\\n');
  assert.ok(!/(?<!\r)\n/.test(crlf), 'Zero bare LF allowed');
  assert.ok(!/\r(?!\n)/.test(crlf), 'Zero bare CR allowed');

  // Idempotent on already-CRLF content
  assert.equal(normalizeGcodeCrlf(crlf), crlf);

  // Mixed CR / LF / trailing blank lines
  assert.equal(
    normalizeGcodeCrlf('%\rO1001\r\nM30\n%\n\r\n'),
    '%\r\nO1001\r\nM30\r\n%\r\n',
  );
  assert.equal(normalizeGcodeCrlf(''), '');
});

test('_handleDownloadGcode wires controller-safe filename and CRLF blob output end-to-end', () => {
  const downloads = [];
  const origDocument = globalThis.document;
  const origBlob = globalThis.Blob;
  const origURL = globalThis.URL;

  try {
    globalThis.Blob = class MockBlob {
      constructor(parts, opts) {
        this.textContent = parts.join('');
        this.type = opts?.type || '';
      }
    };
    const blobMap = new Map();
    let seq = 0;
    globalThis.URL = {
      createObjectURL(blob) {
        const key = `blob:mock-${++seq}`;
        blobMap.set(key, blob);
        return key;
      },
      revokeObjectURL() {},
    };
    globalThis.document = {
      createElement() {
        return {
          href: '',
          download: '',
          style: {},
          click() {
            downloads.push({
              filename: this.download,
              content: blobMap.get(this.href)?.textContent ?? '',
            });
          },
          remove() {},
        };
      },
      body: {
        appendChild() {},
      },
    };

    const runMockDownload = ({ fileName, machine, setup = '', gcode }) => {
      const ctx = {
        programCtx: { programName: 'fallback' },
        _selectedGcodeSetup: setup,
        lastSimulation: { collision_count: 0 },
        lastCompile: { gcode_verification: { ok: true, part_gouges_total: 0 }, validation: { diagnostics: [] } },
        lastCertification: { status: 'passed' },
        _getActiveGcodeString: () => gcode,
        _getActiveWorkspaceFile: () => (fileName ? { name: fileName } : null),
        _getActiveMachineProfile: () => machine,
        _getEffectiveController: () => machine.id,
        _getActiveFileExtension: () => machine.file_extension,
      };
      ClearNCStudioElement.prototype._handleDownloadGcode.call(ctx);
      return downloads[downloads.length - 1];
    };

    const d1 = runMockDownload({
      fileName: NASTY_NAME,
      machine: { id: 'mitsubishi_m80', dialect: 'mitsubishi_m80', file_extension: '.nc' },
      setup: 'op2',
      gcode: '%\nO1001\nM30\n%',
    });
    assert.equal(d1.filename, 'MOCHA01_OUTER_4_EDGES_12_V2_OP2.NC');
    assert.equal(d1.content, '%\r\nO1001\r\nM30\r\n%\r\n');

    const d2 = runMockDownload({
      fileName: DIGIT_HYPHEN_NAME,
      machine: { id: 'siemens_840d', dialect: 'siemens_840d', file_extension: '.mpf' },
      gcode: '; SIEMENS\nG90\nM30',
    });
    assert.equal(d2.filename, 'P_12MM_PART_TEST.MPF');
    assert.equal(d2.content, '; SIEMENS\r\nG90\r\nM30\r\n');

    const d3 = runMockDownload({
      fileName: LONG_50_NAME,
      machine: { id: 'okuma_osp', dialect: 'okuma_osp', file_extension: '.min' },
      setup: 'op2',
      gcode: '$PART.MIN%\nG90\nM02\n%',
    });
    assert.equal(d3.filename, 'AEROSPACETITAOP2.MIN');
    assert.equal(d3.content, '$PART.MIN%\r\nG90\r\nM02\r\n%\r\n');
  } finally {
    globalThis.document = origDocument;
    globalThis.Blob = origBlob;
    globalThis.URL = origURL;
  }
});

console.log(`\nResults: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
