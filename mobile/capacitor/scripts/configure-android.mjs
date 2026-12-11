#!/usr/bin/env node
/**
 * Configure the generated Capacitor Android project (`mobile/capacitor/android/`)
 * after `npx cap add android`.
 *
 * Patches (all idempotent):
 *  1. `AndroidManifest.xml`: `.cnc` file VIEW intent-filters for opening CNC programs from Files/WhatsApp
 *  2. `res/values/styles.xml` & `res/values-v28/styles.xml`: zero-URL-bar edge-to-edge dark theme (#0b1120) + display cutout support
 *  3. `MainActivity.java`: dark status/navigation bars + display cutout + optional keep-screen-on readiness
 *  4. `res/mipmap-*` & `res/values/ic_launcher_background.xml`: crisp ClearNC PNG icons from `web/icons/`
 *  5. `app/build.gradle`: ClearNC semantic versionName/versionCode + release signingConfig driven by env vars
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const capacitorRoot = path.resolve(__dirname, '..');
const repoRoot = path.resolve(capacitorRoot, '..', '..');
const androidDir = path.join(capacitorRoot, 'android');
const appDir = path.join(androidDir, 'app');
const mainDir = path.join(appDir, 'src', 'main');
const resDir = path.join(mainDir, 'res');
const webIconsDir = path.join(repoRoot, 'web', 'icons');

function readCargoVersion() {
  const envVer = (process.env.CLEARNC_VERSION_NAME || '').trim().replace(/^v/i, '');
  if (envVer) return envVer;
  const cargoTomlPath = path.join(repoRoot, 'Cargo.toml');
  if (fs.existsSync(cargoTomlPath)) {
    const content = fs.readFileSync(cargoTomlPath, 'utf8');
    const match = content.match(/^version\s*=\s*"([^"]+)"/m);
    if (match && match[1]) return match[1];
  }
  return '0.24.0';
}

function versionToCode(versionName) {
  const envCode = Number(process.env.CLEARNC_VERSION_CODE || '');
  if (Number.isInteger(envCode) && envCode > 0) return envCode;
  const parts = versionName
    .split(/[-+]/)[0]
    .split('.')
    .map((n) => Number.parseInt(n, 10) || 0);
  const [major = 0, minor = 24, patch = 0] = parts;
  return Math.max(1, major * 10000 + minor * 100 + patch);
}

function patchAndroidManifest() {
  const manifestPath = path.join(mainDir, 'AndroidManifest.xml');
  if (!fs.existsSync(manifestPath)) {
    throw new Error(`Missing ${manifestPath}. Run 'npx cap add android' first.`);
  }
  let xml = fs.readFileSync(manifestPath, 'utf8');
  const marker = '<!-- clearnc-cnc-intent-filter -->';
  if (xml.includes(marker)) {
    console.log('AndroidManifest.xml already contains ClearNC .cnc intent filter.');
    return;
  }

  const intentFilterBlock = `
            ${marker}
            <intent-filter>
                <action android:name="android.intent.action.VIEW" />
                <category android:name="android.intent.category.DEFAULT" />
                <category android:name="android.intent.category.BROWSABLE" />
                <data android:scheme="file" />
                <data android:scheme="content" />
                <data android:mimeType="text/plain" />
                <data android:mimeType="application/octet-stream" />
                <data android:host="*" />
                <data android:pathPattern=".*\\\\.cnc" />
                <data android:pathPattern=".*\\\\..*\\\\.cnc" />
                <data android:pathPattern=".*\\\\..*\\\\..*\\\\.cnc" />
            </intent-filter>
        </activity>`;

  if (!xml.includes('</activity>')) {
    throw new Error('Could not locate </activity> in AndroidManifest.xml');
  }
  xml = xml.replace('</activity>', intentFilterBlock);
  fs.writeFileSync(manifestPath, xml, 'utf8');
  console.log('Patched AndroidManifest.xml with .cnc VIEW intent filter.');
}

function patchStyles() {
  const valuesDir = path.join(resDir, 'values');
  const valuesV28Dir = path.join(resDir, 'values-v28');
  fs.mkdirSync(valuesDir, { recursive: true });
  fs.mkdirSync(valuesV28Dir, { recursive: true });

  const stylesXml = `<?xml version="1.0" encoding="utf-8"?>
<resources>
    <style name="AppTheme" parent="Theme.AppCompat.DayNight.NoActionBar">
        <item name="colorPrimary">#0b1120</item>
        <item name="colorPrimaryDark">#0b1120</item>
        <item name="colorAccent">#4cc283</item>
        <item name="android:windowBackground">#0b1120</item>
        <item name="android:statusBarColor">#0b1120</item>
        <item name="android:navigationBarColor">#0b1120</item>
    </style>

    <style name="AppTheme.NoActionBar" parent="Theme.AppCompat.DayNight.NoActionBar">
        <item name="windowActionBar">false</item>
        <item name="windowNoTitle">true</item>
        <item name="android:windowBackground">#0b1120</item>
        <item name="android:statusBarColor">#0b1120</item>
        <item name="android:navigationBarColor">#0b1120</item>
    </style>

    <style name="AppTheme.NoActionBarLaunch" parent="AppTheme.NoActionBar">
        <item name="android:windowBackground">#0b1120</item>
    </style>
</resources>
`;
  fs.writeFileSync(path.join(valuesDir, 'styles.xml'), stylesXml, 'utf8');

  const stylesV28Xml = `<?xml version="1.0" encoding="utf-8"?>
<resources>
    <style name="AppTheme.NoActionBar" parent="Theme.AppCompat.DayNight.NoActionBar">
        <item name="windowActionBar">false</item>
        <item name="windowNoTitle">true</item>
        <item name="android:windowBackground">#0b1120</item>
        <item name="android:statusBarColor">#0b1120</item>
        <item name="android:navigationBarColor">#0b1120</item>
        <item name="android:windowLayoutInDisplayCutoutMode">shortEdges</item>
    </style>
</resources>
`;
  fs.writeFileSync(path.join(valuesV28Dir, 'styles.xml'), stylesV28Xml, 'utf8');

  const icBgXml = `<?xml version="1.0" encoding="utf-8"?>
<resources>
    <color name="ic_launcher_background">#0b1120</color>
</resources>
`;
  fs.writeFileSync(path.join(valuesDir, 'ic_launcher_background.xml'), icBgXml, 'utf8');
  console.log('Configured dark full-screen styles.xml and values-v28 cutout support.');
}

function patchMainActivity() {
  const activityPath = path.join(mainDir, 'java', 'dev', 'clearnc', 'studio', 'MainActivity.java');
  fs.mkdirSync(path.dirname(activityPath), { recursive: true });

  const javaSource = `package dev.clearnc.studio;

import android.graphics.Color;
import android.os.Build;
import android.os.Bundle;
import android.view.Window;
import android.view.WindowManager;
import com.getcapacitor.BridgeActivity;

public class MainActivity extends BridgeActivity {
    @Override
    public void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Window window = getWindow();
        if (window != null) {
            window.setStatusBarColor(Color.parseColor("#0b1120"));
            window.setNavigationBarColor(Color.parseColor("#0b1120"));
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P) {
                WindowManager.LayoutParams lp = window.getAttributes();
                lp.layoutInDisplayCutoutMode =
                    WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
                window.setAttributes(lp);
            }
        }
    }
}
`;
  fs.writeFileSync(activityPath, javaSource, 'utf8');
  console.log('Configured MainActivity.java for dark edge-to-edge full-screen WebView.');
}

function copyLauncherIcons() {
  const std512 = path.join(webIconsDir, 'icon-512.png');
  const std192 = path.join(webIconsDir, 'icon-192.png');
  const mask512 = path.join(webIconsDir, 'icon-maskable-512.png');
  const mask192 = path.join(webIconsDir, 'icon-maskable-192.png');

  if (!fs.existsSync(std512) || !fs.existsSync(mask512)) {
    console.warn(`Skipping icon copy — expected PNG icons in ${webIconsDir}`);
    return;
  }

  const buckets = [
    { dir: 'mipmap-mdpi', std: std192, mask: mask192 },
    { dir: 'mipmap-hdpi', std: std192, mask: mask192 },
    { dir: 'mipmap-xhdpi', std: std192, mask: mask192 },
    { dir: 'mipmap-xxhdpi', std: std512, mask: mask512 },
    { dir: 'mipmap-xxxhdpi', std: std512, mask: mask512 },
  ];

  for (const bucket of buckets) {
    const targetDir = path.join(resDir, bucket.dir);
    fs.mkdirSync(targetDir, { recursive: true });
    fs.copyFileSync(bucket.std, path.join(targetDir, 'ic_launcher.png'));
    fs.copyFileSync(bucket.mask, path.join(targetDir, 'ic_launcher_round.png'));
    fs.copyFileSync(bucket.mask, path.join(targetDir, 'ic_launcher_foreground.png'));
  }
  console.log('Copied ClearNC PNG launcher icons into Android mipmap-* directories.');
}

function patchBuildGradle() {
  const gradlePath = path.join(appDir, 'build.gradle');
  if (!fs.existsSync(gradlePath)) {
    throw new Error(`Missing ${gradlePath}`);
  }

  const versionName = readCargoVersion();
  const versionCode = versionToCode(versionName);
  let gradle = fs.readFileSync(gradlePath, 'utf8');

  gradle = gradle.replace(/versionCode\s+\d+/, `versionCode ${versionCode}`);
  gradle = gradle.replace(/versionName\s+"[^"]+"/, `versionName "${versionName}"`);

  const signingMarker = '// clearnc-release-signing';
  if (!gradle.includes(signingMarker)) {
    const signingBlock = `    ${signingMarker}
    signingConfigs {
        release {
            def ksPath = System.getenv("CLEARNC_KEYSTORE_PATH")
            if (ksPath != null && !ksPath.trim().isEmpty()) {
                storeFile file(ksPath)
                storePassword System.getenv("CLEARNC_KEYSTORE_PASSWORD") ?: ""
                keyAlias System.getenv("CLEARNC_KEY_ALIAS") ?: "clearnc"
                keyPassword System.getenv("CLEARNC_KEY_PASSWORD") ?: ""
            }
        }
    }

    buildTypes {`;

    if (!gradle.includes('buildTypes {')) {
      throw new Error('Could not locate buildTypes block in android/app/build.gradle');
    }
    gradle = gradle.replace('    buildTypes {', signingBlock);

    gradle = gradle.replace(
      /(buildTypes\s*\{[\s\S]*?release\s*\{)/,
      `$1\n            if (System.getenv("CLEARNC_KEYSTORE_PATH")) {\n                signingConfig signingConfigs.release\n            }`
    );
  }

  fs.writeFileSync(gradlePath, gradle, 'utf8');
  console.log(
    `Patched android/app/build.gradle (versionName=${versionName}, versionCode=${versionCode}, release signingConfig ready).`
  );
}

function main() {
  if (!fs.existsSync(androidDir)) {
    throw new Error(`Missing ${androidDir}. Run 'npx cap add android' first.`);
  }
  patchAndroidManifest();
  patchStyles();
  patchMainActivity();
  copyLauncherIcons();
  patchBuildGradle();
}

main();
