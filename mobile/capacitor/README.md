# ClearNC Studio — Offline Mobile App Wrapper (Capacitor)

Isolated Capacitor wrapper that packages ClearNC Studio (`web/studio.html`, ES modules, 3D WebGL visualizer, and pure-Rust `web/clearnc.wasm`) into a **~5.8 MB universal, 100% air-gapped offline Android `.apk`** — with zero Node dependencies added to the repository root.

## Why Capacitor?
- **Zero URL bar, guaranteed:** Runs directly inside Android System WebView / iOS `WKWebView` over Capacitor's local `https://localhost` bridge so ES modules, `WebAssembly.instantiateStreaming`, Web Workers, WebGL1, and IndexedDB work 100% offline.
- **Tiny universal binary:** Because ClearNC compiles to `clearnc.wasm`, one ~5.8 MB `.apk` runs across ARM64, ARMv7, and x86_64 tablets without per-ABI native builds.
- **Clean git repo:** Generated `www/` and `android/` folders are gitignored and synthesized on demand by `scripts/sync-web.mjs` + `npx cap add android` + `scripts/configure-android.mjs`.

## Local Android `.apk` Build

Prerequisites: **Node.js 20+**, **JDK 21**, **Android SDK** (`ANDROID_HOME` configured), and a built `web/clearnc.wasm`.

```bash
cd mobile/capacitor
npm install
npm run sync-web
npx cap add android
npm run configure-android
npx cap sync android
```

### Generate a local signing keystore (one-time)
```bash
keytool -genkeypair -v \
  -keystore clearnc-release.keystore \
  -alias clearnc \
  -keyalg RSA -keysize 2048 -validity 10000 \
  -dname "CN=ClearNC Studio, OU=Engineering, O=ClearNC, L=ShopFloor, ST=NA, C=US" \
  -storepass changeit -keypass changeit
```

### Build the signed release `.apk`
```bash
export CLEARNC_KEYSTORE_PATH="$(pwd)/clearnc-release.keystore"
export CLEARNC_KEYSTORE_PASSWORD="changeit"
export CLEARNC_KEY_ALIAS="clearnc"
export CLEARNC_KEY_PASSWORD="changeit"

cd android
./gradlew assembleRelease
```

Signed APK output:
`mobile/capacitor/android/app/build/outputs/apk/release/app-release.apk`

## Automated GitHub Releases CI (`.github/workflows/release.yml`)

Every `v*` tag automatically runs the `build-android-apk` job on `ubuntu-latest`, attaches `clearnc-${TAG}-android.apk` to the GitHub Release, and records its hash in `SHA256SUMS.txt`.

### Recommended Repository Secrets for Stable Upgrades
Configure these GitHub Actions secrets so every release APK is signed with the same persistent signing key (preserving users' local IndexedDB `.cnc` programs across upgrades):
- `ANDROID_KEYSTORE_BASE64` — base64-encoded `.keystore` / `.jks` file
- `ANDROID_KEYSTORE_PASSWORD` — keystore password
- `ANDROID_KEY_ALIAS` — signing key alias (defaults to `clearnc`)
- `ANDROID_KEY_PASSWORD` — key password (defaults to keystore password)

If `ANDROID_KEYSTORE_BASE64` is not yet configured, CI generates an ephemeral self-signed release keystore with `keytool` so every release still ships a properly signed, immediately installable `.apk`.

## Adding iOS Later (TestFlight / App Store)

On macOS with Xcode & CocoaPods installed:

```bash
cd mobile/capacitor
npm install @capacitor/ios
npm run sync-web
npx cap add ios
npx cap sync ios
npx cap open ios
```
